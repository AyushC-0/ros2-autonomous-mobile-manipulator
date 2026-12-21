"""Autonomous search, grasp, delivery and return."""

from math import atan2, cos, hypot, sin
import subprocess
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Pose, Twist
from lifecycle_msgs.srv import GetState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from nav2_msgs.action import BackUp, NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException
from .manipulation import CLOSED, OPEN, arm_angles, release_point, to_base
from .turn_control import TurnGuard, angle_error


ARM = ['base_rotation_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint']
FINGERS = ['left_finger_joint', 'right_finger_joint']


def cube_position():
    """Read independent simulation evidence only after a manipulation action."""
    result = subprocess.run(['gz', 'model', '-m', 'cube', '-p'], capture_output=True,
                            text=True, timeout=15, check=True)
    parts = result.stdout.split('RPY (rad) ]:', 1)
    if len(parts) < 2 or not parts[1].strip():
        raise RuntimeError('Unexpected gz model output for cube pose')
    line = parts[1].strip().splitlines()[0]
    coords = tuple(map(float, line.strip('[]').split()))
    if len(coords) != 3:
        raise RuntimeError(f'Unexpected cube coordinate count: {coords}')
    return coords


class Mission(Node):
    def __init__(self):
        super().__init__('mission_controller')
        self.search = self.declare_parameter('search', [0.88, 0., 0.]).value
        self.hurdle_route = self.declare_parameter(
            'hurdle_route', [0.8, 0.35, 0.8, 1.62]).value
        self.delivery = self.declare_parameter('delivery', [3.24, 1.5, 0.]).value
        self.platform = self.declare_parameter('platform', [4.0, 1.5]).value
        self.distance = self.declare_parameter('approach_distance', 0.72).value
        self.backup_distance = self.declare_parameter('backup_distance', -0.32).value
        self.backup_speed = self.declare_parameter('backup_speed', 0.12).value
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.navigation = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.reverse = ActionClient(self, BackUp, 'backup')
        self.planning = ActionClient(self, MoveGroup, 'move_action')
        self.scene = self.create_client(ApplyPlanningScene, 'apply_planning_scene')
        self.status = self.create_publisher(String, '/mission_status', 10)
        self.stop = self.create_publisher(Twist, '/cmd_vel', 1)
        self.turn = self.create_publisher(Twist, '/cmd_vel_nav', 1)
        self.create_subscription(PoseStamped, '/detected_object_pose', self.detect, 5)
        self.target = None
        self.last_seen = None
        self.heading = None
        self.imu_time = None
        self.create_subscription(Imu, '/imu', self.imu, qos_profile_sensor_data)

    def imu(self, msg):
        q = msg.orientation
        self.heading = atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        self.imu_time = self.sim_time()

    def align(self, target):
        """Face the target by the shortest arc after Nav2 has released the base."""
        if self.heading is None or self.imu_time is None:
            raise RuntimeError('Missing IMU')
        end = self.sim_time()+15
        guard = TurnGuard(self.heading)
        tolerance = 0.035
        self.stage(f'Align heading to {target:.3f} rad')
        try:
            while self.sim_time() < end:
                self.wait(0.06)
                if self.sim_time()-self.imu_time > 1.0:
                    raise RuntimeError('Stale IMU')
                guard.update(self.heading)
                error = angle_error(target, self.heading)
                if abs(error) < tolerance:
                    self.turn.publish(Twist())
                    self.wait(0.35)
                    if abs(angle_error(target, self.heading)) < 0.055:
                        self.stage(f'Heading settled at {self.heading:.3f} rad')
                        return
                    continue
                cmd = Twist()
                cmd.angular.z = max(-0.48, min(0.48, 1.6*error))
                self.turn.publish(cmd)
            raise RuntimeError('Heading alignment timed out')
        finally:
            self.turn.publish(Twist())
            self.wait(0.5)

    def detect(self, msg):
        p = msg.pose.position
        age = (self.get_clock().now() - rclpy.time.Time.from_msg(msg.header.stamp)).nanoseconds
        if abs(p.z - 0.54) < 0.04 and -100000000 < age < 500000000:
            self.target = p
            self.last_seen = self.sim_time()

    def stage(self, text):
        self.get_logger().info(text)
        self.status.publish(String(data=text))

    def wait(self, seconds):
        end = self.sim_time()+seconds
        while rclpy.ok() and self.sim_time() < end:
            t0 = time.monotonic()
            rclpy.spin_once(self, timeout_sec=0.05)
            # Avoid 100% CPU busy-spin when /clock is paused and callbacks wake spin_once immediately.
            if time.monotonic() - t0 < 0.005:
                time.sleep(0.005)

    def pose(self):
        end = self.sim_time()+120
        while rclpy.ok() and self.sim_time() < end:
            self.wait(0.1)
            try:
                t = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
                return t.translation.x, t.translation.y, 2*atan2(t.rotation.z, t.rotation.w)
            except TransformException:
                continue
        raise RuntimeError('Localization unavailable')

    def result(self, future, timeout, guard=None):
        end = self.sim_time()+timeout
        while rclpy.ok() and not future.done() and self.sim_time() < end:
            t0 = time.monotonic()
            rclpy.spin_until_future_complete(self, future, timeout_sec=0.25)
            if guard is not None and not future.done():
                try:
                    pos = self.tf.lookup_transform('odom', 'base_link', rclpy.time.Time())
                    guard.update(self.heading, pos.transform.translation)
                except TransformException:
                    guard.update(self.heading)
            if not future.done() and time.monotonic() - t0 < 0.005:
                time.sleep(0.005)
        if not future.done():
            raise RuntimeError('Request timed out')
        return future.result()

    def execute(self, client, goal):
        if not client.wait_for_server(timeout_sec=120):
            raise RuntimeError('Action server unavailable')
        handle = self.result(client.send_goal_async(goal), 15)
        if not handle.accepted:
            raise RuntimeError('Action rejected')
        try:
            guard = TurnGuard(self.heading) if client is self.navigation else None
            reply = self.result(handle.get_result_async(), 180, guard)
        except BaseException:
            if rclpy.ok():
                self.result(handle.cancel_goal_async(), 10)
            raise
        if reply.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Action failed: {reply.result.error_code}')

    def navigate(self, x, y, yaw):
        self.stage(f'Navigate to {x:.3f}, {y:.3f}, {yaw:.3f}')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = sin(yaw/2)
        goal.pose.pose.orientation.w = cos(yaw/2)
        try:
            self.execute(self.navigation, goal)
        except RuntimeError as exc:
            self.stage(f'Retrying navigation after {exc}')
            self.wait(2.0)
            self.execute(self.navigation, goal)
        self.wait(0.8)

    def leave_platform(self):
        self.stage('Clear the platform before turning')
        # BackUp stops with COLLISION_AHEAD when LiDAR sees something behind
        # the robot. Back off as far as clear, then let the heading alignment
        # that follows handle the turn.
        error = None
        for distance in (self.backup_distance, self.backup_distance / 2):
            goal = BackUp.Goal()
            goal.target.x = float(distance)
            goal.speed = float(self.backup_speed)
            goal.time_allowance.sec = 12
            try:
                self.execute(self.reverse, goal)
            except RuntimeError as exc:
                error = exc
                self.get_logger().warning(f'Backup {distance:.2f} m blocked: {exc}')
                continue
            self.wait(0.5)
            return
        self.stage(f'Backup skipped: {error}')
        self.wait(0.5)

    def transit(self, x, y, heading_offset):
        """Finish the turn before following a clear aisle leg with Nav2."""
        current_x, current_y, _ = self.pose()
        yaw = atan2(y-current_y, x-current_x)
        self.align(heading_offset+yaw)
        self.navigate(x, y, yaw)

    def table(self, x=None, y=None, delivery=False, yaw=0.0):
        obj = CollisionObject(id='platform')
        obj.header.frame_id = 'base_link'
        if x is None:
            obj.operation = CollisionObject.REMOVE
        else:
            w, h = (0.52, 0.5) if delivery else (0.38, 0.46)
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[w, w, h])]
            pose = Pose()
            pose.orientation.z = sin(yaw/2)
            pose.orientation.w = cos(yaw/2)
            pose.position.x, pose.position.y, pose.position.z = x, y, h/2
            obj.primitive_poses = [pose]
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = True
        req.scene.robot_state.is_diff = True
        req.scene.world.collision_objects = [obj]
        if not self.scene.wait_for_service(timeout_sec=20) or not self.result(
                self.scene.call_async(req), 10).success:
            raise RuntimeError('Planning scene update failed')

    def move(self, values):
        arm = len(values) == 4
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = 'arm' if arm else 'gripper'
        req.start_state.is_diff = True
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.45
        req.max_acceleration_scaling_factor = 0.4
        limits = Constraints()
        for joint, value in zip(ARM if arm else FINGERS, values):
            limits.joint_constraints.append(JointConstraint(
                joint_name=joint, position=float(value), tolerance_above=0.0005,
                tolerance_below=0.0005, weight=1.0))
        req.goal_constraints = [limits]
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        self.execute(self.planning, goal)
        self.wait(0.3)

    def locate(self, timeout=4.0):
        self.target = None
        end = self.sim_time()+timeout
        while rclpy.ok() and self.sim_time() < end:
            self.wait(0.1)
            if self.target is not None and self.sim_time()-self.last_seen <= 0.8:
                return self.target
        raise RuntimeError('No valid RGB-D detection')

    def fine_approach(self):
        """Close the last few centimetres using fresh measurements after Nav2 stops."""
        end = self.sim_time()+25
        settled = False
        try:
            p = self.locate()
            while self.sim_time() < end:
                if self.sim_time()-self.last_seen > 0.8:
                    self.stop.publish(Twist())
                    self.stage('Reacquiring RGB-D target')
                    p = self.locate(timeout=min(4.0, end-self.sim_time()))
                if not 0.52 < p.x < 0.95 or abs(p.y) > 0.16:
                    raise RuntimeError(
                        f'Unexpected target outside docking area: {p.x:.3f}, {p.y:.3f}')
                if abs(p.x-0.635) <= 0.022 and abs(p.y) <= 0.022:
                    self.stop.publish(Twist())
                    if settled:
                        return p
                    self.wait(0.5)
                    p = self.locate(timeout=min(4.0, end-self.sim_time()))
                    settled = True
                    continue
                settled = False
                cmd = Twist()
                cmd.angular.z = max(-0.18, min(0.18, 1.8*atan2(p.y, p.x)))
                cmd.linear.x = max(-0.05, min(0.075, 0.8*(p.x-0.635)))
                self.stop.publish(cmd)
                self.wait(0.08)
                p = self.target
            raise RuntimeError('Visual alignment timeout')
        finally:
            self.stop.publish(Twist())
            self.wait(0.5)

    def release(self):
        """Lower the cube onto the platform centre, measured from the robot's pose."""
        self.stage('Release')
        # Nav2 stops anywhere inside its goal tolerance, so use the pose it reached.
        pose = self.pose()
        self.table(*to_base(pose, self.platform), True, -pose[2])
        rx, ry = release_point(pose, self.platform)
        self.get_logger().info(f'Release point {rx:.3f}, {ry:.3f} in base_link')
        self.move(arm_angles(rx, ry, 0.70))
        self.move(arm_angles(rx, ry, 0.566))
        self.move(OPEN)
        self.move(arm_angles(rx, ry, 0.71))
        self.move(arm_angles(0.43, 0., 0.88))
        self.table()

    def run(self):
        self.stage('Initialize')
        state = self.create_client(GetState, '/bt_navigator/get_state')
        if not state.wait_for_service(timeout_sec=120):
            raise RuntimeError('Nav2 unavailable')
        end = self.sim_time()+120
        while rclpy.ok() and self.sim_time() < end:
            check = state.call_async(GetState.Request())
            rclpy.spin_until_future_complete(self, check, timeout_sec=5)
            if not check.done():
                check.cancel()
                continue
            if check.result().current_state.label == 'active':
                break
            self.wait(1.0)
        else:
            raise RuntimeError('Nav2 inactive')
        from controller_manager_msgs.srv import ListControllers
        from .start_controllers import CONTROLLERS
        manager = self.create_client(ListControllers, '/controller_manager/list_controllers')
        end = self.sim_time()+200
        while rclpy.ok() and self.sim_time() < end:
            if not manager.wait_for_service(timeout_sec=2):
                continue
            future = manager.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=5)
            if not future.done():
                future.cancel()
                continue
            active = {c.name for c in future.result().controller if c.state == 'active'}
            if active.issuperset(CONTROLLERS) and all(
                    self.tf.can_transform('base_link', link, rclpy.time.Time())
                    for link in ('left_finger', 'right_finger')):
                break
            self.wait(0.5)
        else:
            raise RuntimeError('Controllers or gripper transforms unavailable')
        home = self.pose()
        start_heading = self.heading
        if start_heading is None:
            raise RuntimeError('Missing IMU')
        heading_offset = start_heading-home[2]
        self.move(arm_angles(0.43, 0., 0.88))
        self.navigate(*self.search)
        self.stage('Detect and approach')
        p = self.locate()
        x, y, yaw = self.pose()
        self.navigate(x+cos(yaw)*(p.x-self.distance)-sin(yaw)*p.y,
                      y+sin(yaw)*(p.x-self.distance)+cos(yaw)*p.y, yaw)
        for attempt in range(2):
            p = self.fine_approach()
            self.stage(f'Pickup at {p.x:.3f}, {p.y:.3f}')
            self.table(p.x, p.y)
            self.move(OPEN)
            self.move(arm_angles(p.x, p.y, 0.68))
            self.move(arm_angles(p.x, p.y, 0.54))
            self.move(CLOSED)
            self.move(arm_angles(p.x, p.y, 0.70))
            lifted = cube_position()
            self.stage(f'Lift verification {lifted}')
            if lifted[2] > 0.62:
                break
            self.move(OPEN)
            self.move(arm_angles(0.43, 0., 0.88))
        else:
            raise RuntimeError('Pickup failed twice')
        self.move(arm_angles(0.43, 0., 0.74))
        self.table()
        self.stage('Transport')
        self.leave_platform()
        # Stay west of the hurdle, then turn east after clearing its north edge.
        sx, sy, nx, ny = self.hurdle_route
        self.transit(sx, sy, heading_offset)
        self.transit(nx, ny, heading_offset)
        self.stage('Align for delivery')
        self.align(heading_offset+self.delivery[2])
        self.stage('Navigate to delivery')
        self.navigate(*self.delivery)
        self.align(heading_offset+self.delivery[2])
        if cube_position()[2] < 0.62:
            raise RuntimeError('Object lost during transport')
        self.release()
        x, y, z = cube_position()
        self.stage(f'Delivery verification {x}, {y}, {z}')
        px, py = self.platform
        if abs(x-px) > 0.22 or abs(y-py) > 0.22 or abs(z-0.54) > 0.015:
            raise RuntimeError('Object outside delivery area')
        self.stage('Return home')
        self.leave_platform()
        self.transit(0.35, 1.5, heading_offset)
        self.transit(home[0], home[1], heading_offset)
        self.align(start_heading)
        x, y, _ = self.pose()
        self.stage(f'Home verification {x:.3f}, {y:.3f}, IMU yaw {self.heading:.3f}')
        if hypot(x-home[0], y-home[1]) > 0.20 or cos(self.heading-start_heading) < cos(0.17453):
            raise RuntimeError('Home tolerance exceeded')
        self.stage('Complete')

    def sim_time(self):
        """Let Gazebo's /clock stop mission deadlines while physics is paused."""
        return self.get_clock().now().nanoseconds * 1e-9


def main():
    rclpy.init()
    node = Mission()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if not rclpy.ok():
            return
        node.stop.publish(Twist())
        node.stage(f'Failed: {exc}')
        raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
