from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    share = get_package_share_path('mobile_manipulator')
    robot = (MoveItConfigsBuilder('mobile_manipulator')
             .robot_description(file_path=share / 'description/mobile_manipulator.urdf.xacro')
             .robot_description_semantic(file_path='config/mobile_manipulator.srdf')
             .robot_description_kinematics(file_path='config/kinematics.yaml')
             .trajectory_execution(file_path='config/moveit_controllers.yaml')
             .planning_pipelines(pipelines=['ompl'])
             .to_moveit_configs())
    return LaunchDescription([
        Node(package='moveit_ros_move_group', executable='move_group',
             # Keep trajectory callbacks loaded until the Jazzy executor is destroyed.
             additional_env={'LD_PRELOAD': 'libmoveit_simple_controller_manager.so'},
             output='screen', parameters=[robot.to_dict(), {'use_sim_time': True}])
    ])
