# STET302 requirement audit

The December 2026 examination assigns 40 marks to the CO4 project. The single specification table allows differential drive or steering and three or four revolute joints. This implementation uses differential drive and four revolute joints. The document permits reuse of individual components and requires original chassis and mounting designs. The embedded drawing gives the layout without dimensions. There are no prescribed filenames, topics, grading weights or submission formats.

| ID | Requirement | Implementation |
|---|---|---|
| R01 | Navigate autonomously indoors | [mission_controller.py L160-175](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L160-L175), [nav2_params.yaml L65-130](src/mobile_manipulator/config/nav2_params.yaml#L65-L130), [indoor.sdf L14-112](src/mobile_manipulator/worlds/indoor.sdf#L14-L112) |
| R02 | Detect the object with RGB-D | [object_detector.py L17-39](src/mobile_manipulator/mobile_manipulator/object_detector.py#L17-L39), [object_detector.py L62-80](src/mobile_manipulator/mobile_manipulator/object_detector.py#L62-L80) |
| R03 | Approach the measured target | [mission_controller.py L233-274](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L233-L274), [mission_controller.py L319-327](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L319-L327) |
| R04 | Pick up with the gripper | [mission_controller.py L326-341](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L326-L341), [indoor.sdf L124-135](src/mobile_manipulator/worlds/indoor.sdf#L124-L135) |
| R05 | Carry to a designated location | [mission_controller.py L342-356](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L342-L356), [mission.yaml L4-7](src/mobile_manipulator/config/mission.yaml#L4-L7) |
| R06 | Release and confirm placement | [mission_controller.py L357-368](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L357-L368), [indoor.sdf L102-112](src/mobile_manipulator/worlds/indoor.sdf#L102-L112) |
| R07 | Return to the initial pose | [mission_controller.py L75-101](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L75-L101), [mission_controller.py L369-378](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L369-L378) |
| R08 | Differential drive | [gazebo.xacro L4-19](src/mobile_manipulator/description/gazebo.xacro#L4-L19) |
| R09 | Four driven wheels | [mobile_manipulator.urdf.xacro L41-65](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L41-L65), [gazebo.xacro L5-8](src/mobile_manipulator/description/gazebo.xacro#L5-L8) |
| R10 | Arm with four revolute joints | [mobile_manipulator.urdf.xacro L70-87](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L70-L87) |
| R11 | Two parallel gripper fingers | [mobile_manipulator.urdf.xacro L89-104](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L89-L104), [controllers.yaml L20-26](src/mobile_manipulator/config/controllers.yaml#L20-L26) |
| R12 | Original chassis | [mobile_manipulator.urdf.xacro L5-39](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L5-L39) |
| R13 | Original chassis and sensor mounts | [mobile_manipulator.urdf.xacro L67-69](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L67-L69), [mobile_manipulator.urdf.xacro L106-116](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L106-L116) |
| R14 | Vertical arm mount | [mobile_manipulator.urdf.xacro L67-69](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L67-L69) |
| R15 | Shoulder, elbow, wrist and gripper joints | [mobile_manipulator.urdf.xacro L80-104](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L80-L104) |
| R16 | 2D LiDAR on top of the chassis | [mobile_manipulator.urdf.xacro L107-108](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L107-L108), [gazebo.xacro L30-42](src/mobile_manipulator/description/gazebo.xacro#L30-L42) |
| R17 | RGB-D camera on the chassis bracket | [mobile_manipulator.urdf.xacro L111-116](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L111-L116), [gazebo.xacro L45-57](src/mobile_manipulator/description/gazebo.xacro#L45-L57) |
| R18 | IMU | [mobile_manipulator.urdf.xacro L109-110](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L109-L110), [gazebo.xacro L59-65](src/mobile_manipulator/description/gazebo.xacro#L59-L65) |
| R19 | Gazebo Harmonic | [bringup.launch.yaml L19-40](src/mobile_manipulator/launch/bringup.launch.yaml#L19-L40), [indoor.sdf L1-13](src/mobile_manipulator/worlds/indoor.sdf#L1-L13) |
| R20 | ROS 2 Jazzy | [build.sh L1-4](build.sh#L1-L4), [package.xml L7-48](src/mobile_manipulator/package.xml#L7-L48) |
| R21 | URDF/Xacro description | [mobile_manipulator.urdf.xacro L1-39](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L1-L39), [ros2_control.xacro L1-23](src/mobile_manipulator/description/ros2_control.xacro#L1-L23) |
| R22 | MoveIt 2 planning and execution | [move_group.launch.py L7-21](src/mobile_manipulator_moveit_config/launch/move_group.launch.py#L7-L21), [mission_controller.py L212-231](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L212-L231) |
| R23 | Nav2 navigation | [navigation.launch.yaml L1-16](src/mobile_manipulator/launch/navigation.launch.yaml#L1-L16), [nav2_params.yaml L1-40](src/mobile_manipulator/config/nav2_params.yaml#L1-L40), [nav2_params.yaml L90-99](src/mobile_manipulator/config/nav2_params.yaml#L90-L99), [nav2_params.yaml L230](src/mobile_manipulator/config/nav2_params.yaml#L230) |
| Extra | Additional SLAM mapping mode | [nav2_params.yaml L367-410](src/mobile_manipulator/config/nav2_params.yaml#L367-L410), [navigation.launch.yaml L4-15](src/mobile_manipulator/launch/navigation.launch.yaml#L4-L15) |

See TEST_RESULTS.md for evidence of live behavior. SLAM Toolbox was added separately at the student's request. The assessment requires Nav2.
