# STET302 requirement audit

The December 2026 examination assigns 40 marks to the CO4 project. The single specification table allows differential drive or steering and three or four revolute joints. This implementation uses differential drive and four revolute joints. The document permits reuse of individual components and requires original chassis and mounting designs. The embedded drawing gives the layout without dimensions. There are no prescribed filenames, topics, grading weights or submission formats.

| ID | Requirement | Implementation |
|---|---|---|
| R01 | Navigate autonomously indoors | [mission_controller.py L167-197](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L167-L197), [nav2_params.yaml L65-130](src/mobile_manipulator/config/nav2_params.yaml#L65-L130), [indoor.sdf L14-112](src/mobile_manipulator/worlds/indoor.sdf#L14-L112) |
| R02 | Detect the object with RGB-D | [object_detector.py L17-39](src/mobile_manipulator/mobile_manipulator/object_detector.py#L17-L39), [object_detector.py L62-80](src/mobile_manipulator/mobile_manipulator/object_detector.py#L62-L80) |
| R03 | Approach the measured target | [mission_controller.py L241-282](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L241-L282), [mission_controller.py L343-347](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L343-L347) |
| R04 | Pick up with the gripper | [mission_controller.py L348-364](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L348-L364), [manipulation.py L26-50](src/mobile_manipulator/mobile_manipulator/manipulation.py#L26-L50), [indoor.sdf L91-135](src/mobile_manipulator/worlds/indoor.sdf#L91-L135) |
| R05 | Carry to a designated location | [mission_controller.py L365-379](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L365-L379), [mission.yaml L4-9](src/mobile_manipulator/config/mission.yaml#L4-L9) |
| R06 | Release and confirm placement | [mission_controller.py L284-297](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L284-L297), [mission_controller.py L380-385](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L380-L385), [manipulation.py L52-68](src/mobile_manipulator/mobile_manipulator/manipulation.py#L52-L68), [indoor.sdf L102-112](src/mobile_manipulator/worlds/indoor.sdf#L102-L112) |
| R07 | Return to the initial pose | [mission_controller.py L73-101](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L73-L101), [mission_controller.py L386-395](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L386-L395) |
| R08 | Differential drive | [gazebo.xacro L4-19](src/mobile_manipulator/description/gazebo.xacro#L4-L19) |
| R09 | Four driven wheels | [mobile_manipulator.urdf.xacro L49-71](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L49-L71), [gazebo.xacro L5-8](src/mobile_manipulator/description/gazebo.xacro#L5-L8) |
| R10 | Arm with four revolute joints | [mobile_manipulator.urdf.xacro L73-106](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L73-L106) |
| R11 | Two parallel gripper fingers | [gripper.xacro L49-85](src/mobile_manipulator/description/gripper.xacro#L49-L85), [controllers.yaml L21-28](src/mobile_manipulator/config/controllers.yaml#L21-L28) |
| R12 | Original chassis | [mobile_manipulator.urdf.xacro L39-47](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L39-L47) |
| R13 | Original chassis and sensor mounts | [mobile_manipulator.urdf.xacro L73-77](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L73-L77), [mobile_manipulator.urdf.xacro L111-136](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L111-L136) |
| R14 | Vertical arm mount | [mobile_manipulator.urdf.xacro L73-77](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L73-L77) |
| R15 | Shoulder, elbow, wrist and gripper joints | [mobile_manipulator.urdf.xacro L94-106](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L94-L106), [gripper.xacro L50-56](src/mobile_manipulator/description/gripper.xacro#L50-L56) |
| R16 | 2D LiDAR on top of the chassis | [mobile_manipulator.urdf.xacro L111-116](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L111-L116), [gazebo.xacro L30-42](src/mobile_manipulator/description/gazebo.xacro#L30-L42) |
| R17 | RGB-D camera on the chassis bracket | [mobile_manipulator.urdf.xacro L125-136](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L125-L136), [gazebo.xacro L45-57](src/mobile_manipulator/description/gazebo.xacro#L45-L57) |
| R18 | IMU | [mobile_manipulator.urdf.xacro L117-124](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L117-L124), [gazebo.xacro L59-65](src/mobile_manipulator/description/gazebo.xacro#L59-L65) |
| R19 | Gazebo Harmonic | [bringup.launch.yaml L19-40](src/mobile_manipulator/launch/bringup.launch.yaml#L19-L40), [indoor.sdf L1-13](src/mobile_manipulator/worlds/indoor.sdf#L1-L13) |
| R20 | ROS 2 Jazzy | [build.sh L1-4](build.sh#L1-L4), [package.xml L7-48](src/mobile_manipulator/package.xml#L7-L48) |
| R21 | URDF/Xacro description | [mobile_manipulator.urdf.xacro L1-37](src/mobile_manipulator/description/mobile_manipulator.urdf.xacro#L1-L37), [ros2_control.xacro L1-24](src/mobile_manipulator/description/ros2_control.xacro#L1-L24), [gripper.xacro L1-86](src/mobile_manipulator/description/gripper.xacro#L1-L86) |
| R22 | MoveIt 2 planning and execution | [move_group.launch.py L7-21](src/mobile_manipulator_moveit_config/launch/move_group.launch.py#L7-L21), [mission_controller.py L220-239](src/mobile_manipulator/mobile_manipulator/mission_controller.py#L220-L239) |
| R23 | Nav2 navigation | [navigation.launch.yaml L1-16](src/mobile_manipulator/launch/navigation.launch.yaml#L1-L16), [nav2_params.yaml L1-40](src/mobile_manipulator/config/nav2_params.yaml#L1-L40), [nav2_params.yaml L90-99](src/mobile_manipulator/config/nav2_params.yaml#L90-L99), [nav2_params.yaml L230](src/mobile_manipulator/config/nav2_params.yaml#L230) |
| Extra | Additional SLAM mapping mode | [nav2_params.yaml L367-410](src/mobile_manipulator/config/nav2_params.yaml#L367-L410), [navigation.launch.yaml L4-15](src/mobile_manipulator/launch/navigation.launch.yaml#L4-L15) |

See TEST_RESULTS.md for evidence of live behavior. SLAM Toolbox was added separately at the student's request. The assessment requires Nav2.
