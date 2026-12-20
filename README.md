# Autonomous mobile manipulator

STET302 · IoT & Robotics · CO4 · ROS 2 Jazzy and Gazebo Harmonic

The robot searches for a red 80 mm cube, picks it up from the gray pedestal, carries it to the green platform and returns to its starting pose. The movable cube rests on the fingers during transport. There is no simulated attachment, teleportation or manual grasp trigger.

**Project guide** · [Read the illustrated PDF](docs/Project_Guide.pdf) · [Download the editable Word document](docs/Project_Guide.docx) · [Requirements](REQUIREMENTS.md) · [Test results](TEST_RESULTS.md)

## Run on the existing WSL2 installation

The original build already resides in `~/ros2_ws`. Open a WSL terminal and run

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch mobile_manipulator mission.launch.yaml
```

The simulation starts automatically. Look for `Complete` in the launch output. To rebuild this installation, run `bash build.sh` from the project root before sourcing the workspace.

### Pause, resume or start over

Once the mission is running, use **Pause** and then **Play** in Gazebo. Keep the launch terminal open. Mission deadlines follow the simulated clock. In simulation the Nav2 lifecycle managers disable the heartbeat timeout so a long pause does not shut down navigation. This also disables automatic shutdown on a missed heartbeat from a failed node. Collision monitoring stays active.

After pickup the robot backs away and drives up the aisle. It stops, turns toward the green platform and reports `Heading settled` before driving forward. It checks alignment again before `Release`. A U-turn after release is part of the return trip. If the robot accumulates more than 210° of rotation without moving 12 cm during a navigation goal or alignment, the mission stops and reports a turn limit.

To start over, click the circular **Reset** button in Gazebo once, even if paused. Keep the launch terminal open. The robot is spawned after the world loads, so a full world reset removes it. The launcher detects the rewind and restarts Gazebo, RViz and the ROS nodes automatically. The windows close and reopen. Allow about a minute for navigation to begin. Old nodes may report shutdown errors as their robot disappears. Look for `Gazebo reset detected`, a new `Initialize` and then `Navigate to 0.880`.

Use **Ctrl+C** to stop. If you launched an older version before updating, stop that launch and run the command above once. Use `mission.launch.yaml` for automatic restart. The internal `session.launch.yaml` and the separate SLAM and bringup launches do not supervise resets.

Closing the Gazebo window also stops the mission. Only one supervised mission can run per user on a ROS domain. If you see `Mission already running`, use the open session or stop it before starting another one.

By default each mission launch gets its own Gazebo partition. For Gazebo CLI commands in a second WSL terminal, copy the `GZ_PARTITION=...` value printed at startup and run `export GZ_PARTITION=...` with that value first. ROS commands need no extra setting. If you set `GZ_PARTITION` yourself before launching, choose an unused partition to avoid sharing world clocks.

To test this headlessly from the project root, run `bash verify.sh 1 --pause` for five pauses or `bash verify.sh 1 --reset` to pause and reset during navigation. Both checks measure final robot and cube poses. The logs go to `evidence/pause-1.log` and `evidence/reset-1.log` respectively.

## Build from a new clone

Start with Ubuntu 24.04, ROS 2 Jazzy Desktop, Gazebo Harmonic, Git and rosdep. Use a GitHub account with repository access. This example uses a separate workspace to avoid conflicting with the original build.

```bash
git clone https://github.com/AyushC-0/ros2-autonomous-mobile-manipulator.git
cd ros2-autonomous-mobile-manipulator
export WS="$HOME/stet302_ws"
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install liburdfdom-tools python3-colcon-common-extensions ros-jazzy-teleop-twist-keyboard
# Run sudo rosdep init once if rosdep has never been initialized.
rosdep update
rosdep install --from-paths src --ignore-src -r -y
bash build.sh
source "$WS/install/setup.bash"
ros2 launch mobile_manipulator mission.launch.yaml
```

In each new terminal, source Jazzy, set `export WS="$HOME/stet302_ws"` and source `"$WS/install/setup.bash"`. The build creates symlinks to both source packages. Keep the clone in place.

### Launch options

Run one of these at a time after sourcing the workspace.

| Command after `ros2 launch mobile_manipulator` | Behavior |
|---|---|
| `display.launch.yaml` | Robot and joint sliders in RViz |
| `bringup.launch.yaml` | Gazebo, controllers, ROS bridge, scan filter and RViz |
| `mission.launch.yaml run_mission:=false` | Full stack without automatic actions |
| `mission.launch.yaml gui:=false rviz:=false` | Autonomous headless run |

The GUI needs WSLg and OpenGL. On a system with rendering problems try `export LIBGL_ALWAYS_SOFTWARE=1`. In RViz, use the map frame for navigation and base_link for standalone model display. Enable TF in Displays to inspect the frames. The standalone launch has no map server.

The mission launch opens Gazebo Sim and RViz. ROS 2 runs in the terminal and as background nodes. The launch uses Fast DDS over UDPv4 to avoid stale shared-memory locks after interrupted WSL sessions. If only one window is visible, check Alt+Tab first. Stop the existing launch with Ctrl+C before restarting it. If the ROS command line stalls in a separate terminal, run `export FASTDDS_BUILTIN_TRANSPORTS=UDPv4` in that terminal before checking `ros2 node list --no-daemon --spin-time 4`.

## Mapping with SLAM Toolbox

The supplied map matches the indoor SDF. The automatic demonstration uses AMCL on that map. To build a new map, start these commands in separate sourced shells, with no mission running.

```bash
ros2 launch mobile_manipulator bringup.launch.yaml fixed_frame:=map
ros2 launch mobile_manipulator navigation.launch.yaml slam:=True
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Explore the room and stop the base. From another sourced shell run

```bash
ros2 run nav2_map_server map_saver_cli -f "$HOME/indoor_slam"
```

To localize on the saved map, stop the mapping launch first. Restart Gazebo at the original home position and use `ros2 launch mobile_manipulator navigation.launch.yaml map:=$HOME/indoor_slam.yaml`. Use the exact capitalization `True` or `False` for the Jazzy Nav2 launch expression. SLAM and AMCL are alternative publishers of map to odom.

## Robot and task

- The chassis is 600 × 400 × 150 mm. Four continuous wheel joints drive a skid-steer base. Gazebo supplies wheel states, odometry and odom to base_link.
- The arm uses a vertical pedestal, yaw joint, two pitch links of 320 and 300 mm, and a wrist pitch joint. The two parallel prismatic fingers have support lips. The narrow pickup post provides space underneath the cube.
- The RGB-D detector synchronizes color and depth, extracts the largest valid red component and projects pixels using calibration and TF. The detector publishes the center in base_link. The pickup height is constrained by the platform geometry. The detector assumes a single red cube and a frontal approach.
- Nav2 uses NavFn, DWB with a rotation shim, AMCL and the filtered LiDAR scan. The robot reverses to clear each table before turning. The waypoints describe the open aisle in this particular room.
- The arm solver supplies joint goals to MoveIt 2. OMPL validates and plans motion, and ros2_control executes the trajectories. The planning scene includes the current table and a filtered RGB-D obstacle cloud. The gripper closes around the block with physical contacts. Gazebo model pose queries check the lift, retention and final placement independently of the camera. These checks make the demonstration simulation-specific.
- The delivery area is centered at (4.0, 1.5) m. If changing the world, update the map, station coordinates, grasp height, delivery checks and waypoints together.

## Inspect and test

The startup node checks the controller manager after each transition. If a load reply is lost, it can continue from the actual state of the controller. The mission waits for three active controllers and both finger transforms. The detector holds the obstacle cloud until both finger transforms are available at the image timestamp. It drops frames older than half a second.

If an older launch reports persistent missing transforms, check `ros2 control list_controllers`. With Gazebo running, `ros2 run mobile_manipulator start_controllers` resumes any incomplete transitions. If the mission process has already exited, stop that launch with Ctrl+C and relaunch the complete mission to reset the world.

```bash
ros2 node list
ros2 topic list -t
ros2 control list_controllers
ros2 topic echo /mission_status
ros2 topic echo /detected_object_pose --once
ros2 topic echo /scan --once --no-arr
ros2 topic echo /imu --once
ros2 topic echo /camera/depth/image_raw --once --no-arr
ros2 run tf2_tools view_frames
```

Each echo without `--once` runs until Ctrl+C. Detection messages are available while the camera sees the cube. The scan filter removes returns within the robot body from /scan_raw. The bridge maps /cmd_vel, /clock, /tf, /odom, /joint_states and the three sensors.

Run the following from the project directory with the simulation stopped.

```bash
(cd "${WS:-$HOME/ros2_ws}" && colcon test --packages-select mobile_manipulator mobile_manipulator_moveit_config && colcon test-result --verbose)
bash verify.sh 3
```

The verification script runs isolated headless worlds and checks Gazebo poses after each return. It writes logs to evidence/run-N.log. The recorded evidence and requirement mapping are described in TEST_RESULTS.md and REQUIREMENTS.md.

## Reference

The package layout, YAML launches, bridge direction conventions, Xacro structure and differential drive follow [the course diffbot example](https://github.com/saurabhsharma-git/diffbot/tree/2ec493c038f714384d70a5cd75bf2305399eb4ac). The robot, mounts, world and task code are original. Navigation parameters were adapted from the installed Jazzy nav2_bringup and SLAM Toolbox examples.

TEAM: Ayush Choudhary, Kunj Mistry, Roominesh Parate, Rudra Patel & Aaryan Rai
