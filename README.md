<div align="center">

<img src="https://capsule-render.vercel.app/api?type=waving&color=gradient&customColorList=6,11,20&height=210&section=header&text=Autonomous%20Mobile%20Manipulator&fontSize=42&fontAlignY=35&desc=Detect.%20Grasp.%20Deliver.%20Return.&descAlignY=58&fontColor=ffffff" width="100%" alt="Autonomous Mobile Manipulator - Detect. Grasp. Deliver. Return." />

<!-- readme-gen:start:badges -->
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?style=flat-square)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-orange?style=flat-square)](https://gazebosim.org/docs/harmonic/)
[![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB?style=flat-square&logo=python&logoColor=white)](https://www.python.org/)
[![24 tests passing](https://img.shields.io/badge/tests-24%20passing-brightgreen?style=flat-square)](evidence/revised/tests.txt)
<!-- readme-gen:end:badges -->

<br />

**An autonomous ROS 2 simulation that finds an 80 mm red cube on a gray pedestal, grasps it, carries it to the green delivery platform, and returns home.**

**STET302 · IoT & Robotics · CO4 · ROS 2 Jazzy · Gazebo Harmonic**

[Quick start](#quick-start) · [See the robot](#simulation-preview) · [Architecture](#how-it-works) · [Test evidence](#verified-results)

<!-- readme-gen:start:tech-stack -->
<p align="center">
  <img src="https://skillicons.dev/icons?i=python,ubuntu,bash,git&theme=dark" alt="Python, Ubuntu, Bash, and Git" />
</p>
<!-- readme-gen:end:tech-stack -->

</div>

---

## Contents

- [Project highlights](#project-highlights)
- [Simulation preview](#simulation-preview)
- [Quick start](#quick-start)
- [How it works](#how-it-works)
- [Verified results](#verified-results)
- [Project layout](#project-layout)
- [Collaborators & contributors](#collaborators--contributors)
- [Inspect and troubleshoot](#inspect-and-troubleshoot)
- [Requirements and reuse](#requirements-and-reuse)

## Project highlights

| 🤖 Autonomous navigation | 👁️ RGB-D perception |
|:---|:---|
| Nav2 plans indoor routes using AMCL, a saved occupancy map, LiDAR, and dynamic obstacle updates. The transport route deliberately clears the orange aisle hurdle. | The detector synchronizes color and depth, locates the red cube, and transforms its measured position into the robot frame for pickup. |
| 🦾 Physical manipulation | 🔁 Recoverable simulation |
| MoveIt 2 plans arm motion; `ros2_control` drives the arm and parallel gripper. Gazebo contact holds the cube during transport-no simulated attachment or teleportation. | Gazebo Harmonic, RViz, ROS 2, and the mission controller run together. The supervised mission supports pause, resume, and world reset. |

## Simulation preview

<p align="center">
  <img src="evidence/revised/gazebo.png" alt="Gazebo indoor world with the mobile manipulator, pickup station, orange aisle obstacle, and green delivery platform" width="49%" />
  <img src="evidence/revised/navigation.png" alt="RViz showing the mobile manipulator, RGB-D view, LiDAR scan, map, and navigation plan" width="49%" />
</p>

<p align="center">
  <em>Gazebo world and RViz navigation view</em>
</p>

<p align="center">
  <img src="evidence/revised/approach.png" alt="RViz close-up of the robot approaching the red cube using its camera" width="80%" />
</p>

<p align="center"><em>RGB-D-guided approach to the red cube</em></p>

**Robot camera view**

<p align="center">
  <a href="evidence/revised/simulation-camera.mp4">
    <img src="evidence/revised/simulation-camera-preview.gif" alt="Focused animated preview of the robot's actual RGB camera view; select to open the full MP4 recording" width="53%" />
  </a>
</p>

<p align="center"><em>Focused crop of the actual robot RGB camera feed, sized to the highlighted area. Select it to open the full, uncropped MP4.</em></p>

**Gazebo mission screen recording - start to finish**

<p align="center">
  <a href="evidence/revised/simulation-gazebo-screen.mp4">
    <img src="evidence/revised/simulation-gazebo-screen-preview.gif" alt="Animated preview of the real Gazebo mission screen recording; select to open the full MP4" width="100%" />
  </a>
</p>

This higher-resolution animated preview shows the actual Gazebo GUI recording of the autonomous mission from approach through pickup, obstacle avoidance, delivery, and return home, with multiple camera angles. GitHub displays the GIF inline; select it or [open/download the full H.264 Gazebo screen recording](evidence/revised/simulation-gazebo-screen.mp4) for the source video.

More mission logs, build output, and screenshots are in [`evidence/revised/`](evidence/revised/). The [project guide](docs/Project_Guide.pdf) has the illustrated walkthrough.

## Quick start

### Existing WSL2 installation

<details open>
<summary><strong>Launch the autonomous mission</strong></summary>

Open a WSL terminal and run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch mobile_manipulator mission.launch.yaml
```

Gazebo and RViz open automatically. Watch the terminal for `Complete`. Keep the launch terminal open while the simulation runs.

**Controls:** use **Pause** and **Play** in Gazebo to pause and resume; mission deadlines follow simulation time. To start over, click Gazebo's circular **Reset** button once, even if paused. A full reset removes the spawned robot, so the supervisor restarts Gazebo, RViz, and the ROS nodes; the windows may close and reopen. Allow about a minute for navigation to begin, and watch the launch output for `Gazebo reset detected`, `Initialize`, and `Navigate to 0.880`. Keep the launch terminal open. Press **Ctrl+C** there to stop everything.

</details>

<details>
<summary><strong>Build from a fresh clone</strong></summary>

Prerequisites: Ubuntu 24.04 on WSL2, ROS 2 Jazzy Desktop, Gazebo Harmonic, Git, and `rosdep`.

```bash
git clone https://github.com/AyushC-0/ros2-autonomous-mobile-manipulator.git
cd ros2-autonomous-mobile-manipulator
export WS="$HOME/stet302_ws"
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install liburdfdom-tools python3-colcon-common-extensions ros-jazzy-teleop-twist-keyboard
rosdep update
rosdep install --from-paths src --ignore-src -r -y
bash build.sh
source "$WS/install/setup.bash"
ros2 launch mobile_manipulator mission.launch.yaml
```

If `rosdep` has never been initialized on this machine, run `sudo rosdep init` once before `rosdep update`. The build creates symlinks into the workspace, so keep the clone in place.

</details>

<details>
<summary><strong>Choose a launch mode</strong></summary>

Run one mode at a time after sourcing ROS 2 and the workspace:

| Command | What opens |
|:---|:---|
| `ros2 launch mobile_manipulator mission.launch.yaml` | Full autonomous mission, Gazebo, and RViz |
| `ros2 launch mobile_manipulator mission.launch.yaml run_mission:=false` | Simulation and navigation stack without automatic actions |
| `ros2 launch mobile_manipulator mission.launch.yaml gui:=false rviz:=false` | Headless autonomous mission |
| `ros2 launch mobile_manipulator display.launch.yaml` | Standalone robot model and joint sliders in RViz |
| `ros2 launch mobile_manipulator bringup.launch.yaml` | Gazebo, controllers, sensor bridge, and RViz |

Only `mission.launch.yaml` supervises world resets. The internal `session.launch.yaml` and the separate SLAM and bringup launches do not. If an older launch was started before updating, stop it with **Ctrl+C** and launch the supervised mission again. Closing Gazebo also stops the mission.

</details>

## How it works

<!-- readme-gen:start:architecture -->
```mermaid
flowchart TB
    Human(["Mission launch"])
    World{{"Gazebo Harmonic<br/>robot, stations, hurdle"}}
    Sensors(("RGB-D · LiDAR · IMU"))
    Bridge[["ROS-Gazebo bridge"]]
    Detector{"RGB-D detector"}
    Mission(["Mission controller"])
    Nav[/"Nav2 · AMCL · map"/]
    MoveIt[["MoveIt 2"]]
    Control[("ros2_control")]
    RViz[/"RViz"/]

    Human --> Mission
    World --> Sensors --> Bridge
    Bridge --> Detector --> Mission
    Bridge --> Nav --> Control
    Mission --> Nav
    Mission --> MoveIt --> Control
    Control --> World
    Bridge --> RViz
    Nav --> RViz
```
<!-- readme-gen:end:architecture -->

### Mission flow

1. Navigate to the search pose and find the red cube with synchronized color and depth images.
2. Approach to a camera-guided standoff, then close the final distance using fresh detections.
3. Plan arm and gripper motions with MoveIt 2; verify that Gazebo shows the cube lifted.
4. Back away from the pickup station, clear the platform before turning, route west of the orange hurdle, and join the north aisle.
5. Align toward the green delivery platform. The mission reports `Heading settled` before driving forward, releases the cube at the platform centre measured from the robot's pose, and verifies its final Gazebo pose.
6. Turn around after delivery, return to the starting pose, and verify position and heading.

The cube is transported by physical contact between its weight and the gripper fingers. The delivery checks use the Gazebo model pose independently of the camera.

If the base rotates more than 210° without translating 12 cm during a navigation goal or alignment, the mission stops and reports a turn limit instead of continuing to spin.

<details>
<summary><strong>Robot and task details</strong></summary>

- The chassis is 600 × 400 × 150 mm with four continuous wheel joints driving a skid-steer base. Gazebo provides wheel states and odometry.
- The arm has a vertical pedestal, yaw joint, two pitch links of 320 mm and 300 mm, a wrist pitch joint, and two parallel prismatic fingers with support lips.
- The RGB-D detector synchronizes color and depth, finds the largest valid red component, and transforms its measured position into `base_link` using camera calibration and TF. It assumes one red cube and a frontal approach.
- Nav2 uses NavFn, DWB with a rotation shim, AMCL, a saved occupancy map, and filtered LiDAR. The aisle waypoints and map are specific to the included indoor world.
- MoveIt 2 uses OMPL to plan arm trajectories, and `ros2_control` executes them. Gazebo contact holds the cube during transport; there is no simulated attachment, teleportation, or manual grasp trigger.
- The delivery area is centered at (4.0, 1.5) m. If changing the world, update the map, station coordinates, grasp height, delivery checks, and waypoints together.

</details>

### Cradle claw gripper

The gripper is a two-finger parallel claw defined in [gripper.xacro](src/mobile_manipulator/description/gripper.xacro). Both jaws ride on guide rods in the gripper housing and carry rubber grip pads. A support lip under each jaw slides beneath the cube as the jaws close, so the cube rests on the lips when lifted.

- Stops at both ends of each lip cage the cube during transport. They stay below the cube while the jaws close.
- The jaw stroke is limited to 55 mm, so the lips stay 18 mm apart when the jaws close empty.
- The `gripper_tcp` frame marks the grasp centre that the arm solver targets.

[manipulation.py](src/mobile_manipulator/mobile_manipulator/manipulation.py) holds the arm and gripper geometry used by the mission. [test_gripper.py](src/mobile_manipulator/test/test_gripper.py) checks it against the URDF, the cube and the pickup post. To regenerate the claw meshes, run `python3 generate_meshes.py` with `trimesh` and `manifold3d` installed.

## Verified results

The cradle-claw revision built both ROS packages, validated the robot model, and passed all **41 package tests**. A [complete Gazebo trial with the new claw](evidence/revised/cradle-claw-check.txt) also passed, delivering the cube and returning within 10.4 cm of home. The following recorded trials use the earlier gripper from the revised obstacle-course version. Three consecutive autonomous runs and a run with five simulation pauses completed successfully.

| Trial | Cube delivered at (x, y, z) m | Robot distance from home |
|:---|:---|---:|
| [Run 1](evidence/revised/run-1.log) | 3.839, 1.523, 0.540 | 8.7 cm |
| [Run 2](evidence/revised/run-2.log) | 3.843, 1.550, 0.540 | 7.4 cm |
| [Run 3](evidence/revised/run-3.log) | 3.834, 1.522, 0.540 | 9.2 cm |
| [Five pauses](evidence/revised/pause-1.log) | 3.814, 1.564, 0.540 | 7.1 cm |

See the [full verification record](TEST_RESULTS.md), [test output](evidence/revised/tests.txt), and [build output](evidence/revised/build.txt) for details.

## Project layout

```text
Autonomous_Robot/
├── .github/skills/readme-generator/    # Repo-local README authoring skill
├── .readme-gen.json                    # README style and badge preferences
├── docs/                              # Illustrated project guide
├── evidence/revised/                  # Latest build, tests, screenshots, and runs
├── src/
│   ├── mobile_manipulator/
│   │   ├── config/                    # Mission, Nav2, and controller parameters
│   │   ├── description/               # URDF/Xacro robot and Gazebo plugins
│   │   ├── launch/                    # Simulation, mission, navigation, and display
│   │   ├── maps/                      # Indoor occupancy map
│   │   ├── mobile_manipulator/        # Mission, perception, and control nodes
│   │   ├── test/                      # ROS package tests
│   │   └── worlds/                    # Gazebo indoor world
│   └── mobile_manipulator_moveit_config/ # MoveIt 2 planning configuration
├── build.sh                           # Build and validate both ROS packages
├── verify.sh                          # Headless mission and pose verification
├── README.md                          # This interactive project guide
├── REQUIREMENTS.md                    # Assignment requirement mapping
└── TEST_RESULTS.md                    # Detailed test and simulation evidence
```

## Inspect and troubleshoot

<details>
<summary><strong>Inspect nodes, topics, controllers, and mission state</strong></summary>

Run these commands in a sourced ROS terminal while the simulation is open:

```bash
ros2 node list
ros2 topic list -t
ros2 control list_controllers
ros2 topic echo /mission_status
ros2 topic echo /detected_object_pose --once
ros2 topic echo /camera/image_raw --once --no-arr
ros2 topic echo /camera/depth/image_raw --once --no-arr
ros2 topic echo /scan --once --no-arr
ros2 topic echo /scan_raw --once --no-arr
ros2 topic echo /imu --once
ros2 run tf2_tools view_frames
```

Detection messages are available when the camera sees the cube. Commands using `--once` exit after one message; other topic echoes run until **Ctrl+C**.
The sensor bridge connects Gazebo with ROS topics including `/cmd_vel`, `/clock`, `/tf`, `/odom`, `/joint_states`, and the camera and LiDAR streams.

</details>

<details>
<summary><strong>Map the room with SLAM Toolbox</strong></summary>

Stop the mission first. In separate sourced terminals, start Gazebo, SLAM, and keyboard teleoperation:

```bash
ros2 launch mobile_manipulator bringup.launch.yaml fixed_frame:=map
ros2 launch mobile_manipulator navigation.launch.yaml slam:=True
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

After exploring the room, save the map from another sourced terminal:

```bash
ros2 run nav2_map_server map_saver_cli -f "$HOME/indoor_slam"
```

SLAM and AMCL are alternative publishers of the `map → odom` transform. Stop the mapping launch before starting localization with a saved map.

</details>

<details>
<summary><strong>Common fixes</strong></summary>

| Symptom | What to try |
|:---|:---|
| Gazebo opens but RViz is not visible | Check **Alt+Tab** for a second window. |
| Rendering problems under WSLg | In the launch terminal, try `export LIBGL_ALWAYS_SOFTWARE=1` before launching. |
| Gazebo cannot discover its own world services under WSL2 | For a simulation confined to WSL, try `export GZ_IP=127.0.0.1` and `export LIBGL_ALWAYS_SOFTWARE=1` in the launch terminal, then relaunch. |
| ROS CLI stalls in another terminal | Source the same workspace and set `export FASTDDS_BUILTIN_TRANSPORTS=UDPv4`. |
| Gazebo CLI in another terminal cannot find the world | Copy the `GZ_PARTITION=...` value printed at startup and export that value in the terminal. |
| `Package 'mobile_manipulator' not found` | Source Jazzy and the workspace that contains this project; rebuild with `bash build.sh` if needed. |
| Robot disappears after a Gazebo reset | Keep the supervised mission launch running; it detects the rewind and restarts the world and ROS nodes. |
| Controllers are not active | Check `ros2 control list_controllers`; with Gazebo running, try `ros2 run mobile_manipulator start_controllers`. |

Only one supervised mission should run per ROS domain. Stop an existing launch with **Ctrl+C** before starting another.
Each mission launch selects its own Gazebo partition. For Gazebo CLI commands from another terminal, copy the printed `GZ_PARTITION` value and export it first; ROS commands need no extra setting. If setting the partition manually, use an unused value.

</details>

<details>
<summary><strong>Run automated checks</strong></summary>

With the simulation stopped, from the project root:

```bash
(cd "${WS:-$HOME/ros2_ws}" && colcon test --packages-select mobile_manipulator mobile_manipulator_moveit_config && colcon test-result --test-result-base build/mobile_manipulator --verbose)
EVIDENCE_DIR=evidence/retest bash verify.sh 3
EVIDENCE_DIR=evidence/retest bash verify.sh 1 --pause
EVIDENCE_DIR=evidence/retest bash verify.sh 1 --reset
```

`verify.sh` runs isolated headless worlds and checks the robot and cube poses in Gazebo. The pause and reset modes exercise mission recovery during navigation. `EVIDENCE_DIR` keeps new logs separate from the checked-in evidence.

</details>

## Requirements and reuse

- **Requirements:** see the [assignment mapping](REQUIREMENTS.md).
- **Project guide:** [illustrated PDF](docs/Project_Guide.pdf) · [editable Word document](docs/Project_Guide.docx).
- **Reference:** package layout, YAML launch conventions, bridge directions, Xacro structure, and differential-drive patterns were informed by the [course diffbot example](https://github.com/saurabhsharma-git/diffbot/tree/2ec493c038f714384d70a5cd75bf2305399eb4ac) ([repository](https://github.com/saurabhsharma-git/diffbot.git)). Navigation parameters were adapted from the installed Jazzy `nav2_bringup` and SLAM Toolbox examples. The robot, mounts, world, and task code are original.
- **Reuse:** the ROS package metadata declares `All rights reserved`; this repository does not include an open-source license. Do not assume permission to reuse the project.

## Collaborators & contributors

- Rudra Patel - 2024SEPVUGP0037
- Ayush Choudhury - 2024SEPVUGP0088
- Kunj Mistry - 2024SEPVUGP0085
- Aaryan Rai - 2024SEPVUGP0004
- Roominesh Parate - 2024SEPVUGP0041

<div align="center">

<a href="https://github.com/AyushC-0/ros2-autonomous-mobile-manipulator">Source</a> ·
<a href="https://github.com/AyushC-0/ros2-autonomous-mobile-manipulator/graphs/contributors">Contributors</a> ·
<a href="#contents">Back to contents ↑</a>

<br /><br />

<img src="https://capsule-render.vercel.app/api?type=waving&color=gradient&customColorList=6,11,20&height=100&section=footer" width="100%" alt="" />

</div>
