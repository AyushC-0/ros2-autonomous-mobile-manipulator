# Verification record

The test platform was WSL2 with ROS 2 Jazzy, Gazebo Sim 8.15.0 (Harmonic) and Python 3.12.3. Each mission started from a fresh indoor world. Separate Gazebo model queries measured the final poses. The robot used RGB-D measurements for the pickup target.

## Cradle-claw merge — December 21, 2026

The merged packages built successfully after refreshing the generated build and install directories to remove stale mesh symlinks. URDF and SDF validation passed, including the new `gripper_tcp` frame. All 41 package tests passed.

The [headless cradle-claw mission](evidence/revised/cradle-claw-check.txt) lifted the cube to 0.693 m, delivered it at (3.883, 1.515, 0.540) m and returned within 10.4 cm and 1.6° of home. The first launch stalled waiting for Gazebo world discovery. The successful retry used `GZ_IP=127.0.0.1 LIBGL_ALWAYS_SOFTWARE=1` in WSL.

## Revised obstacle course — December 18, 2026

The room now includes an orange aisle obstacle at (1.48, 0.90) m. Nav2 approaches the pickup station with a 0.72 m standoff and the RGB-D controller closes the final distance to 0.635 m. Delayed detections stop motion until a fresh measurement arrives. The transport route clears the obstacle via (0.8, 0.35) and (0.8, 1.62) m. The robot aligns before the aisle and return legs, then navigates to the delivery standoff at (3.24, 1.5) m.

Both packages built successfully, the URDF and SDF validated and all 24 package tests passed. The tests include the map and platform clearance, stale RGB-D reacquisition and heading alignment before an aisle leg. See the [build](evidence/revised/build.txt) and [test results](evidence/revised/tests.txt).

**Three consecutive autonomous trials and the five-pause trial passed.** Each trial launched a fresh world and measured the final poses independently using Gazebo.

| Trial | Cube height after lift (m) | Released cube x, y, z (m) | Home distance (cm) | Home heading error (degrees) |
|---|---:|---|---:|---:|
| [1](evidence/revised/run-1.log) | 0.693 | 3.839, 1.523, 0.540 | 8.7 | 1.8 |
| [2](evidence/revised/run-2.log) | 0.692 | 3.843, 1.550, 0.540 | 7.4 | 1.7 |
| [3](evidence/revised/run-3.log) | 0.693 | 3.834, 1.522, 0.540 | 9.2 | 1.8 |
| [Five pauses](evidence/revised/pause-1.log) | 0.693 | 3.814, 1.564, 0.540 | 7.1 | 1.7 |

The [consecutive-run output](evidence/revised/consecutive-checks.txt) and [pause-check output](evidence/revised/pause-checks.txt) record the full mission sequence. The five pauses occurred during initial navigation, pickup, the delivery heading turn, delivery navigation and release. Both commands exited successfully. Repeat the checks in a new evidence directory:

```bash
EVIDENCE_DIR=evidence/retest bash verify.sh 3
EVIDENCE_DIR=evidence/retest bash verify.sh 1 --pause
```

The new screenshots show the [Gazebo obstacle course](evidence/revised/gazebo.png), [RViz lift](evidence/revised/navigation.png) and [RViz approach](evidence/revised/approach.png) from the running revised simulation on a virtual display. The earlier [docking trial](evidence/revised/initial-run-2.log) exposed a stale camera update, and the subsequent [turn trial](evidence/revised/reacquisition-run-1.log) reached pickup but hit the rotation limit at the first aisle waypoint. These failures led to the reacquisition and sequential alignment changes verified above.

## Earlier Gazebo clock isolation

Two leftover indoor worlds published alternating simulation times near 3,799 s and 1,194 s. The previous supervisor interpreted those jumps as resets. The launcher now creates a private Gazebo partition by default, checks for a rewind to the first simulation second and prevents duplicate supervised launches on the same ROS domain.

All 21 tests passed. A GUI trial on a virtual display showed one statistics publisher. A duplicate launch on ROS domain 84 was rejected. One full reset while paused caused one restart. The robot reached pickup again and ROS received clock updates. Stopping the GUI process then stopped the server and left zero statistics publishers in the test partition. Some outgoing Nav2 nodes still required forced shutdown during the reset.

The restarted mission on the WSL desktop reached `Complete`. It reported the cube at (3.915, 1.530, 0.540) m and a home error of 9.6 cm in the map frame. The Gazebo server and ROS launch processes exited when the session was stopped.

The headless five-pause regression finished with zero resets. Gazebo measured the cube at (3.932, 1.557, 0.540) m and the robot 8.7 cm from home. The test exited successfully and its Gazebo and ROS launch processes stopped.

## Earlier restart after Gazebo Reset

The [GUI trial](evidence/gui-reset.txt) ran Gazebo and RViz on a virtual display. Gazebo's world control service received a pause and full reset during navigation, then a second pause, reset and immediate play during pickup. Each reset started a new pair of windows. The camera produced a 320 × 240 RGB frame after restart. The third session completed and returned within 11.3 cm and 1.5° of the starting pose. The cube finished at (3.921, 1.517, 0.540) m.

The linked GUI log contains selected startup, reset, mission and final pose lines. During teardown of the old world, Gazebo removed the dynamically spawned robot. The old collision monitor exited with a segmentation fault, and ROS launch escalated shutdown for some old processes after 10 seconds. The launcher waits for that session to exit before creating new controllers. The virtual renderer also reported the RViz indexed-map shader warning described below.

The reset monitor watches Gazebo's simulation time and iteration count. Test coverage includes a stationary clock, a paused reset and immediate play after a reset. [All 19 tests passed](evidence/reset-tests.txt). The independent [headless reset test](evidence/restarted-mission.txt) completed after a paused reset during navigation, with the robot 7.7 cm from home. Repeat with `bash verify.sh 1 --reset`.

## Earlier delivery turn and Gazebo pause checks

**Final headless run passed.** The [five-pause test](evidence/final-pause.txt) confirmed pause and resume during navigation, pickup, the aisle turn, transport and release. The [turn trace](evidence/final-turn.txt) shows 1.93° at the destination with zero velocity commands before release. Gazebo measured the cube at (3.903, 1.569, 0.540) m and the robot within 9.5 cm and 1.7° of home. Run `bash verify.sh 1 --pause` to repeat the mission and final pose checks.

The revised route ends the first leg facing along the aisle, turns using IMU feedback, and checks the heading again at the destination. The [initial pause trial](evidence/paused-mission.txt) completed after five pauses. In the [turn samples](evidence/turn-samples.txt), the heading held at 66.66° during the pause, then approached 1.61° and the commanded turn rate reached zero. At the platform the heading was 0.59°. The robot placed the cube and returned within 9.7 cm of home.

The final build uses odometry to measure translation independently of map corrections. Hitting the rotation limit cancels the goal and prevents an automatic retry. [All 16 tests passed](evidence/turn-tests.txt), including wraparound at ±180°, a normal U-turn, oscillation, cancellation and simulated deadlines.

The [uninterrupted mission](evidence/uninterrupted-mission.txt) on this build placed the cube at (3.910, 1.545, 0.540) m and returned within 10.6 cm and 1.6° of home.

One additional trial [reached release](evidence/turn-recheck.txt) before the test script stopped it. Gazebo resumed, but the service reply timed out. The script now checks the world's reported pause state after each request and retries if necessary. The mission also avoids publishing to a closed ROS context on shutdown.

The heading traces use degrees for `yaw`, simulation seconds for `sec`, m/s for `speed` and rad/s for `turn`. The commands come from `/cmd_vel` and the measured orientation comes from `/imu`. Repeated timestamps indicate a pause. The launch messages report heading in radians.

## Earlier autonomous trials

| Trial | Cube height after lift (m) | Released cube x, y, z (m) | Home distance (cm) | Home heading error (degrees) |
|---|---:|---|---:|---:|
| [1](evidence/run-1.log) | 0.693 | 3.912, 1.525, 0.540 | 9.2 | 1.9 |
| [2](evidence/run-2.log) | 0.693 | 3.892, 1.529, 0.540 | 9.0 | 1.8 |
| [3](evidence/run-3.log) | 0.693 | 3.932, 1.532, 0.540 | 9.7 | 1.9 |
| [4](evidence/run-4.log) | 0.693 | 3.904, 1.510, 0.540 | 6.9 | 1.8 |

The cube starts at a center height of 0.540 m. Lift verification requires a height above 0.620 m. The cube must remain above that threshold at the delivery station, then settle with its center within 0.22 m of each horizontal platform coordinate and 0.015 m of the expected height. The home limits are 20 cm and 10 degrees. These are project test criteria. The assignment gives no numerical tolerances.

## Build and runtime evidence

- [Build, dependency and model validation](evidence/build.txt) covers both packages, the URDF link tree and SDF validation. [Colcon tests](evidence/tests.txt) cover joint limits and forward kinematics for the solved poses, unreachable targets, image segmentation, depth rejection and world configuration.
- [Nodes](evidence/live_nodes.txt), [topics](evidence/live_topics.txt), [actions](evidence/actions.txt), [active controllers](evidence/controllers.txt) and [hardware interfaces](evidence/interfaces.txt) were inspected during live simulations.
- [TF graph](evidence/frames_2026-12-15_11.33.29.pdf) shows map, odom, base_link, all wheels, the arm, finger links, camera frames, IMU and LiDAR. [Scan](evidence/scan.txt), [IMU](evidence/imu.txt), [odometry](evidence/odom.txt), [depth](evidence/image_raw.txt), [camera calibration](evidence/camera_info.txt) and [obstacle cloud](evidence/obstacles.txt) are representative samples from subsystem and integration checks.
- [SLAM Toolbox snapshot](evidence/slam_snapshot.yaml) was saved with the companion PGM from the initial viewpoint. It is a mapping smoke test. The mission uses the separate occupancy map derived from the SDF with AMCL.
- [Gazebo](evidence/gazebo.png) and [RViz](evidence/navigation.png) were inspected using virtual displays connected to the simulation. Trials ran headlessly. The RViz image shows the robot and the RGB-D view during pickup.

## Runtime notes

The trial logs cover launch through mission completion and the final model queries. The first trial exposed shutdown problems in the controller plugin and Python subscribers after completion. The MoveIt launch now keeps the Jazzy controller library loaded through executor teardown. A second shutdown exposed an invalid ROS wait set when a signal arrived during a callback. The final Python handlers rethrow runtime errors while the ROS context is valid. [Isolated SIGINT tests](evidence/shutdown.txt) verified both handlers.

Gazebo reports SDF extension warnings for gz_frame_id. Sensor samples and TF confirm the frame names. Other observed diagnostics include startup waits for TF, controller timing warnings and MoveIt planner defaults. RViz on the virtual software renderer logged an indexed-map shader error and dropped some initial scan messages. The occupancy map, scan, model and RGB image were visible. The graphical displays were tested separately from the headless repetitions.

Trials 1?3 ran consecutively. Editing the verification wrapper during that batch caused a shell parsing error after all three measurements were recorded. Trial 4 used the saved wrapper from a fresh directory and exited with status 0. The [complete fourth session](evidence/final_session.log) includes shutdown and has no process failures or ROS error entries.
