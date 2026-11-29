# ROS 2 Mastery: Autonomous Photo-Survey Robot

**ROS 2 Jazzy · Nav2 · slam_toolbox · AMCL · Gazebo Harmonic · Python · C++ · Docker**

![Nav2 driving my_bot to the survey point](docs/demo_2.gif)
![RViz2 setup](docs/demo_1.gif) 

A differential-drive robot, built from scratch in URDF/Xacro, that maps a room with SLAM,
localizes with AMCL, drives to a survey point with Nav2, takes four photos (one in each direction)
and comes back home. A Python mission executor handles retries, recovery behaviours and
timeouts, and writes every run to a CSV so reliability is **measured**, not assumed.

This repository also contains every package from a 48-day ROS 2 course
(turtlesim → topics/services/actions → tf2 → URDF → Gazebo → SLAM → Nav2). See [Course work](#course-work).

---

## Results: baseline missions (2026-11-29)

Three consecutive autonomous missions: home → survey point (2.0, −1.5) → 4 photos → home.
Raw data: [`docs/results/runs_baseline_1-3.csv`](docs/results/runs_baseline_1-3.csv). All times are **simulation seconds**.

| Run | Result | Total | To survey point | Photos | Back home | Retries | Nav2 recoveries |
|---|---|---|---|---|---|---|---|
| 1 | ✅ success | 23.2 s | 6.9 s | 4 / 4 | 8.6 s | 0 | 0 |
| 2 | ✅ success | 22.1 s | 5.9 s | 4 / 4 | 8.6 s | 0 | 0 |
| 3 | ✅ success | 22.2 s | 6.1 s | 4 / 4 | 8.6 s | 0 | 0 |

| Metric | Value |
|---|---|
| Mission time | mean **22.5 s** · median 22.2 s · σ 0.6 s |
| Legs completed on the first attempt | 6 / 6 |
| Photos saved | 12 / 12, each frame stamped ≥ 0.5 s after the capture request |

> **Scope note:** these are the first three runs of a 10-run session. Later runs in that session failed
> with Nav2 goal rejections ([full log](docs/results/runs_2026-11-29.csv)). The cause is being
> investigated under [Known issues](#known-issues--next-steps), and this table will be replaced by a
> full multi-run trial once it's fixed.

---

## What the robot does

```
HOME (0,0)  ──Nav2──▶  SURVEY POINT  ──4 × (photo, spin 90°)──▶  ──Nav2──▶  HOME
                 │                                                  │
                 └── on failure: clear costmaps → spin → retry (≤3) ┘   always tries to return home
```

Each run records: success, total time, per-leg time / attempts / Nav2 recoveries,
photos saved, and a **failure reason** (e.g. `home: goal rejected after 3 attempts`).

## Architecture

```mermaid
flowchart LR
  subgraph GZ["Gazebo Harmonic"]
    R["my_bot<br/>DiffDrive · gpu_lidar · camera<br/>JointStatePublisher"]
  end
  R <-->|ros_gz_bridge| B["/clock /cmd_vel /odom /tf<br/>/scan /camera/image_raw"]
  B --> RSP["robot_state_publisher<br/>(URDF/Xacro)"]
  B --> AMCL["AMCL<br/>(map → odom)"]
  MS["map_server<br/>room.yaml"] --> AMCL
  AMCL --> NAV["Nav2<br/>bt_navigator · planner (NavFn)<br/>controller (MPPI) · behaviors"]
  NAV -->|/cmd_vel| B
  M["photo_mission<br/>(nav2_simple_commander)"] -->|NavigateToPose · Spin<br/>clear costmaps| NAV
  B -->|camera/image_raw| M
  M --> OUT[("runs.csv<br/>run_NNN/photo_*.png")]
```

**TF tree** (REP-105): `map → odom → base_footprint → base_link → {wheels, casters, laser, camera_link → camera_optical_frame}`

## Packages

| Package | Type | Contents |
|---|---|---|
| [`my_bot_description`](src/my_bot_description) | ament_cmake | URDF/Xacro robot (2 drive wheels, 2 casters, lidar, camera), inertia macros, Gazebo plugins |
| [`my_bot_gazebo`](src/my_bot_gazebo) | ament_cmake | `obstacles.sdf` world (6 × 6 m room, box, pillar), bridge config, `sim.launch.py` (GUI or headless) |
| [`my_bot_navigation`](src/my_bot_navigation) | ament_cmake | slam_toolbox + Nav2 parameters, saved map, `slam.launch.py`, `nav.launch.py` |
| [`my_bot_mission`](src/my_bot_mission) | ament_python | `photo_mission` (mission executor), `analyze_runs` (metrics), `nav_to`, `capstone.launch.py` |

### Robot

| Property | Value |
|---|---|
| Chassis | 0.40 × 0.30 × 0.08 m, 2 kg |
| Drive | differential, wheel radius 0.05 m, separation 0.35 m |
| Support | front + rear spherical casters (zero friction) |
| Lidar | 360 samples, 0.12–8 m, σ = 1 cm noise |
| Camera | 640 × 480, 62° HFOV, 15 Hz, optical frame per REP-103 |
| Footprint (Nav2) | rectangle `[[0.23, 0.20], [0.23, -0.20], [-0.21, -0.20], [-0.21, 0.20]]` |

## Quick start

### Native (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-simple-commander ros-jazzy-slam-toolbox ros-jazzy-xacro \
  ros-jazzy-cv-bridge python3-opencv

mkdir -p ~/ros2_ws && cd ~/ros2_ws
git clone https://github.com/sohamify/ros2-mastery.git .
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install && source install/setup.bash
```

```bash
# 1. Simulation only (drive with teleop_twist_keyboard)
ros2 launch my_bot_gazebo sim.launch.py

# 2. Build a map
ros2 launch my_bot_navigation slam.launch.py
ros2 run nav2_map_server map_saver_cli -f src/my_bot_navigation/maps/room

# 3. Full capstone: sim + Nav2 + mission, N runs
ros2 launch my_bot_mission capstone.launch.py runs:=10 rviz:=false
ros2 run my_bot_mission analyze_runs            # summary of ~/capstone_runs/runs.csv
```

Launch arguments: `runs`, `target_x`, `target_y` (always write floats, e.g. `2.0`), `headless`, `rviz`.

### Docker

```bash
docker build -t my_bot:jazzy -f docker/Dockerfile .

# headless trials, results land in ~/capstone_runs on the host
docker run --rm -it -v ~/capstone_runs:/root/capstone_runs my_bot:jazzy \
  ros2 launch my_bot_mission capstone.launch.py headless:=true rviz:=false runs:=5

# with GUI on Windows/WSLg
docker run --rm -it -v /tmp/.X11-unix:/tmp/.X11-unix -v /mnt/wslg:/mnt/wslg \
  -e DISPLAY -e WAYLAND_DISPLAY -e XDG_RUNTIME_DIR -e PULSE_SERVER \
  -v ~/capstone_runs:/root/capstone_runs my_bot:jazzy \
  ros2 launch my_bot_mission capstone.launch.py runs:=1
```

The image copies only the four `my_bot_*` packages, and `rosdep install` runs at build time,
so a missing `<depend>` in a `package.xml` fails the build instead of at runtime.

## Mission design decisions

| Decision | Why |
|---|---|
| `nav2_simple_commander` instead of hand-written callback chains | Sequential logic with retries, timeouts and branches stays readable |
| Mission-level timeout + cancel on every Nav2 task | The mission can never hang forever, even if Nav2's own timeouts don't fire |
| Recovery between attempts: **clear costmaps → spin 90°** | Forget stale obstacles, give the lidar a fresh view |
| **Always attempt the home leg**, even if the survey leg failed | A robot that strands itself is the worst outcome |
| Photos only from frames stamped **≥ 0.5 s after the request** | Never save a frame captured while the robot was still turning |
| Camera subscription and all timing on the node that is always spun | Under `use_sim_time`, a node that isn't spun has a **frozen clock** (see notes) |
| `setInitialPose` once per session, never between runs | Resetting AMCL to "home" when slightly off home would inject error |
| Every failure records a reason string | The CSV says *what* to fix, not just *that* it failed |

## Engineering notes: problems found and fixed

These are real failures from building this project, each diagnosed from data.

1. **The lidar saw the floor as a wall.** The scan read 0.47 m ahead and `inf` behind, and SLAM produced a
   smeared map twice the room's size. Cause: with one rear caster, the centre of mass was outside the
   support polygon, so the robot tipped nose-down. Fix: add a front caster. Verified with scan ranges
   (3.03/3.06 m behind, 2.84/2.85 m ahead) and a clean 140 × 140 map.
2. **Flood of "Detected jump back in time".** Two Gazebo instances were both publishing `/clock`.
   Fix: a cleanup alias that kills stale ROS/Gazebo processes and stops the daemon before every launch.
3. **Nav2 bringup aborted.** The global costmap timed out waiting for `map → odom` because AMCL had no
   initial pose. The `set_initial_pose` block had been pasted under **`velocity_smoother:`** instead of
   `amcl:`. ROS doesn't warn about parameters a node never reads. Found with
   `ros2 param get /amcl set_initial_pose` → `False` and `grep -n "^[a-z_]*:"` to map lines to nodes.
4. **A "5 s" photo timeout expired in 50 ms.** Under `use_sim_time`, a node's clock only advances when
   that node processes `/clock`. The mission node wasn't spun during the 20 s drive, so its clock was
   frozen, then jumped forward on the first spin. Fix: put the camera subscription and all timing on the
   navigator node, which is spun continuously. The log now prints frame stamp vs request time as proof.
5. **`controller_server` refused to configure.** Lowering `controller_frequency` to 10 Hz without changing
   MPPI's `model_dt` (0.05 s) violates *period ≤ model_dt*. Fix: `model_dt: 0.1`, `time_steps: 28`
   (same 2.8 s horizon, about half the compute).
6. **Random navigation aborts on a busy laptop.** "Timed out waiting for action server to acknowledge
   goal request for compute_path_to_pose": the BT's 20 ms acknowledgement timeout was too short with
   Gazebo, RViz and MPPI sharing the CPU. Fix: `default_server_timeout: 200`. The mission's retry logic
   recovered from this before the root cause was fixed, which validated the retry design.
7. **Multi-threading deadlock (earlier lessons).** A synchronous service call inside a callback on a
   single-threaded executor never returns. Fixed with `call_async`, then with a
   `MultiThreadedExecutor` and callback groups.

## Known issues / next steps

- [ ] **Map vs. live-scan misalignment.** In the recording, the static map's walls are rotated about 10°
      relative to the laser scan, and the box and pillar each appear twice (once from the map, once
      from the scan). Likely cause: the map was recorded after odometry had already drifted, so the map
      contents are rotated relative to the world. Plan: rebuild the map from a freshly started simulation,
      then check AMCL against Gazebo ground truth (`gz model -m my_bot -p`, target within 10 cm / 5°).
- [ ] **Goal rejections from run 5 onward.** Diagnose from the Nav2 log around the first rejection
      (lifecycle state of `bt_navigator`, tf availability). Mission improvement: if a goal is
      *rejected*, check Nav2's lifecycle state and stop the batch (fail fast) instead of
      retrying an unavailable server.
- [ ] Failure-injection tests: unreachable goal, path blocked mid-run, leg timeout, camera missing, narrow passage.
- [ ] Re-run 10 trials after the fixes, then a one-parameter tuning comparison (`inflation_radius` 0.70 vs 0.45).
- [ ] Headless Docker trial results.
- [ ] Replace MPPI with Regulated Pure Pursuit and compare CPU load and success rate.

## Repository layout

```
ros2-mastery/                  ← colcon workspace root (~/ros2_ws)
├── README.md
├── .gitignore  .dockerignore
├── docker/
│   ├── Dockerfile
│   └── entrypoint.sh
├── docs/
│   ├── demo.gif
│   ├── images/                ← survey photos, RViz/Gazebo screenshots
│   └── results/
│       └── runs_2026-11-29.csv
└── src/
    ├── my_bot_description/    ← capstone
    ├── my_bot_gazebo/         ← capstone
    ├── my_bot_navigation/     ← capstone
    ├── my_bot_mission/        ← capstone
    ├── robot_interfaces/      ← custom msg/srv/action
    ├── turtle_controller_py/  turtle_controller_cpp/
    ├── lesson3_qos/  lesson3_qos_cpp/
    ├── lesson4_py/   lesson4_cpp/
    ├── lesson5_py/   lesson5_cpp/
    ├── lesson6_py/   lesson6_cpp/
    ├── lesson7_bringup/
    └── lesson8_py/   lesson8_cpp/
```

## Course work

| Lesson | Topic | Packages |
|---|---|---|
| 1–2 | Nodes, topics, turtlesim control (square, go-to-goal) in Python **and** C++ | `turtle_controller_py`, `turtle_controller_cpp` |
| 3 | QoS: reliability, durability, depth, compatibility, latching | `lesson3_qos`, `lesson3_qos_cpp` |
| 4 | Custom interfaces with rosidl (`RobotStatus`, `SetMode`, `MoveToPoint`) | `robot_interfaces`, `lesson4_*` |
| 5 | Services, executors, callback groups, the sync-call deadlock | `lesson5_py`, `lesson5_cpp` |
| 6 | Actions: server with feedback/cancel, clients, patrol | `lesson6_py`, `lesson6_cpp` |
| 7 | Parameters, launch files, bringup | `lesson7_bringup` |
| 8 | tf2: static/dynamic broadcasters, listeners, frame math | `lesson8_py`, `lesson8_cpp` |
| 9 | URDF/Xacro robot description, inertia, robot_state_publisher | `my_bot_description` |
| 10 | Gazebo Harmonic, ros_gz_bridge, sensors, sim time | `my_bot_gazebo` |
| 11 | SLAM with slam_toolbox, occupancy grids | `my_bot_navigation` |
| 12 | AMCL + Nav2: lifecycle, costmaps, planners, controllers | `my_bot_navigation` |
| 13 | Capstone: mission executor, metrics, Docker | `my_bot_mission`, `docker/` |

## License

MIT