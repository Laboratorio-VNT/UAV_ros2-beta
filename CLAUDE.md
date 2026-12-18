# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

ROS2 Jazzy workspace that flies a PX4-controlled multirotor autonomously, either in Gazebo or in Unreal Engine 5 via Cosys-AirSim. On top of basic telemetry bridging, it runs a waypoint/obstacle-avoidance mission (`uav_mission`) and a YOLO-based perception pipeline (`uav_perception`) that lets the drone search for people/objects, approach one, and orbit it stopping at four faces to photograph it, before moving on to the next.

All code comments, docstrings, log messages, and the four `docs/*.md` guides are written in Rioplatense Spanish; identifiers (functions, topics, params) are in English. Match this when editing.

## Build

```sh
source /opt/ros/jazzy/setup.bash
colcon build                                          # whole workspace
colcon build --packages-select uav_mission uav_perception   # just these
source install/setup.bash
```

**After changing any `.msg` file**, rosidl's cache can go stale and silently keep the old schema:
```sh
rm -rf build/uav_msgs install/uav_msgs && colcon build --packages-select uav_msgs
```

## Test / lint

```sh
colcon test --packages-select bridge_foxglove   # the only package with ament linters wired up
colcon test-result --verbose
```

There is no functional unit-test suite. The pure-Python modules (`avoidance.py`, `inspection.py`, `projection.py` — see Architecture) have no `rclpy` dependency and are meant to be exercised directly with a throwaway script and `python3 script.py`, no ROS/colcon needed. `fake_px4` (see below) is the integration-level equivalent — it validates the full mission state machine against a scripted PX4+sensor+camera double, in under a minute, without Unreal.

## Running the simulation

```sh
./launch_sim.sh          # Gazebo backend
./launch_sim_unreal.sh   # Unreal + Cosys-AirSim backend (needs Unreal already in Play)
./stop_sim.sh            # tear down
```

Both scripts assume a sibling layout — `dependencias/{PX4-Autopilot,micro/Micro-XRCE-DDS-Agent}` (and, for the Unreal path, `dependencias/Cosys-AirSim`) next to this repo, one level up. `./setup_workspace.sh` scaffolds that. Everything launches inside one tmux session named `uav_sim` (windows `infra` and `nodos`); **ROS2 CLI commands (`ros2 topic echo`, etc.) only reliably discover the graph from inside that same tmux session** — WSL2's networking mode breaks cross-terminal discovery.

`launch_sim_unreal.sh` accepts `YOLO=0` and `TRACKER=0` to skip those nodes. Flying a mission (`ros2 launch uav_mission mission.launch.py`, then `ros2 service call /mission/start|/mission/inspect std_srvs/srv/Trigger`) is not launched automatically by either script — start it by hand in its own pane, and don't Ctrl-C that pane once armed except to trigger the safety landing (see `land_on_shutdown` below).

To iterate on `uav_mission` without Unreal/GPU at all:
```sh
ros2 run uav_mission fake_px4 --ros-args -p targets:="[14.0, 0.0, -0.85]"
ros2 run uav_perception target_tracker   # optional, only needed to test /mission/inspect
ros2 launch uav_mission mission.launch.py
```

## Architecture

### No MAVROS — uXRCE-DDS only

PX4 talks to ROS2 exclusively through the Micro XRCE-DDS Agent and the `px4_msgs` submodule (pinned to `release/1.15`, but frequently locally re-synced to whatever firmware is actually running — see README step 5). There is no MAVROS anywhere in this stack. **PX4 versions some uORB topics**, and the firmware currently in use publishes `/fmu/out/vehicle_local_position_v1` and `/fmu/out/vehicle_status_v1` rather than the unversioned names — every subscriber must use the versioned name or it silently receives nothing (the topic exists, `ros2 topic list` shows it, but zero messages ever arrive). Also non-obvious: every subscription to `/fmu/out/*` must use `QoSProfile(reliability=BEST_EFFORT, durability=VOLATILE)` to match PX4's publisher, or the same silent-nothing-arrives failure happens.

### Five packages

- **`px4_msgs`** — git submodule, upstream PX4 message/service definitions. Don't run `git submodule update` on it once it's been locally re-synced to match the firmware (see README §5) — that resyncs are unversioned, intentional local changes.
- **`uav_msgs`** — `MissionStatus.msg` (mission FSM state + telemetry) and `Target.msg`/`TargetArray.msg` (detected-object positions in NED). `ament_cmake`/rosidl package.
- **`bridge_foxglove`** — three small nodes translating PX4 topics into things Foxglove/rviz like: `odom_tf_broadcaster` (NED→ENU, publishes TF), `gps_bridge`, `speed_bridge`. Independent of the mission/perception stack; nothing else depends on it.
- **`uav_perception`** — `yolo_detector` (runs Ultralytics YOLO on `/camera`, publishes `vision_msgs/Detection2DArray` in pixel space) and `target_tracker` (un-projects those detections into world-frame `Target`s using camera intrinsics + PX4 pose, associates them into persistent tracks, publishes `/tracking/targets`). Geometry lives in `projection.py`, a pure-Python module (camera↔world math, tested via its inverse-consistency round trip, not against ROS).
- **`uav_mission`** — the flight code. See below.

### `mission_node` is the sole owner of the OFFBOARD stream

Exactly one node ever publishes to `/fmu/in/trajectory_setpoint` / `/fmu/in/offboard_control_mode` / `/fmu/in/vehicle_command`: `mission_node`. Nothing else should. It runs a flat state machine (`STATE_IDLE` → `ARMING` → `TAKEOFF` → `NAVIGATE` ⇄ `AVOID` / `SEARCH` → `APPROACH` → `ORBIT` → ... → `RETURN` → `LAND` → `DONE`, states defined in `uav_msgs/MissionStatus.msg`) ticked by one 20 Hz timer. `/mission/start` flies the configured waypoints as-is; `/mission/inspect` reuses the same waypoints as *search points* — at each one the drone spins 360° with the camera, and any confirmed `Target` short-circuits into an approach-and-orbit instead.

Position control is never a straight line to the target. A **carrot** (`self._carrot`, a NED point) is advanced toward the goal at a bounded speed and clamped to `max_lead` metres of the vehicle (`_clamp_lead`); PX4 tracks the carrot via `TrajectorySetpoint.position`, velocity/acceleration left `NaN`. Every new maneuver (orbit, search-spin, approach) is implemented by deciding where the carrot goes each tick, not by touching PX4 mode/velocity fields directly. `_ramped_speed()` eases the carrot's speed in over `nav.accel_ramp_sec` whenever horizontal flight resumes from a standstill (post-takeoff, post-emergency-freeze, post-resume) — PX4 responds to an instant 0→cruise_speed step with a hard pitch, which points the (attitude-fixed, unfiltered) horizontal range sensors at the ground.

Obstacle avoidance (`avoidance.py`: `ObstacleMonitor` + `DetourPlanner`) and orbit/search geometry (`inspection.py`: `OrbitPlanner`, target selection/dedup) are both pure-Python — no `rclpy` import — specifically so the maneuver logic can be unit-tested in a bare interpreter. `mission_node.py` is the only place that touches ROS.

**Sensor debouncing is load-bearing, not decorative.** Cosys-AirSim's five `Distance` sensors have been observed to intermittently report identical, synchronized, momentarily-negative-or-near-zero readings across all five topics at once while the vehicle is actively maneuvering — root cause not found despite tracing the raycast/pose-composition chain through Cosys-AirSim's C++ source; a plausible race in that engine's physics-vs-RPC sampling. Every avoidance decision point therefore requires a reading to *persist* before acting on it: `avoid.emergency_hold` (before the front-proximity freeze engages), `avoid.trigger_hold` (before a detour maneuver even starts), `avoid.blocked_hold` (before "obstacles both sides" is treated as a real dead end). Do not remove these debounces to make avoidance "more responsive" — without them the mission reliably self-aborts within the first few seconds of any horizontal flight.

### NED/FRD everywhere in `uav_mission`

Positions are `(north, east, down)`, bearings are radians with 0 = North, positive = clockwise/East, matching `TrajectorySetpoint.yaw`. `bridge_foxglove/odom_tf_broadcaster.py` is the one place that converts to ENU (for TF/Foxglove); nothing in `uav_mission` or `uav_perception` uses TF or ENU internally, including the camera→world projection in `target_tracker`.

### Docs

`docs/migracion-gazebo-a-unreal.md`, `docs/mision-y-evasion.md`, `docs/yolo-deteccion.md`, `docs/seguimiento-e-inspeccion.md` — each covers one feature layer in depth (Unreal/AirSim setup gotchas, the avoidance algorithm, YOLO/pip pitfalls, the search+orbit design) and is linked from the root `README.md`. Read the relevant one before changing that layer; they document a number of non-obvious upstream/environment traps (AirSim `Sensors` config replacing rather than extending defaults, numpy/opencv version pinning against `cv_bridge`, etc.) that are easy to rediscover the hard way otherwise.
