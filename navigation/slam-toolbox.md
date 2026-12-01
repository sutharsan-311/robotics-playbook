# SLAM with slam_toolbox

`slam_toolbox` is the standard 2D SLAM package for ROS 2 — it replaced the aging `gmapping` and brings pose-graph optimization, lifelong mapping, and map serialization to production robots.

## What it is

`slam_toolbox` (by Steve Macenski) is a full SLAM stack built around a Karto-based scan matcher and a Ceres Solver pose-graph optimizer. It ships five operating modes via separate launch files:

| Mode | Launch file | Use case |
|---|---|---|
| Online Async | `online_async_launch.py` | Real-time mapping; drops scans when busy |
| Online Sync | `online_sync_launch.py` | Full accuracy; can lag if compute is tight |
| Lifelong | `lifelong_launch.py` | Continuously refine an existing map |
| Localization | `localization_launch.py` | Localize in a saved pose-graph (AMCL alternative) |
| Offline | `offline_launch.py` | Post-process from a bag file |

When used with Nav2, slam_toolbox **replaces both `nav2_amcl` and `nav2_map_server`** — it publishes `/map` and broadcasts the `map → odom` transform directly.

## How it works

The core loop: incoming `/scan` messages are matched against the current local scan buffer using a correlative scan matcher, then inserted into the pose graph. When loop-closure candidates are found (based on `loop_search_maximum_distance`), Ceres re-optimizes the full graph and the map is updated.

**Install and launch (Jazzy/Humble):**

```bash
sudo apt install ros-$ROS_DISTRO-slam-toolbox

# async mode (recommended for real hardware)
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=./mapper_params_online_async.yaml \
  use_sim_time:=false
```

**Key parameters from the default `mapper_params_online_async.yaml`** (source: [GitHub](https://github.com/SteveMacenski/slam_toolbox/blob/ros2/config/mapper_params_online_async.yaml)):

```yaml
slam_toolbox:
  ros__parameters:
    odom_frame: odom
    map_frame: map
    base_frame: base_footprint
    scan_topic: /scan
    mode: mapping

    minimum_travel_distance: 0.5   # metres before a new scan is accepted
    minimum_travel_heading: 0.5    # radians before a new scan is accepted
    scan_buffer_size: 10
    max_laser_range: 20.0
    resolution: 0.05               # map cell size in metres
    do_loop_closing: true
    loop_match_minimum_chain_size: 10
```

**Saving and reloading a map** (pose-graph format, not PGM):

```bash
# serialize the current pose-graph
ros2 service call /slam_toolbox/serialize_map \
  slam_toolbox/srv/SerializePoseGraph "{filename: '/tmp/my_map'}"

# deserialize and continue mapping from it
ros2 service call /slam_toolbox/deserialize_map \
  slam_toolbox/srv/DeserializePoseGraph \
  "{filename: '/tmp/my_map', match_type: 2, initial_pose: {x: 0.0, y: 0.0, theta: 0.0}}"
```

`match_type: 2` = `PROCESS_NEAR_REGION` — place the robot near its last known pose. Use `match_type: 1` (`PROCESS_FIRST_NODE`) when starting at the origin.

## Common pitfalls

**1. Async mode + scan queue size mismatch.** In async mode, set `scan_queue_size: 1` in your YAML. Queuing stale scans causes the mapper to process outdated laser data after the robot has already moved, corrupting the local scan buffer.

**2. Odometry drift before loop closure.** slam_toolbox's scan matcher corrects accumulated error only when a loop is detected. If your wheel odometry is noisy and the environment is feature-poor (long corridors, open fields), you may never get a loop closure — and the map will visibly shear. Use an IMU-fused odometry source (`robot_localization` with EKF) rather than raw wheel encoders.

**3. `use_sim_time` mismatch.** If slam_toolbox is launched with `use_sim_time: false` while Nav2 uses `use_sim_time: true` (or vice versa), TF lookups silently fail and the robot's pose disappears from the map. Set both to the same value and confirm with `ros2 param get /slam_toolbox use_sim_time`.

## Further reading

- [slam_toolbox GitHub README](https://github.com/SteveMacenski/slam_toolbox/blob/ros2/README.md) — authoritative source for all modes, services, and parameters
- [Nav2 — Navigating while Mapping (Jazzy)](https://docs.nav2.org/jazzy/tutorials/general_tutorials/navigation2_with_slam/navigation2_with_slam/) — official step-by-step integration guide
- [slam_toolbox API docs (Jazzy)](https://docs.ros.org/en/ros2_packages/jazzy/api/slam_toolbox/) — full parameter reference

---
*2026-12-01 | ROS 2: Jazzy / Humble*
