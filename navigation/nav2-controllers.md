# Nav2 Controllers — Following a Path

The controller server is where a planned path becomes actual wheel commands. It runs at high frequency, ingests the global path from the planner server, and outputs `geometry_msgs/TwistStamped` on `cmd_vel`. Choosing and tuning the right controller plugin is one of the highest-leverage decisions in a Nav2 deployment — the wrong choice leads to oscillation, corner-cutting, obstacle violations, or plain path abandonment.

---

## What it is

The `controller_server` node hosts one or more **controller plugins** — each implementing `nav2_core::Controller`. When the BT navigator calls `FollowPath`, the server selects the right plugin by name, feeds it the current path, and calls `computeVelocityCommands()` at `controller_frequency` Hz until the goal checker signals success or a progress checker fires a failure.

Nav2 ships three production-grade controllers:

| Plugin class | Algorithm | Best for |
|---|---|---|
| `nav2_mppi_controller::MPPIController` | Stochastic MPC (MPPI) | **Default** — dynamic obstacles, complex cost landscapes, all robot types |
| `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController` | Geometric pure pursuit + speed regulation | Exact path following, diff/ackermann/legged, >1 kHz capable |
| `nav2_dwb_controller::DWBLocalPlanner` | Critic-based sampling (DWA variant) | Omni-directional; legacy; highly customisable via plugins |

You can load multiple plugins by name and select between them from the BT — useful when different task phases need different tracking behaviour (e.g. `FastPath` → RPP at speed, `DockingApproach` → MPPI for precise obstacle avoidance).

*(Source: [nav2_bringup/params/nav2_params.yaml — GitHub](https://github.com/ros-navigation/navigation2/blob/main/nav2_bringup/params/nav2_params.yaml))*

---

## Controller server parameters

The server-level parameters control the scheduling and health-check framework around all plugins.

```yaml
# Source: nav2_bringup/params/nav2_params.yaml (Apache 2.0)
controller_server:
  ros__parameters:
    controller_frequency: 20.0        # Hz — how often computeVelocityCommands() is called
    costmap_update_timeout: 0.30      # s — abort if costmap hasn't updated within this window
    transform_staleness_threshold: 0.0 # s — 0 = use latest TF transform regardless of age
    min_x_velocity_threshold: 0.001   # m/s — velocities below this are treated as stopped
    min_y_velocity_threshold: 0.5     # m/s — lateral (omni) threshold
    min_theta_velocity_threshold: 0.001 # rad/s
    failure_tolerance: 0.3            # s — tolerate controller failure for this long before propagating
    progress_checker_plugins: ["progress_checker"]
    goal_checker_plugins: ["general_goal_checker"]
    controller_plugins: ["FollowPath"]
    path_handler_plugins: ["PathHandler"]
    speed_limit_topic: "speed_limit"  # optional — subscribe to SpeedLimit msgs to cap velocity
```

### Progress checker

The progress checker fires a failure if the robot is not making forward progress. It prevents the robot from sitting stuck indefinitely without escalating to recovery.

```yaml
progress_checker:
  plugin: "nav2_controller::SimpleProgressChecker"
  required_movement_radius: 0.5   # m — robot must move at least this far...
  movement_time_allowance: 10.0   # s — ...within this many seconds
```

### Goal checker

The goal checker defines what counts as "close enough to the goal."

```yaml
general_goal_checker:
  plugin: "nav2_controller::SimpleGoalChecker"
  stateful: true             # remember reaching xy before checking yaw — prevents oscillation
  xy_goal_tolerance: 0.25   # m — Euclidean distance tolerance
  yaw_goal_tolerance: 0.25  # rad — heading tolerance (~14°)
  path_length_tolerance: 1.0 # m — stop checking yaw if remaining path length drops below this
```

`stateful: true` is the correct production setting. Without it, the robot can exit the goal bubble and re-enter — causing it to spin in place as yaw is rechecked mid-oscillation.

### FeasiblePathHandler

New in Jazzy, `FeasiblePathHandler` preprocesses the global path before it reaches the controller to handle path inversion and rotation enforcement:

```yaml
PathHandler:
  plugin: "nav2_controller::FeasiblePathHandler"
  prune_distance: 2.0              # m — how far ahead to prune the path to the robot
  enforce_path_inversion: false    # prevent reversing along a forward-only path
  enforce_path_rotation: false
  inversion_xy_tolerance: 0.2
  inversion_yaw_tolerance: 0.4
  minimum_rotation_angle: 0.785   # rad (~45°)
  reject_unit_path: false
```

---

## MPPI controller (default in Jazzy)

MPPI (Model Predictive Path Integral) generates `batch_size` randomly noised control trajectories forward in time, scores each through a stack of **critic plugins**, then blends the best trajectories into a single control command using a soft-max weighting. It is the most capable built-in controller and handles dynamic obstacles naturally.

**Performance:** 50+ Hz on a modest Intel i5. `visualize: true` can halve this — disable in production.

```yaml
# Source: nav2_bringup/params/nav2_params.yaml (Apache 2.0)
FollowPath:
  plugin: "nav2_mppi_controller::MPPIController"
  time_steps: 56          # trajectory horizon = time_steps × model_dt (here: 2.8 s)
  model_dt: 0.05          # s — time between trajectory points
  batch_size: 2000        # number of candidate trajectories per iteration
  iteration_count: 1      # MPPI refinement passes; prefer more batch_size over more iterations
  temperature: 0.3        # 0 = use only best trajectory; large = average all equally
  gamma: 0.015            # smoothness vs low-energy trade-off
  vx_std: 0.2             # Gaussian sampling std for linear velocity
  wz_std: 0.4             # Gaussian sampling std for angular velocity
  vx_max: 0.5             # m/s — max forward speed
  vx_min: -0.35           # m/s — max reverse speed (set to 0.0 to disable reversing)
  wz_max: 1.9             # rad/s
  visualize: false        # set true only for tuning — publishes /trajectories topic
  publish_optimal_trajectory: true  # publishes the winning trajectory on /optimal_trajectory
  regenerate_noises: true
  open_loop: false        # true = ignore odometry feedback; useful when odometry latency is high
  motion_model: "diff_drive"
  diff_drive:
    plugin: "mppi::DiffDriveMotionModel"
  TrajectoryVisualizer:
    trajectory_step: 5    # down-sample candidate trajectories for Rviz2
    time_step: 3
  critics:
    - plugin: "mppi::ConstraintCritic"
      enabled: true
      cost_weight: 4.0
    - plugin: "mppi::GoalCritic"
      enabled: true
      cost_weight: 5.0
      threshold_to_consider: 1.4  # m — only score goal cost when this close
    - plugin: "mppi::GoalAngleCritic"
      enabled: true
      cost_weight: 3.0
      threshold_to_consider: 0.5
    - plugin: "mppi::PathAlignCritic"
      enabled: true
      cost_weight: 10.0
      max_path_occupancy_ratio: 0.07  # ignore path alignment when >7% of path is blocked
      trajectory_point_step: 4
      threshold_to_consider: 0.5
      offset_from_furthest: 20
    - plugin: "mppi::PathFollowCritic"
      enabled: true
      cost_weight: 5.0
      offset_from_furthest: 5
      threshold_to_consider: 1.4
    - plugin: "mppi::PathAngleCritic"
      enabled: true
      cost_weight: 2.0
      offset_from_furthest: 4
      threshold_to_consider: 0.5
      max_angle_to_furthest: 1.0
      forward_preference: true
    - plugin: "mppi::ObstaclesCritic"
      enabled: true
      cost_weight: 1.5
      critical_weight: 20.0
      consider_footprint: false   # set true for non-circular robots
      collision_cost: 100000.0
      collision_margin_distance: 0.10
      near_goal_distance: 0.5
    - plugin: "mppi::TwirlingCritic"
      enabled: true
      twirling_cost_weight: 10.0
```

**Motion model plugins** — set `motion_model` to match your platform and declare its type:

| `motion_model` value | Plugin type | Use for |
|---|---|---|
| `diff_drive` | `mppi::DiffDriveMotionModel` | Differential drive (default) |
| `omni` | `mppi::OmniMotionModel` | Omnidirectional (holonomic) |
| `ackermann` | `mppi::AckermannMotionModel` | Ackermann / car-like; add `min_turning_r` |

*(Source: [nav2_mppi_controller README — navigation2 GitHub](https://github.com/ros-navigation/navigation2/blob/main/nav2_mppi_controller/README.md))*

---

## Regulated Pure Pursuit controller

RPP is the right choice when you need deterministic, geometry-driven path tracking with minimal compute — especially on resource-constrained hardware, or when you need >500 Hz control rates. It runs at over **1 kHz** on modern hardware.

The algorithm finds a **lookahead point** on the path at distance `lookahead_dist` ahead of the robot, computes the arc curvature to reach it, and derives angular velocity. The "regulated" additions layer two speed-reduction terms:

- **Curvature regulation** — scales linear velocity down on sharp path segments, proportional to signed curvature of the arc to the lookahead point.
- **Cost regulation** — reduces speed as the robot enters the inflation gradient around obstacles (requires `use_cost_regulated_linear_velocity_scaling: true`).

```yaml
# Source: nav2_regulated_pure_pursuit_controller README (Apache 2.0)
# https://github.com/ros-navigation/navigation2/blob/main/nav2_regulated_pure_pursuit_controller/README.md
FollowPath:
  plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
  max_linear_vel: 0.5                      # m/s — was `desired_linear_vel` in older versions
  min_linear_vel: -0.5                     # m/s — set 0.0 to prevent reversing
  max_angular_vel: 2.5
  min_angular_vel: -2.5
  max_linear_accel: 2.5
  max_linear_decel: -2.5
  max_angular_accel: 3.2
  max_angular_decel: -3.2
  lookahead_dist: 0.6                      # m — fixed lookahead (unless velocity-scaled)
  min_lookahead_dist: 0.3                  # m — lower bound when velocity-scaled
  max_lookahead_dist: 0.9                  # m — upper bound when velocity-scaled
  lookahead_time: 1.5                      # s — gain for velocity-scaled lookahead
  use_velocity_scaled_lookahead_dist: false # set true for Adaptive Pure Pursuit behaviour
  min_approach_linear_velocity: 0.05       # m/s — minimum speed near goal
  use_collision_detection: true
  max_allowed_time_to_collision_up_to_carrot: 1.0  # s — forward-sim collision check horizon
  use_regulated_linear_velocity_scaling: true      # curvature-based speed reduction
  use_cost_regulated_linear_velocity_scaling: false # obstacle proximity scaling (enable in production)
  regulated_linear_scaling_min_radius: 0.9 # m — tighter turns than this trigger scaling
  regulated_linear_scaling_min_speed: 0.25 # m/s — floor speed even in high-cost space
  use_rotate_to_heading: true              # rotate in place if initial heading misaligned
  rotate_to_heading_angular_vel: 1.8       # rad/s
  rotate_to_heading_min_angle: 0.785       # rad (~45°) — trigger threshold
  inflation_cost_scaling_factor: 3.0       # must match your inflation_layer cost_scaling_factor
```

> **`desired_linear_vel` → `max_linear_vel`:** this parameter was renamed in a recent upstream commit. If you are on an older Humble installation, check your installed package version — the old name still works but generates a deprecation warning.

**Debug topics published by RPP:**

| Topic | Type | What it shows |
|---|---|---|
| `lookahead_point` | `geometry_msgs/PointStamped` | Current target carrot on the path |
| `lookahead_arc` | `nav_msgs/Path` | Forward-simulated arc to the carrot; doubles as a speed indicator — a full arc means full speed |

*(Source: [nav2_regulated_pure_pursuit_controller README — navigation2](https://github.com/ros-navigation/navigation2/blob/main/nav2_regulated_pure_pursuit_controller/README.md))*

---

## DWB controller

DWB is the Nav2 port of DWA from ROS 1, restructured around **plugin-based critics**. It samples `(v, ω)` pairs within the robot's dynamic window, rolls out short arcs, and scores them using a weighted sum of critic scores to select the command.

DWB is still production-viable, especially for omni-directional robots where MPPI's real-time advantage is most useful, or when you need a custom scoring function through the critic plugin interface.

Key critic plugins:

| Plugin | Purpose |
|---|---|
| `PathAlign` | Stay aligned to the global path |
| `PathDist` | Stay close to the global path |
| `GoalAlign` / `GoalDist` | Drive toward goal pose |
| `ObstacleFootprint` | Reject trajectories intersecting the robot footprint |
| `RotateToGoal` | Spin in place near goal to achieve target heading |
| `Oscillation` | Prevent back-and-forth oscillation |

```yaml
FollowPath:
  plugin: "nav2_dwb_controller::DWBLocalPlanner"
  debug_trajectory_details: true
  min_vel_x: 0.0
  max_vel_x: 0.26
  max_vel_y: 0.0          # set for omni-directional robots
  max_vel_theta: 1.0
  min_speed_xy: 0.0
  max_speed_xy: 0.26
  min_speed_theta: 0.0
  acc_lim_x: 2.5
  acc_lim_y: 0.0
  acc_lim_theta: 3.2
  decel_lim_x: -2.5
  decel_lim_theta: -3.2
  vx_samples: 20
  vy_samples: 5
  vtheta_samples: 20
  sim_time: 1.7
  linear_granularity: 0.05
  angular_granularity: 0.025
  transform_tolerance: 0.2
  xy_goal_tolerance: 0.25
  trans_stopped_velocity: 0.25
  short_circuit_trajectory_evaluation: true
  critics: ["RotateToGoal", "Oscillation", "BaseObstacle", "GoalAlign", "PathAlign", "PathDist", "GoalDist"]
  BaseObstacle.scale: 0.02
  PathAlign.scale: 32.0
  GoalAlign.scale: 24.0
  PathDist.scale: 32.0
  GoalDist.scale: 24.0
  RotateToGoal.scale: 32.0
  RotateToGoal.slowing_factor: 5.0
  RotateToGoal.lookahead_time: -1.0
```

---

## Selecting a controller at runtime

Load multiple plugins in `controller_plugins` and address them by name in your Behavior Tree's `FollowPath` node:

```yaml
controller_plugins: ["FastPath", "PreciseDock"]

FastPath:
  plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
  max_linear_vel: 1.0
  ...

PreciseDock:
  plugin: "nav2_mppi_controller::MPPIController"
  vx_max: 0.15
  ...
```

In the BT XML, set `controller_id` on the `FollowPath` node:

```xml
<FollowPath path="{path}" controller_id="PreciseDock"
            error_code_id="{follow_path_error_code}"
            error_msg="{follow_path_error_msg}"/>
```

This is how production systems separate high-speed corridor navigation from precise final approach and docking sequences, without needing a separate controller server instance.

*(Source: [nav2_bt_navigator/behavior_trees — navigation2 GitHub](https://github.com/ros-navigation/navigation2/tree/main/nav2_bt_navigator/behavior_trees))*

---

## Common pitfalls

**1. RPP does not avoid dynamic obstacles.**
RPP is a purely geometric controller — it tracks the arc to the lookahead point without regard for what appears between the robot and the carrot. If a dynamic obstacle blocks the path, RPP returns failure, triggering a replan. For dynamic obstacle avoidance embedded in the controller (not via replan), use MPPI with `ObstaclesCritic`.

**2. `lookahead_dist` is a stability dial, not just a speed knob (RPP).**
Too small → oscillation and aggressive heading corrections. Too large → the robot cuts corners and drifts wide of the path in tight corridors. Starting heuristic: set it to roughly 2× your robot's wheelbase for diff drives, then tune using the `/lookahead_arc` topic in RViz2.

**3. `transform_tolerance` must exceed your worst-case TF latency.**
Both RPP and DWB look up the robot's pose in the costmap frame at the current timestamp. If your TF pipeline has latency spikes above `transform_tolerance`, the controller throws `"Could not get robot pose"` and aborts. Set 0.2–0.3 s in simulation or when TF crosses a network boundary; the default 0.1 s is too tight for many hardware setups.

**4. MPPI `visualize: true` in production halves throughput.**
The visualization topic publishes all `batch_size` trajectories every iteration. At 2000 trajectories × 56 time steps, the data volume is significant. Set `visualize: false` for deployment; use `critic_index_to_visualize` during tuning to inspect individual critics.

**5. `desired_linear_vel` is the old RPP parameter name.**
In recent upstream commits, `desired_linear_vel` was renamed `max_linear_vel`. If you have old nav2_params.yaml from a Humble tutorial, the old name still loads (with a deprecation warning) but `max_linear_vel` is the canonical parameter. Audit your config when upgrading.

**6. MPPI critic weights require holistic tuning — not per-critic isolation.**
Raising `PathAlignCritic.cost_weight` without reducing `ObstaclesCritic.repulsion_weight` causes the robot to track the path so aggressively it drives too close to obstacles. Tune as a system: start from the default weights, then increase `PathAlignCritic` and decrease `ObstaclesCritic.repulsion_weight` proportionally.

**7. `progress_checker` fires too early during narrow passages.**
In tight corridors, the robot may legitimately stall for 2–3 s while the planner replans around a momentary obstacle. The default `movement_time_allowance: 10.0` s is usually sufficient, but on slow hardware or in highly cluttered environments consider raising it to 15–20 s, or the navigation will abort valid traversals.

**8. `stateful: false` on the goal checker causes yaw oscillation.**
With `stateful: false`, the goal checker re-evaluates the full XY + yaw condition on every tick. If the robot overshoots the XY bubble by even 1 mm and re-enters, the yaw check resets — causing the robot to spin indefinitely. Always use `stateful: true` in production.

---

## Further reading

- [Controller Server configuration reference — docs.nav2.org](https://navigation.ros.org/configuration/packages/configuring-controller-server.html) — all `controller_server` parameters: frequency, failure_tolerance, speed_limit_topic, path_handler_plugins
- [Regulated Pure Pursuit configuration guide — docs.nav2.org](https://navigation.ros.org/configuration/packages/configuring-regulated-pp.html) — full parameter table with types, defaults, and tuning notes
- [MPPI Controller configuration guide — docs.nav2.org](https://navigation.ros.org/configuration/packages/configuring-mppi-controller.html) — critic plugin reference, motion model plugins, all parameters
- [DWB Controller configuration guide — docs.nav2.org](https://navigation.ros.org/configuration/packages/configuring-dwb-controller.html) — critic plugins, trajectory generator plugins, velocity limits
- [nav2_regulated_pure_pursuit_controller README — navigation2 GitHub](https://github.com/ros-navigation/navigation2/blob/main/nav2_regulated_pure_pursuit_controller/README.md) — algorithm description, `lookahead_arc` topic semantics, paper citation
- [nav2_mppi_controller README — navigation2 GitHub](https://github.com/ros-navigation/navigation2/blob/main/nav2_mppi_controller/README.md) — MPPI algorithm overview, ROSCon 2023 talk, all critic plugin parameter tables
- [nav2_bringup/params/nav2_params.yaml — navigation2 GitHub](https://github.com/ros-navigation/navigation2/blob/main/nav2_bringup/params/nav2_params.yaml) — the official reference configuration for all Nav2 servers including the full MPPI critic stack
- [Writing a custom Nav2 Controller plugin — docs.nav2.org](https://navigation.ros.org/plugin_tutorials/docs/writing_new_nav2controller_plugin.html) — step-by-step guide to implementing `nav2_core::Controller`

---

*2026-12-05 | ROS2 version: Jazzy / Humble*
