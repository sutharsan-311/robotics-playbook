# Nav2 Planners — Global Path Planning

The Planner Server computes a collision-free global path from the robot's current pose to the goal. Picking the wrong algorithm for your robot's kinematics produces physically infeasible paths the controller will immediately reject; tuning the right one poorly causes planning timeouts or paths that drive through obstacle inflation gradients. This article covers every first-party Nav2 planner, when to reach for each one, their full configuration, and the pitfalls that waste the most debug time.

*2026-12-12 | ROS2 version: Jazzy / Humble*

---

## What it is

The `nav2_planner` package hosts the **Planner Server**: a lifecycle node that accepts `ComputePathToPose` and `ComputePathThroughPoses` action requests from the BT navigator. It owns the **global costmap** and routes each action request to a named planner plugin implementing `nav2_core::GlobalPlanner`.

Nav2 ships five first-party planners. Choose based on the robot's kinematic constraints:

| Plugin class | Algorithm | Robot type | Turning radius aware? |
|---|---|---|---|
| `nav2_navfn_planner::NavfnPlanner` | Dijkstra / A* on 2D grid | Differential / circular | ❌ |
| `nav2_smac_planner::SmacPlanner2D` | Cost-aware 2D A* (8-connected) | Differential / omni / circular | ❌ |
| `nav2_smac_planner::SmacPlannerHybrid` | Hybrid-A* with Dubin / Reeds-Shepp | Ackermann / car-like / legged / diff | ✅ |
| `nav2_smac_planner::SmacPlannerLattice` | State Lattice with motion primitives | Any — requires primitive files | ✅ |
| `nav2_theta_star_planner::ThetaStarPlanner` | Any-angle Theta* | Holonomic / circular | ❌ |

**Quick selection guide:**
- Differential drive AMR in a known indoor map: **SmacPlanner2D** or **NavFn**
- Ackermann platform (delivery robot, forklift): **SmacPlannerHybrid** with `DUBIN` — mandatory
- Robot that can reverse (hospital AGV with Reeds-Shepp): **SmacPlannerHybrid** with `REEDS_SHEPP`
- Holonomic robot that benefits from diagonal cuts: **ThetaStar**
- Need a custom motion primitive library: **SmacPlannerLattice**

---

## Planner Server parameters

These parameters live at the server level and apply regardless of which plugin is loaded:

```yaml
# Source: nav2_bringup/params/nav2_params.yaml (Apache 2.0)
# https://github.com/ros-navigation/navigation2/blob/main/nav2_bringup/params/nav2_params.yaml
planner_server:
  ros__parameters:
    expected_planner_frequency: 1.0   # Hz — warning printed if actual frequency drops below this
    action_server_result_timeout: 10.0 # s — how long the server keeps the last result for a client to query
    planner_plugins: ["GridBased"]    # list of named plugin instances; each gets its own config block
```

`expected_planner_frequency` does not enforce any rate limit — it only logs a warning. If your planner takes 5 s per request but your BT replans at 1 Hz, you'll see repeated warnings before the BT navigator declares a planning failure. Either raise this value or investigate the planner timeout.

---

## NavFn Planner

NavFn is the simplest and fastest planner. It runs Dijkstra (default) or A* across the full inflated global costmap, treating the robot as a uniform circle. It has no concept of heading continuity or turning radius.

**When to use:** prototype bringup, any circular diff-drive robot in a simple map, or when planning latency must be minimal (<100 ms).

**When to avoid:** non-circular robots where the inflation geometry is not an accurate proxy for the real footprint.

```yaml
# Source: nav2_bringup/params/nav2_params.yaml (Apache 2.0)
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_navfn_planner::NavfnPlanner"
      tolerance: 0.5        # m — goal tolerance; allows the planner to end the path
                            # near the goal if the exact cell is in an obstacle
      use_astar: false      # false = Dijkstra (guaranteed shortest path),
                            # true = A* (faster on large maps, slightly suboptimal)
      allow_unknown: true   # plan through unknown cells; set false in known indoor maps
```

`tolerance` is the distance within which the planner is allowed to terminate the path. In obstacle-rich environments, raise this if the planner consistently returns `NO_VALID_PATH` when goals are near walls.

---

## SmacPlanner2D

SmacPlanner2D replaces NavFn's sweep with a cost-aware 8-connected A* that explicitly penalises traversal through high-cost (inflated) cells. Paths hug walls less aggressively than NavFn and produce a smoother cost profile that MPPI and RPP controllers can follow more cleanly.

**When to use:** any situation where NavFn is correct but you want paths that naturally orbit obstacles rather than skirting their inflation boundary.

```yaml
# Source: nav2_bringup/params/nav2_params.yaml (Apache 2.0)
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_smac_planner::SmacPlanner2D"
      tolerance: 0.125              # m — goal position tolerance
      downsample_costmap: false     # downsample global costmap before planning
      downsampling_factor: 1        # factor if downsample_costmap is true
      allow_unknown: true
      max_iterations: 1000000       # search budget; reduce to 500000 to bound planning time
      max_on_approach_iterations: 1000  # extra iterations after entering tolerance bubble
      max_planning_time: 2.0        # s — hard timeout; partial path returned if allow_partial_planning is true
      cost_travel_multiplier: 2.0   # weight on costmap cost for path traversal.
                                    # 1.0 = fastest paths; 2.0–3.0 = paths naturally
                                    # bisect free space (useful for aisle-following AMRs)
      use_final_approach_orientation: false  # rotate end of path to face goal yaw
      smoother:
        max_iterations: 1000
        w_smooth: 0.3               # smoothness weight
        w_data: 0.2                 # data fidelity weight
        tolerance: 1e-10
        do_refinement: true
```

**`cost_travel_multiplier` tuning:** value of `1.0` produces the geometrically shortest path; value of `3.0+` produces paths that run down the centre of aisles but can add 10–20% path length. Use `2.0` for most indoor AMRs; raise only if the robot is clipping corners and triggering inflation-layer stop reactions.

---

## SmacPlannerHybrid

Hybrid-A* adds SE(2) state space — position *and* heading — to the grid search, constrained by a kinematic motion model. The result is a path that is geometrically feasible for the actual chassis: every arc segment respects `minimum_turning_radius`, and no arc requires the robot to turn tighter than its mechanical limit.

**This is the correct planner for any non-holonomic robot where path kinematics matter.** NavFn and SmacPlanner2D can produce plans that require zero-radius turns; a controller like RPP will silently short-circuit the path and may hit obstacles.

**Motion models:**

| `motion_model_for_search` | Reversing? | Use for |
|---|---|---|
| `DUBIN` | ❌ | Forward-only vehicles: forklifts, delivery robots, most AMRs |
| `REEDS_SHEPP` | ✅ | Robots that can reverse: parking, docking, hospital AGVs |

```yaml
# Source: nav2_bringup/params/nav2_params.yaml (Apache 2.0)
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_smac_planner::SmacPlannerHybrid"
      downsample_costmap: false
      downsampling_factor: 1
      tolerance: 0.25               # m — heuristic cost-to-goal tolerance
      allow_unknown: true
      max_iterations: 1000000
      max_on_approach_iterations: 1000
      max_planning_time: 3.5        # s — Hybrid-A* is slower than 2D; 3.5 s is typical
      motion_model_for_search: "DUBIN"       # or "REEDS_SHEPP"
      angle_quantization_bins: 72            # heading resolution; 72 = 5° bins.
                                             # More bins = smoother heading transitions;
                                             # fewer = faster search
      analytic_expansion_ratio: 3.5          # frequency of analytic (closed-form) goal connection
                                             # attempts; higher = more attempts, smoother
                                             # final approach but slower overall
      analytic_expansion_max_length: 3.0     # m — cap on analytic expansion arc length
      minimum_turning_radius: 0.40           # m — MUST match your physical chassis spec.
                                             # Incorrect value = kinematically infeasible paths
      reverse_penalty: 2.1                   # cost penalty for reversing (REEDS_SHEPP only)
      change_penalty: 0.0                    # penalty for direction changes
      non_straight_penalty: 1.20             # penalty for arcs vs straight segments
      cost_penalty: 2.0                      # multiplier on costmap traversal cost
      retrospective_penalty: 0.025
      lookup_table_size: 20.0                # m — radius of precomputed Dubin/RS lookup table
      cache_obstacle_heuristic: false        # cache obstacle heuristic across replans;
                                             # only safe when the global costmap is static
      debug_visualizations: false            # publishes /plan_smoothed and expansion markers
      smoother:
        max_iterations: 1000
        w_smooth: 0.3
        w_data: 0.2
        tolerance: 1e-10
        do_refinement: true
        refinement_num: 2
```

*(Source: [nav2_bringup/params/nav2_params.yaml — navigation2 GitHub](https://github.com/ros-navigation/navigation2/blob/main/nav2_bringup/params/nav2_params.yaml))*

**`minimum_turning_radius` is the single most important parameter.** Measure the robot's minimum turning radius physically (or calculate from the wheelbase and max steering angle). A value that is too small allows the planner to generate arcs the controller rejects, triggering a replan loop. A value that is too large causes the planner to fail in tight spaces where the robot could actually turn. If in doubt, start 10% larger than the physical minimum and reduce during testing.

---

## SmacPlannerLattice

State Lattice planning uses a precomputed set of motion primitives — short feasible kinematic arcs — to build a graph. This allows modelling complex kinematics (omnidirectional, articulated, differential with reverse bias) more accurately than the analytical Dubin/Reeds-Shepp models.

**When to use:** robots with complex kinematics not well modelled by Dubin/Reeds-Shepp, or when you need a customised gait envelope for a legged robot.

**Requirement:** a `.json` motion primitive file generated by the `nav2_smac_planner::lattice_primitives` tooling. Without a valid primitive file, the planner logs an error at startup and falls back to empty.

```yaml
GridBased:
  plugin: "nav2_smac_planner::SmacPlannerLattice"
  allow_unknown: true
  tolerance: 0.25
  max_iterations: 4000000
  max_planning_time: 5.0
  minimum_turning_radius: 0.40
  cache_obstacle_heuristic: true
  reverse_penalty: 2.0
  change_penalty: 0.05
  non_straight_penalty: 1.05
  cost_penalty: 2.0
  lattice_filepath: "$(find-pkg-share my_nav_bringup)/lattice/diff_drive_primitives.json"
```

Primitive files are generated with:
```bash
ros2 run nav2_smac_planner lattice_primitives \
  --config /path/to/primitive_config.yaml \
  --output /path/to/output_primitives.json
```

*(Source: [nav2_smac_planner README — navigation2 GitHub](https://github.com/ros-navigation/navigation2/blob/main/nav2_smac_planner/README.md))*

---

## ThetaStar Planner

Theta* relaxes A*'s constraint that path edges must follow grid lines. It draws straight lines between any two nodes that have line-of-sight through the costmap, producing shorter, more natural-looking paths for holonomic robots without the SE(2) overhead of Hybrid-A*.

**When to use:** omnidirectional (holonomic) robots where diagonal paths are physically achievable and shorter. Not suitable for non-holonomic robots.

```yaml
# Source: docs.nav2.org/jazzy — Theta Star Planner configuration
GridBased:
  plugin: "nav2_theta_star_planner::ThetaStarPlanner"
  how_many_corners: 8     # 4 = cross-pattern expansion (N/S/E/W);
                          # 8 = diagonal expansion (adds NE/NW/SE/SW)
  w_euc_cost: 1.0         # weight on Euclidean path length
  w_traversal_cost: 2.0   # weight on costmap cost during traversal.
                          # Higher values push paths away from obstacles.
                          # Same semantic as SmacPlanner2D's cost_travel_multiplier
  allow_unknown: true
  terminal_checking_interval: 5000  # iterations between checking for cancellation
```

`how_many_corners: 8` is almost always correct. With `4`, Theta* degenerates to basic A* with line-of-sight smoothing — no diagonal moves. `8` enables the full any-angle behaviour.

---

## Selecting a planner at runtime

Load multiple plugins by name and select between them from the BT's `ComputePathToPose` node via the `planner_id` port:

```yaml
# planner_server params — two plugins for different task phases
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased", "Docking"]
    GridBased:
      plugin: "nav2_smac_planner::SmacPlanner2D"
      max_planning_time: 2.0
    Docking:
      plugin: "nav2_smac_planner::SmacPlannerHybrid"
      motion_model_for_search: "REEDS_SHEPP"
      minimum_turning_radius: 0.30
      max_planning_time: 5.0
```

In your Behavior Tree XML, set `planner_id`:

```xml
<!-- Normal navigation — fast 2D A* -->
<ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBased"
                   error_code_id="{compute_path_error_code}"/>

<!-- Docking approach — kinematically correct Reeds-Shepp -->
<ComputePathToPose goal="{dock_pose}" path="{path}" planner_id="Docking"
                   error_code_id="{compute_path_error_code}"/>
```

This is the standard pattern for systems that need a fast corridor planner during traversal and a kinematically correct planner during docking or precision approach.

*(Source: [nav2_bt_navigator behavior_trees — navigation2 GitHub](https://github.com/ros-navigation/navigation2/tree/main/nav2_bt_navigator/behavior_trees))*

---

## Common pitfalls

**1. Using NavFn or SmacPlanner2D on an Ackermann robot.**
Both planners treat the robot as holonomic — they will plan paths requiring zero-radius U-turns. The controller rejects these arcs and triggers a recovery or aborts the navigation. Any robot with a non-trivial `minimum_turning_radius` must use `SmacPlannerHybrid`.

**2. `minimum_turning_radius` smaller than the physical chassis minimum (SmacPlannerHybrid).**
If you set `minimum_turning_radius: 0.20` but your robot physically needs 0.35 m, the planner generates arcs the chassis cannot execute. The RPP or DWB controller will silently cut corners, potentially driving the robot into inflation gradients or obstacles. Measure the actual minimum radius from the steering geometry or by driving the robot at full lock and measuring the arc.

**3. `REEDS_SHEPP` on a robot that cannot reverse.**
Reeds-Shepp paths include reverse arcs. If your robot's controller (RPP with `min_linear_vel ≥ 0`) cannot follow reverse segments, the controller will abort with `INVALID_PATH`. Use `DUBIN` for forward-only robots.

**4. `max_planning_time` too low causing partial paths.**
SmacPlannerHybrid's default is 3.5 s. In a large (>50 m) or heavily cluttered map, Hybrid-A* can take 10–15 s on a first plan from a cold start. If `max_planning_time` is exhausted and `allow_partial_planning: true` (default), the planner returns a partial path that terminates in the middle of the costmap — the robot drives toward a mid-room point and then fails. Raise `max_planning_time` to 10–15 s for large environments, or enable `downsample_costmap: true` with `downsampling_factor: 2` to trade map resolution for speed.

**5. `cache_obstacle_heuristic: true` with a dynamic costmap.**
When `cache_obstacle_heuristic` is enabled, the obstacle distance heuristic is computed once and reused across replans. This is only valid if the global costmap is static (no live sensor updates). In any deployment with a live obstacle layer on the global costmap, enable `cache_obstacle_heuristic: false` or cached heuristics will steer the planner away from cells that are now free.

**6. `angle_quantization_bins` too low causes heading discontinuities (SmacPlannerHybrid).**
The default of `72` gives 5° heading resolution. Reducing to `36` (10° bins) makes search faster but produces visible heading jumps at waypoints — particularly visible on the robot's body rotation in Rviz2. The RPP and MPPI controllers can still follow these paths, but DWB may struggle with sudden heading changes at low speeds.

**7. Missing `planner_id` in a multi-planner BT causes the first loaded plugin to be used.**
If a BT node calls `ComputePathToPose` without an explicit `planner_id`, the server uses the first entry in `planner_plugins`. If you've loaded `Docking` first and `GridBased` second, all navigation goes through the docking planner — which may have conservative `max_linear_vel` or Reeds-Shepp enabled. Always name the `planner_id` explicitly in every `ComputePathToPose` BT node when running multiple plugins.

**8. `downsampling_factor` larger than inflation_radius / resolution produces unnavigable maps.**
Downsampling aggregates adjacent cells. If your `inflation_radius` is 0.3 m and your costmap resolution is 0.05 m, the inflation gradient spans 6 cells. Downsampling by factor 4 merges them into 1–2 cells — the planner sees almost no free space near walls. Keep `downsampling_factor` ≤ `inflation_radius / (resolution × 2)` to retain meaningful free-space gradients.

---

## Further reading

- [Planner Server configuration reference — docs.nav2.org (Jazzy)](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/configuring_planner_server/) — `expected_planner_frequency`, `action_server_result_timeout`, plugin loading
- [Smac Hybrid-A* Planner — navigation.ros.org](https://navigation.ros.org/configuration/packages/smac/configuring-smac-hybrid.html) — full parameter table with types, defaults, and algorithm description
- [Smac 2D Planner — docs.nav2.org (Jazzy)](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/planners_plugins/smac/smac_2d/configuring_smac_2d/) — SmacPlanner2D full parameter reference
- [Theta Star Planner — docs.nav2.org (Jazzy)](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/planners_plugins/thetastar/configuring_thetastar/) — `how_many_corners`, cost weights, algorithm explanation
- [NavFn Planner — docs.nav2.org (rolling)](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/planners_plugins/configuring_navfn/) — Dijkstra vs A*, tolerance, `max_cycles_factor`
- [nav2_smac_planner README — navigation2 GitHub](https://github.com/ros-navigation/navigation2/blob/main/nav2_smac_planner/README.md) — algorithm deep-dive, ROSCon references, motion primitive generation for Lattice
- [nav2_bringup/params/nav2_params.yaml — navigation2 GitHub](https://github.com/ros-navigation/navigation2/blob/main/nav2_bringup/params/nav2_params.yaml) — the official reference configuration for all five planners
- [Writing a New Global Planner Plugin — navigation.ros.org](https://navigation.ros.org/plugin_tutorials/docs/writing_new_nav2planner_plugin.html) — `nav2_core::GlobalPlanner` interface, `createPlan()` signature, plugin registration
