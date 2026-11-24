# Nav2 Behaviors — Recovery Actions

Nav2's behavior server provides a set of pluginlib-based recovery primitives — Spin, BackUp, Wait, and DriveOnHeading — that the behavior tree invokes when navigation fails. Getting these right is what separates robots that gracefully recover from stuck states versus ones that just abort and wait for a human.

*2026-11-24 | ROS2 version: Jazzy/Humble*

---

## What it is

The `nav2_behaviors` package implements the **Behavior Server**: a lifecycle node that hosts one ROS 2 action server per recovery plugin. Each plugin is independently addressable, so the behavior tree can call `spin`, `backup`, or `wait` as discrete action goals — not a monolithic "recover" call.

This is distinct from the **BT recovery nodes** (`RecoveryNode`, `RoundRobin`) which live in `nav2_behavior_tree` and control *when* recoveries are triggered. The behavior server is *what actually moves the robot*.

Plugins ship with Nav2:

| Plugin class | Action server | Default action |
|---|---|---|
| `nav2_behaviors::Spin` | `spin` | Rotate in place |
| `nav2_behaviors::BackUp` | `backup` | Reverse N metres |
| `nav2_behaviors::DriveOnHeading` | `drive_on_heading` | Drive forward N metres |
| `nav2_behaviors::Wait` | `wait` | Hold position for N seconds |

---

## How it works

### RecoveryNode — the BT gate

The recovery logic is controlled in the behavior tree by `RecoveryNode`, a control node with exactly two children:

1. **Primary subtree** — normal navigation (plan + follow)  
2. **Recovery subtree** — what to do on failure

`RecoveryNode` runs the primary subtree. On `FAILURE`, it runs the recovery subtree, then re-attempts the primary. The `number_of_retries` port caps total attempts; once exhausted, `RecoveryNode` returns `FAILURE` to its parent.

### Default BT recovery sequence

The shipped XML at `nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml` shows the full pattern. The system-level recovery subtree uses `RoundRobin` to cycle through escalating actions on each retry:

```xml
<!--
  Source: ros-navigation/navigation2 (main branch)
  File: nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml
-->
<RecoveryNode number_of_retries="6" reset_distance="3.0"
              global_frame="odom" name="NavigateRecovery">
  <PipelineSequence name="NavigateWithReplanning">
    <!-- ... planner + controller nodes ... -->
  </PipelineSequence>
  <Sequence>
    <Fallback>
      <WouldAControllerRecoveryHelp error_code="{follow_path_error_code}"/>
      <WouldAPlannerRecoveryHelp error_code="{compute_path_error_code}"/>
    </Fallback>
    <ReactiveFallback name="RecoveryFallback">
      <GoalUpdated/>
      <RoundRobin name="RecoveryActions" wrap_around="true">
        <Sequence name="ClearingActions">
          <ClearEntireCostmap name="ClearLocalCostmap-Subtree"
            service_name="local_costmap/clear_entirely_local_costmap"/>
          <ClearEntireCostmap name="ClearGlobalCostmap-Subtree"
            service_name="global_costmap/clear_entirely_global_costmap"/>
        </Sequence>
        <Spin spin_dist="1.57" error_code_id="{spin_error_code}"
              error_msg="{spin_error_msg}"/>
        <Wait wait_duration="5.0" error_code_id="{wait_error_code}"
              error_msg="{wait_error_msg}"/>
        <SubTree ID="BackupWithReset" _autoremap="true"
                  backup_dist="0.30" backup_speed="0.15"
                  reset_distance="1.0" global_frame="odom"
                  robot_base_frame="base_link"
                  error_code_id="{backup_error_code}"
                  error_msg="{backup_error_msg}"/>
      </RoundRobin>
    </ReactiveFallback>
  </Sequence>
</RecoveryNode>
```

Each `RoundRobin` tick advances to the next action; `wrap_around="true"` means the sequence cycles rather than saturating. The outer `Fallback` checks whether the error code is one a recovery can help with before wasting time on irrelevant actions.

### Contextual vs. system-level recovery

Nav2 uses two recovery tiers:

- **Contextual** (inside `ComputePathToPose` / `FollowPath` nodes): clears only the relevant costmap (global for planner, local for controller) if the error code indicates a costmap issue. Fast, targeted.
- **System-level** (the outer `RecoveryNode`): full costmap clear → Spin → Wait → BackUp. Triggered only after contextual recovery fails.

### Plugin base class

All behavior plugins inherit from `nav2_behaviors::TimedBehavior<ActionT>`, which wraps a `SimpleActionServer` and calls `onRun()` on a fixed frequency until the behavior returns `SUCCEEDED`, `FAILED`, or is preempted. From the actual `spin.cpp`:

```cpp
// Source: ros-navigation/navigation2 — nav2_behaviors/plugins/spin.cpp
Spin::Spin()
: TimedBehavior<SpinAction>(),
  feedback_(std::make_shared<SpinAction::Feedback>()),
  min_rotational_vel_(0.0), max_rotational_vel_(0.0),
  rotational_acc_lim_(0.0), cmd_yaw_(0.0),
  prev_yaw_(0.0), relative_yaw_(0.0),
  simulate_ahead_time_(0.0)
{}
```

The `TimedBehavior` base provides: TF listener, costmap collision checker, velocity publisher, and action server lifecycle — your plugin only needs to implement `onRun()` and `onConfigure()`.

---

## Common pitfalls

**1. `number_of_retries` exhausted silently**  
The default is `6`. With `RoundRobin` cycling through 4 actions, the robot gets roughly 1.5 passes through the full recovery sequence before the navigator returns `FAILED`. In tight corridors this is often too few. Raise it, or add logic to report navigation aborted cleanly to your fleet manager so it can requeue the task.

**2. Spin collides because footprint isn't set correctly**  
`Spin` uses a forward-simulation collision check (`simulate_ahead_time`, default 2.0 s). If your robot's footprint in the costmap is underspecified (e.g., circular approximation on a rectangular robot), it will attempt a spin that clips obstacles. Always verify the `robot_radius` or `footprint` parameter in the costmap matches actual geometry. You can also set `disable_collision_checks: true` on the `Spin` action node as a last resort, but that accepts genuine collision risk.

**3. Costmap clears without sensor data recovery**  
`ClearEntireCostmap` wipes the occupancy grid. If the perception pipeline is saturating or lagging (e.g., a lidar dropout), the costmap refills with the same bad data immediately after clearing. The recovery does nothing. Precede the clearing action with a `Wait` to give the sensor stack time to recover, or pair it with a diagnostic check on sensor health before triggering navigation again.

---

## Further reading

- [Nav2 Behavior Server configuration reference](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/configuring_behavior_server/) — all parameters for Spin, BackUp, DriveOnHeading, Wait  
- [Detailed Behavior Tree Walkthrough — Nav2 docs](https://docs.nav2.org/behavior_trees/overview/detailed_behavior_tree_walkthrough.html) — annotated walkthrough of the full default BT including recovery tiers  
- [Writing a New Behavior Plugin — Nav2 docs](https://navigation.ros.org/plugin_tutorials/docs/writing_new_behavior_plugin.html) — step-by-step guide to implementing a custom `TimedBehavior` plugin  
