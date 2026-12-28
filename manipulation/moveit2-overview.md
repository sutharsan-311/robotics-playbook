# MoveIt2 — Architecture and Setup

MoveIt2 is the de-facto motion planning framework for ROS 2, providing a plugin-driven pipeline for arm kinematics, collision checking, trajectory generation, and execution — with binary packages that drop straight into a Humble or Jazzy workspace.

---

## What it is

MoveIt2 is a rewrite of MoveIt (ROS 1) targeting the ROS 2 DDS middleware, lifecycle nodes, and `ros2_control`. It ships as a collection of packages under `ros-<distro>-moveit`, centered on the **`move_group`** node — a central hub that aggregates robot state, planning scene, and planner calls under a single ROS 2 action/service interface.

Key packages a practitioner touches daily:

| Package | Role |
|---|---|
| `moveit_ros_planning` | `move_group` node, planning pipeline, scene monitoring |
| `moveit_ros_planning_interface` | `MoveGroupInterface` C++ / Python client |
| `moveit_core` | Robot model, kinematics, collision objects, trajectory |
| `moveit_setup_assistant` | GUI wizard to generate SRDF + config package |
| `moveit_ros_move_group` | Action servers (`MoveGroup`, `ExecuteTrajectory`) |

Supported distributions (binary): **Jazzy** (Ubuntu 24.04), **Humble** (Ubuntu 22.04), Rolling.

---

## How it works

### Architecture in one sentence

Every component is a replaceable ROS 2 node; runtime behavior is wired by plugins loaded at startup via `pluginlib`.

### Core data flow

```
URDF + SRDF
     │
     ▼
 RobotModel  ──►  PlanningScene (collision world)
                        │
   Client               ▼
MoveGroupInterface ──► move_group node
                        │
              ┌─────────┴──────────┐
              ▼                    ▼
    PlanningPipeline          KinematicsPlugin
  (OMPL / Pilz / CHOMP)      (KDL / TRAC-IK / …)
              │
              ▼
    MotionPlanResponse
              │
              ▼
  ros2_control TrajectoryController
```

The **planning pipeline** chains a planner plugin with zero or more *planning request adapters* — pre/post processors that fix start states, enforce joint limits, or smooth trajectories before the result is returned to the client.

### Installation

```bash
# Jazzy
sudo apt install ros-jazzy-moveit

# Humble
sudo apt install ros-humble-moveit
```

Source: [moveit.ai/install-moveit2/binary](https://moveit.ai/install-moveit2/binary/)

### Setting up a robot — MoveIt Setup Assistant

```bash
ros2 launch moveit_setup_assistant setup_assistant.launch.py
```

The wizard walks through:
1. **Load URDF** — imports mesh + kinematic chain
2. **Self-Collision Matrix** — disables always-safe link pairs to cut planning time
3. **Planning Groups** — defines `arm` and `gripper` groups by joint chain or link set
4. **End Effectors** — associates gripper group with the arm's tip link
5. **Configuration Files** — generates a `<robot>_moveit_config` ROS 2 package

### Minimal C++ client (from official tutorial)

Taken verbatim from [`moveit2_tutorials/your_first_project`](https://moveit.picknik.ai/humble/doc/tutorials/your_first_project/your_first_project.html):

```cpp
#include <moveit/move_group_interface/move_group_interface.h>

auto node = std::make_shared<rclcpp::Node>("hello_moveit");
using moveit::planning_interface::MoveGroupInterface;
auto move_group_interface = MoveGroupInterface(node, "panda_arm");

// Set a target pose
geometry_msgs::msg::Pose target_pose;
target_pose.orientation.w = 1.0;
target_pose.position.x = 0.28;
target_pose.position.y = -0.2;
target_pose.position.z = 0.5;
move_group_interface.setPoseTarget(target_pose);

// Plan and execute
moveit::planning_interface::MoveGroupInterface::Plan plan;
bool success = static_cast<bool>(move_group_interface.plan(plan));
if (success) move_group_interface.execute(plan);
```

The `MoveGroupInterface` constructor takes a **group name** that must exactly match a planning group defined in the SRDF.

---

## Common pitfalls

**1. Missing `robot_description_semantic` in the launch file**  
If `move_group` starts but planning hangs forever or returns immediately with `INVALID_MOTION_PLAN`, the SRDF is probably not being loaded. Verify with:
```bash
ros2 param get /move_group robot_description_semantic
```
If empty, your bringup launch is not passing the SRDF. The Setup Assistant generates a correct launch file — start from that rather than hand-rolling it.

**2. Gripper not defined as a separate planning group**  
MoveIt routes execution through the `MoveGroup` action server per planning group. If the gripper joints are folded into the arm group, you lose independent gripper control. Always create two groups: one for the arm kinematic chain (`chain` type) and one for the gripper (`joint` type).

**3. Joint limits inconsistent across URDF, SRDF, and `joint_limits.yaml`**  
MoveIt plans within SRDF velocity/acceleration bounds; `ros2_control` enforces the URDF and hardware limits. A trajectory planned to 100% joint velocity may be rejected by the controller if the URDF specifies a tighter cap. Keep limits identical across all three files, or explicitly set `has_velocity_limits: true` and matching values in `joint_limits.yaml`.

---

## Further reading

- [MoveIt2 Concepts — official docs](https://moveit.picknik.ai/main/doc/concepts/concepts.html)
- [Your First C++ MoveIt Project — step-by-step tutorial](https://moveit.picknik.ai/humble/doc/tutorials/your_first_project/your_first_project.html)
- [moveit2_tutorials GitHub repository](https://github.com/moveit/moveit2_tutorials)

---

*2026-12-28 | ROS 2: Jazzy / Humble*
