# Sensor Fusion for Navigation

The `robot_localization` package fuses wheel odometry, IMU, and GPS data through an Extended (or Unscented) Kalman Filter to produce a continuous, drift-corrected pose estimate — the foundation every Nav2 stack depends on.

## What it is

Raw wheel odometry accumulates error on slip-prone surfaces; a standalone IMU drifts in heading over seconds; GPS jumps discretely and lags fast maneuvers. Sensor fusion combines these complementary sources so each corrects the other's failure mode.

ROS 2's standard solution is [`robot_localization`](https://github.com/cra-ros-pkg/robot_localization), which offers two state estimation nodes:

- **`ekf_node`** — Extended Kalman Filter, linearises the motion model at each step. Accurate and fast for most indoor/outdoor wheeled robots.
- **`ukf_node`** — Unscented Kalman Filter, propagates sigma points through the nonlinear model. More accurate for robots with significant rotational dynamics but higher CPU cost.

Both track a 15-element state vector: `x, y, z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az`.

The node sits between raw sensors and Nav2: it publishes filtered `/odometry/filtered` and broadcasts the `odom → base_link` TF, while AMCL (or another map localiser) handles `map → odom`.

## How it works

Each sensor input is declared with a topic name and a 15-element boolean config array that selects exactly which state variables that sensor contributes. The following config is from the [Nav2 tutorials repository](https://github.com/ros-navigation/navigation2_tutorials/blob/rolling/sam_bot_description/config/ekf.yaml) (rolling branch):

```yaml
ekf_filter_node:
  ros__parameters:
    frequency: 30.0
    two_d_mode: false
    publish_tf: true

    map_frame: map
    odom_frame: odom
    base_link_frame: base_link
    world_frame: odom      # local fusion: odom→base_link

    odom0: demo/odom
    odom0_config: [false, false, false,   # x, y, z
                   false, false, false,   # roll, pitch, yaw
                   true,  true,  false,   # vx, vy, vz
                   false, false, true,    # vroll, vpitch, vyaw
                   false, false, false]   # ax, ay, az

    imu0: demo/imu
    imu0_config: [false, false, false,
                  false, false, false,
                  false, false, false,
                  false, false, true,     # vyaw only
                  false, false, false]
```

The array order maps directly to the state vector. Here the wheel odometry contributes `vx`, `vy`, and `vyaw`; the IMU contributes `vyaw`. The filter runs the **predict** step at `frequency` Hz regardless of incoming data, and applies a **correct** step whenever a new measurement arrives.

For GPS fusion, change `world_frame` to `map` on a **second** EKF instance dedicated to global data, and keep the first instance (local only) generating `odom → base_link`.

## Common pitfalls

**1. Fusing derivative fields from the same sensor.**  
If you enable both yaw (`[false,false,false, false,false,true, …]`) and angular velocity (`vyaw`) from the same IMU, you're fusing two quantities that are mathematically dependent. The filter will appear to converge but will diverge under noise. Pick one representation per sensor.

**2. Leaving `two_d_mode: false` on a planar robot.**  
On a flat-floor AMR, the IMU's small Z-axis accelerations and micro-roll/pitch readings are noise, not signal. With 3D mode on, the filter wastes degrees of freedom fighting sensor noise that should simply be ignored. Set `two_d_mode: true` for any ground robot.

**3. Breaking the dual-EKF TF tree for GPS.**  
When you switch `world_frame: map` for GPS fusion, that EKF node publishes `map → base_link` directly — which creates a cycle in the TF tree if something else is still publishing `odom → base_link`. Run a separate local-only EKF instance for the `odom → base_link` leg; the GPS-fusing instance handles `map → odom`.

## Further reading

- [Smoothing Odometry with robot_localization — Nav2 docs](https://docs.nav2.org/setup_guides/odom/setup_robot_localization.html)
- [Official ekf.yaml reference (jazzy-devel) — cra-ros-pkg/robot_localization](https://github.com/cra-ros-pkg/robot_localization/blob/jazzy-devel/params/ekf.yaml)
- [Setting Up Odometry — Nav2 Setup Guides](https://navigation.ros.org/setup_guides/odom/setup_odom.html)

---

*2026-12-12 | ROS 2: Jazzy / Humble*
