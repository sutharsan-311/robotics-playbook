# AMCL — Adaptive Monte Carlo Localization

AMCL is Nav2's default localization algorithm: a particle filter that estimates where a robot is on a known map by fusing laser scans with odometry. It's the first thing you configure when deploying a production AMR.

## What it is

AMCL localizes a robot in a **known, static 2D map** by maintaining a probability distribution over possible poses as a set of weighted particles. Each particle is a candidate pose `(x, y, θ)`; the filter iteratively propagates particles through the motion model, weights them against the latest laser scan, and resamples — concentrating probability mass around the most likely pose.

The "Adaptive" label covers two algorithms working together:

- **KLD-Sampling MCL** — dynamically adjusts the particle count based on Kullback-Leibler divergence. When the robot is uncertain (particles spread across many bins in pose-space), the count climbs toward `max_particles`. Once converged, it shrinks toward `min_particles`, keeping CPU load proportional to uncertainty.
- **Augmented MCL** — injects random particles drawn from the sensor model when scan-match quality suddenly drops. This is what allows partial recovery after the robot is physically moved ("kidnapped robot" scenario).

AMCL subscribes to `/scan` and `/tf` (odom → base), and publishes the `map → odom` transform. Nav2's planner and controller work off that transform.

## How it works

### Motion model

After each odom delta, particles are perturbed by a probabilistic motion model. For a differential drive, the four `alpha` parameters encode how much translational and rotational noise the drive train produces:

| Parameter | Noise source |
|-----------|-------------|
| `alpha1`  | Rotation noise from rotation |
| `alpha2`  | Rotation noise from translation |
| `alpha3`  | Translation noise from translation |
| `alpha4`  | Translation noise from rotation |

Higher `alpha` values = more uncertain odometry = wider particle spread after each step.

### Sensor model

The default `likelihood_field` model: for each laser hit, look up the distance to the nearest occupied cell in the map and score via a Gaussian. It is fast and robust to small map errors, at the cost of ignoring beam direction. The alternative `beam` model is physically more accurate but slow.

### Configuration — real defaults from `nav2_bringup`

The snippet below is the AMCL block from the official [`nav2_bringup/params/nav2_params.yaml`](https://github.com/ros-navigation/navigation2/blob/main/nav2_bringup/params/nav2_params.yaml):

```yaml
amcl:
  ros__parameters:
    alpha1: 0.2
    alpha2: 0.2
    alpha3: 0.2
    alpha4: 0.2
    alpha5: 0.2
    base_frame_id: "base_footprint"
    global_frame_id: "map"
    odom_frame_id: "odom"
    scan_topic: scan
    robot_model_type: "nav2_amcl::DifferentialMotionModel"
    laser_model_type: "likelihood_field"
    laser_likelihood_max_dist: 2.0
    max_beams: 60
    min_particles: 500
    max_particles: 2000
    pf_err: 0.05
    pf_z: 0.99
    update_min_d: 0.25
    update_min_a: 0.2
    resample_interval: 1
    transform_tolerance: 1.0
    recovery_alpha_slow: 0.0
    recovery_alpha_fast: 0.0
    tf_broadcast: true
    set_initial_pose: false
```

For an **omnidirectional** base, change `robot_model_type` to `"nav2_amcl::OmnidirectionalMotionModel"` and add `alpha5` (strafe-to-rotation noise).

To suppress AMCL from publishing `map → odom` (e.g., when a separate localization node owns that transform), set `tf_broadcast: false`.

## Common pitfalls

**1. Skipping the initial pose estimate**
AMCL starts with a uniform distribution across the entire map. Navigation will fail or behave erratically until the filter converges. Always publish an initial pose — either via RViz's "2D Pose Estimate" button, or by wiring `set_initial_pose: true` with explicit `initial_pose: {x, y, yaw}` in your params for headless deployments.

**2. Particle starvation on large maps**
The default `min_particles: 500` and `max_particles: 2000` are sized for ≤ 100 m² environments. For warehouse-scale maps (> 5000 m²), you need to push `max_particles` to 5000–10000, otherwise KLD sampling settles too early and the pose estimate drifts. Watch for `amcl_pose` covariance growing over time as the tell.

**3. Symmetric map ambiguity**
On maps with long identical corridors or repeated cell geometry (common in warehouses and hospitals), AMCL often locks onto a mirrored or rotated copy of the true pose. The filter has no mechanism to break ties — both poses produce equal scan scores. Mitigation: use a fiducial (AprilTag, QR) at known landmarks to inject a correction at startup, or deploy alongside a secondary sensor (e.g., WiFi RSSI, UWB) to break symmetry.

## Further reading

- [Nav2 AMCL Configuration Reference](https://navigation.ros.org/configuration/packages/configuring-amcl.html) — full parameter list with types, defaults, and descriptions
- [nav2_bringup/params/nav2_params.yaml (main)](https://github.com/ros-navigation/navigation2/blob/main/nav2_bringup/params/nav2_params.yaml) — canonical starting-point config used by Nav2 CI
- [ROS Navigation Tuning Guide (Zheng, 2017)](https://arxiv.org/abs/1706.09068) — still the best systematic treatment of tuning AMCL alpha parameters and understanding cost functions

---
*2026-12-07 | Nav2 tested on ROS 2 Humble / Jazzy*
