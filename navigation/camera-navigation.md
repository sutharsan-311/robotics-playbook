# Camera-based Navigation and Depth Estimation

Camera-based depth gives robots a 3D view of the world without a dedicated LiDAR — but turning raw pixels into reliable navigation-grade geometry demands understanding the full pipeline from sensor to costmap.

## What it is

Depth estimation from cameras covers two distinct approaches in ROS 2:

**Geometric stereo** — a calibrated, hardware-synchronised stereo pair yields metric depth via disparity. `stereo_image_proc` rectifies both images and computes a disparity map; `depth_image_proc` converts the resulting depth image into a `sensor_msgs/PointCloud2` that Nav2's costmap layers can consume directly.

**AI monocular depth** — a single RGB camera fed through a learned model (Depth Anything, Metric3D, DepthPro, UniDepth) produces a depth image without hardware stereo. The Nav2 Jazzy docs explicitly document this path using `depth_image_proc` → `VoxelLayer`, noting that *absolute depth accuracy from monocular AI is insufficient for path-planning* but adequate for local obstacle marking at short range.

Both paths converge at the same ROS 2 interface: a rectified depth image (`sensor_msgs/Image`, encoding `16UC1` mm or `32FC1` m) plus a matching `sensor_msgs/CameraInfo`, consumed by `depth_image_proc` nodes to produce a `PointCloud2`.

## How it works

### Core pipeline

```
[stereo pair / RGB + AI model]
         ↓
  depth image (16UC1 / 32FC1)
  camera_info
         ↓
  depth_image_proc::PointCloudXyzNode
         ↓
  sensor_msgs/PointCloud2  →  Nav2 VoxelLayer / ObstacleLayer
```

### depth_image_proc — the workhorse

`PointCloudXyzNode` from the `depth_image_proc` package (part of `image_pipeline`) subscribes to two topics and publishes one:

| Direction | Topic | Type |
|-----------|-------|------|
| Sub | `image_rect` | `sensor_msgs/Image` |
| Sub | `camera_info` | `sensor_msgs/CameraInfo` |
| Pub | `points` | `sensor_msgs/PointCloud2` |

Run it directly:

```bash
ros2 run depth_image_proc point_cloud_xyz_node \
  --ros-args \
  -r image_rect:=/camera/depth/image_rect_raw \
  -r camera_info:=/camera/depth/camera_info \
  -r points:=/camera/points \
  -p queue_size:=5
```

(Source: [depth_image_proc docs, docs.ros.org](https://docs.ros.org/en/rolling/p/depth_image_proc/doc/components.html))

For composable-node deployments (lower latency via intra-process comms), use `depth_image_proc::PointCloudXyzNode` as a plugin inside a `ComposableNodeContainer` — the official examples directory at `depth_image_proc/examples/` in the [image_pipeline repo](https://github.com/ros-perception/image_pipeline) has ready-made launch files (`point_cloud_xyz.launch.py`).

### Nav2 VoxelLayer integration

Wire the point cloud into the local costmap as an observation source. Minimal YAML:

```yaml
local_costmap:
  ros__parameters:
    plugins: ["voxel_layer", "inflation_layer"]
    voxel_layer:
      plugin: "nav2_costmap_2d::VoxelLayer"
      enabled: true
      observation_sources: depth_camera
      depth_camera:
        topic: /camera/points
        data_type: PointCloud2        # not the default LaserScan
        marking: true
        clearing: true
        obstacle_range: 3.0
        min_obstacle_height: 0.0
        max_obstacle_height: 2.0
        sensor_frame: camera_depth_optical_frame
```

The key non-obvious field is `data_type: PointCloud2` — the default is `LaserScan` and omitting this silently drops all depth observations.

(Source: [Nav2 AI Depth Estimation tutorial — Jazzy](https://docs.nav2.org/jazzy/tutorials/general_tutorials/depth_ai_integration/depth_ai_integration/))

## Common pitfalls

**1. Timestamp mismatch kills synchronisation.**
`PointCloudXyzNode` uses an exact-time synchroniser between `image_rect` and `camera_info`. If the driver publishes them with slightly different stamps (common with USB cameras), the node silently drops all messages. Use `message_filters::ApproximateTimeSynchronizer` in custom nodes, or set the driver's `camera_info` to inherit the image stamp. For stereo, hardware sync between left and right is non-negotiable — software sync introduces motion smear that destroys disparity quality at speed.

**2. Uncalibrated or poorly rectified cameras.**
Stereo disparity is sensitive to calibration error: > ~5 pixel epipolar residual at 5 m typically makes projected points unusable for costmap marking. Always validate with `camera_calibration` (`ros2 run camera_calibration cameracalibrator`) and check the reprojection error before integrating into navigation. Monocular AI models are less sensitive but still require accurate `camera_info` for the depth-to-point-cloud projection step.

**3. Scale ambiguity with vanilla monocular depth.**
Models like early DepthAnything return *relative* depth — values are proportional but not metric. Nav2's planner and controller operate in real-world metres; feeding relative depth produces phantom obstacles at wildly wrong ranges. Use metric-output models (Metric3D v2, DepthPro, Depth Anything v3 with metric mode, or stereo-based AI like NVIDIA Fast-FoundationStereo) whenever the depth feeds any planning or clearing layer. If you must use relative depth, restrict it to a purely reactive obstacle-marking layer with a conservative `obstacle_range`.

## Further reading

- [depth_image_proc — official ROS 2 documentation](https://docs.ros.org/en/rolling/p/depth_image_proc/doc/index.html)
- [AI Depth Estimation with Nav2 Costmap (Nav2 Jazzy tutorial)](https://docs.nav2.org/jazzy/tutorials/general_tutorials/depth_ai_integration/depth_ai_integration/)
- [ros-perception/image_pipeline — GitHub](https://github.com/ros-perception/image_pipeline)

---
*2026-12-21 | ROS 2: Jazzy / Humble*
