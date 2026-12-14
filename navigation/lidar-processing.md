# LiDAR Processing in ROS2

LiDAR is the primary range sensor in mobile robotics — understanding how ROS2 represents, transports, and filters its data is essential before Nav2, SLAM, or any perception pipeline works correctly.

## What it is

ROS2 uses two message types for LiDAR data:

- **`sensor_msgs/msg/LaserScan`** — a single-plane 2D scan (RPLiDAR, Hokuyo, SICK TiM). Stores an array of range values at fixed angular increments between `angle_min` and `angle_max`, with optional per-beam intensity values.
- **`sensor_msgs/msg/PointCloud2`** — an unordered or organized 3D point cloud (Ouster, Velodyne, Livox, depth cameras). A flat byte buffer paired with a `fields[]` descriptor that defines the layout of each point (x, y, z, intensity, ring, timestamp, …).

Nav2 components — `obstacle_layer`, `voxel_layer`, `CollisionMonitor` — consume one or both types directly. Which type your driver publishes determines your processing pipeline.

## How it works

### 2D → 3D projection with `laser_geometry`

For 2D scanners you sometimes need a `PointCloud2` — for multi-layer costmaps or sensor fusion. The `laser_geometry` package ([ros-perception/laser_geometry](https://github.com/ros-perception/laser_geometry/tree/humble)) provides `LaserProjection.projectLaser()`, which accounts for robot motion skew during the scan sweep:

```python
from laser_geometry import LaserProjection
from sensor_msgs.msg import LaserScan

class MyScanNode(Node):
    def __init__(self):
        super().__init__('scan_to_cloud')
        self.projector = LaserProjection()
        self.create_subscription(LaserScan, 'scan', self.cb, 10)

    def cb(self, msg: LaserScan):
        # Returns sensor_msgs/PointCloud2
        cloud = self.projector.projectLaser(msg)
```

Pass `channel_options=LaserProjection.ChannelOption.INTENSITY` to preserve intensity data through the projection.

### Subscribing to PointCloud2 and filtering

3D drivers publish on `PointCloud2` topics. The example below (from [ouster-lidar/ouster-ros-extras, 2024](https://github.com/ouster-lidar/ouster-ros-extras/blob/ros2/scripts/ros2_pcl_filters.py)) demonstrates the canonical subscribe → filter → republish loop. Note the **explicit QoS profile** — hardware drivers require it:

```python
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, LivelinessPolicy
from sensor_msgs.msg import PointCloud2
import pcl

qos_profile = QoSProfile(
    reliability=ReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
    durability=DurabilityPolicy.RMW_QOS_POLICY_DURABILITY_VOLATILE,
    liveliness=LivelinessPolicy.RMW_QOS_POLICY_LIVELINESS_AUTOMATIC,
    depth=5
)

self.subscription = self.create_subscription(
    PointCloud2, '/ouster/points', self.point_cloud_callback, qos_profile=qos_profile)

def point_cloud_callback(self, msg):
    cloud = self.convert_pointcloud2_to_pcl(msg)
    fil = cloud.make_statistical_outlier_filter()
    fil.set_mean_k(10)
    fil.set_std_dev_mul_thresh(1.0)
    filtered = fil.filter()
    self.publisher.publish(self.convert_pcl_to_pointcloud2(filtered, msg.header))
```

**Typical filter chain for mobile robots:**
1. **Voxel grid** — downsample for CPU budget; set leaf size to match your map resolution (e.g. 0.05 m)
2. **Passthrough** — crop by z-height to remove floor reflections and above-robot returns
3. **Statistical outlier removal** — clean sparse range-edge returns before feeding SLAM or costmaps

For C++ pipelines, `pcl_ros` ([ros-perception/perception_pcl](https://github.com/ros-perception/perception_pcl/tree/ros2)) provides drop-in `pcl::fromROSMsg()` / `pcl::toROSMsg()` and composable filter nodes you can wire together without writing subscriber boilerplate.

## Common pitfalls

**1. QoS mismatch causes silent message loss.** Hardware LiDAR drivers (Ouster, Velodyne, RPLiDAR) publish with `BEST_EFFORT` reliability. The ROS2 default subscriber QoS is `RELIABLE`. A `RELIABLE` subscriber silently receives *nothing* from a `BEST_EFFORT` publisher — no warning, no dropped-message log, no error. Always declare subscribers on sensor topics with `rclcpp::SensorDataQoS()` (C++) or an explicit `BEST_EFFORT` profile (Python). Diagnose first with `ros2 topic info <topic> --verbose`.

**2. Using `time.time()` for header timestamps.** `header.stamp` must come from the ROS clock, not wall time. `time.time()` desyncs during simulation, bag playback, and stepped Gazebo runs — TF2 lookups and sensor fusion will silently produce stale or extrapolated transforms. Use `self.get_clock().now().to_msg()` (Python) or `this->now()` (C++) when re-stamping a cloud.

**3. Manual byte iteration over `PointCloud2.data`.** The `data` buffer is packed bytes; getting field offsets or stride wrong yields silently corrupted x/y/z values that look plausible in RViz. Use `sensor_msgs_py.point_cloud2.read_points()` in Python or `pcl::fromROSMsg()` in C++. Only reach for raw byte access in a measured hot path, and verify endianness and `PointField.offset` values before doing so.

## Further reading

- [Nav2 — Setting Up Sensors](https://navigation.ros.org/setup_guides/sensors/setup_sensors.html)
- [ros-perception/laser_geometry (humble)](https://github.com/ros-perception/laser_geometry/tree/humble)
- [Point Cloud Processing in ROS 2 — Fictionlab](https://fictionlab.pl/blog/how-to-process-point-clouds-in-ros-2-a-practical-guide-for-mobile-robots/)

---

*2026-12-14 | ROS2 version: Jazzy/Humble*
