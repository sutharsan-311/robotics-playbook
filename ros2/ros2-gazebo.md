# ROS2 Simulation with Gazebo

Gazebo (Gz Sim, formerly Ignition Gazebo) is the standard physics simulator for ROS2 robotics development — it validates perception, control, and navigation algorithms without hardware, using the same message interfaces your real robot uses. This article covers the full integration workflow: launching worlds, spawning URDF robots, wiring actuator and sensor plugins, bridging every topic to ROS2, and using `gz_ros2_control` for hardware-abstracted controller development.

## Architecture — Gz Transport and the Bridge

Modern Gazebo is a ground-up rewrite of Gazebo Classic, which reached end-of-life in January 2025. The critical architectural difference from Classic: Gazebo runs its own publish-subscribe middleware called **Gazebo Transport** — entirely separate from ROS2's DDS. The two systems cannot see each other without an explicit bridge.

The `ros_gz` package family mediates this:

| Package | Role |
|---|---|
| `ros_gz_sim` | Launches Gz Sim and spawns entities from ROS2 launch files |
| `ros_gz_bridge` | Translates topics and services between ROS2 and Gz Transport |
| `ros_gz_interfaces` | Shared ROS2 message types for Gz-specific concepts (`ros_gz_interfaces/msg/Entity`, etc.) |
| `ros_gz_image` | High-efficiency image bridge (use instead of `parameter_bridge` for camera streams) |

**Version pairings (choose one):**

| ROS 2 Distro | Gazebo Version | Support |
|---|---|---|
| Jazzy Jalisco (LTS) | Harmonic (LTS) | ✅ Recommended — Ubuntu 24.04 |
| Humble Hawksbill (LTS) | Fortress | ✅ Default — Ubuntu 22.04 |
| Rolling | Ionic | ✅ Latest |

For Jazzy + Harmonic on Ubuntu 24.04:

```bash
sudo apt install ros-jazzy-ros-gz gz-harmonic
```

This pulls in `ros_gz_bridge`, `ros_gz_sim`, `ros_gz_interfaces`, and `ros_gz_image` in one shot.

---

## Launching Gazebo from ROS2

```bash
# Foreground — GUI visible, running immediately
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="empty.sdf -r"

# Headless — no GUI, for CI or remote servers
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="empty.sdf -r -s"
```

`-r` starts the simulation running immediately (without it you must press Play in the GUI). `-s` starts the server without a GUI renderer — mandatory for headless environments.

From a launch file:

```python
# Source: gazebosim/ros_gz — ros_gz_sim_demos/launch/diff_drive.launch.py (Apache 2.0)
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r empty.sdf'}.items(),
    )
    return LaunchDescription([gz_sim])
```

---

## Spawning a Robot from URDF

Publish the URDF via `robot_state_publisher` on `/robot_description`, then use `ros_gz_sim`'s `create` node to inject it:

```python
# Source: ros-controls/gz_ros2_control — gz_ros2_control_demos/launch/ (Apache 2.0)
from launch_ros.actions import Node

Node(
    package='ros_gz_sim',
    executable='create',
    arguments=[
        '-topic', 'robot_description',
        '-name', 'my_robot',
        '-allow_renaming', 'true',
        '-z', '0.01',   # spawn 1 cm above ground — see pitfalls
    ],
    output='screen',
)
```

`-topic` tells the spawner to pull the robot description from the named ROS2 topic rather than a file path. This keeps the URDF as the single source of truth and means changes to `robot_state_publisher` are immediately reflected on the next spawn.

---

## Differential Drive Plugin

The `gz-sim-diff-drive-system` plugin drives a differentially steered robot and publishes odometry. Add it inside your model's `<gazebo>` tag in the URDF:

```xml
<!-- Inside URDF: add as a Gazebo-specific plugin extension -->
<!-- Source: gazebosim/gz-sim — examples/worlds/diff_drive.sdf (Apache 2.0) -->
<gazebo>
  <plugin
    filename="gz-sim-diff-drive-system"
    name="gz::sim::systems::DiffDrive">
    <left_joint>left_wheel_joint</left_joint>
    <right_joint>right_wheel_joint</right_joint>
    <wheel_separation>0.3</wheel_separation>
    <wheel_radius>0.05</wheel_radius>
    <odom_publish_frequency>20</odom_publish_frequency>
    <topic>cmd_vel</topic>
    <max_linear_acceleration>1.0</max_linear_acceleration>
    <min_linear_acceleration>-1.0</min_linear_acceleration>
    <max_angular_acceleration>2.0</max_angular_acceleration>
    <min_angular_acceleration>-2.0</min_angular_acceleration>
    <max_linear_velocity>0.5</max_linear_velocity>
    <min_linear_velocity>-0.5</min_linear_velocity>
    <max_angular_velocity>1.0</max_angular_velocity>
    <min_angular_velocity>-1.0</min_angular_velocity>
  </plugin>
</gazebo>
```

The plugin publishes odometry on `/model/<robot_name>/odometry` and subscribes to `cmd_vel` as a Gazebo Transport topic — both need to be bridged to ROS2.

---

## gz_ros2_control — Hardware-Abstracted Controllers in Simulation

For robots that use `ros2_control` on real hardware, `gz_ros2_control` lets you run the **exact same controller config** in simulation: no separate `sim_interface` code needed.

### Install

```bash
sudo apt install ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers
```

### URDF tags

Replace the `gz-sim-diff-drive-system` plugin with `gz_ros2_control`:

```xml
<!-- Inside URDF — replaces the diff-drive plugin when using gz_ros2_control -->
<!-- Source: ros-controls/gz_ros2_control — docs/index.rst (Apache 2.0) -->

<!-- 1. Controller manager plugin — wires ros2_control to Gazebo's physics step -->
<gazebo>
  <plugin filename="libgz_ros2_control-system.so"
          name="gz_ros2_control::GazeboSimROS2ControlPlugin">
    <parameters>$(find-pkg-share my_robot_bringup)/config/ros2_controllers.yaml</parameters>
    <ros>
      <namespace>/</namespace>
      <remapping>/diff_drive_controller/cmd_vel:=/cmd_vel</remapping>
    </ros>
  </plugin>
</gazebo>

<!-- 2. ros2_control hardware declaration — same as your real hardware URDF,
     except the plugin is GazeboSimSystem instead of your HAL plugin -->
<ros2_control name="GazeboSimSystem" type="system">
  <hardware>
    <plugin>gz_ros2_control/GazeboSimSystem</plugin>
  </hardware>
  <joint name="left_wheel_joint">
    <command_interface name="velocity"/>
    <state_interface name="velocity"/>
    <state_interface name="position"/>
  </joint>
  <joint name="right_wheel_joint">
    <command_interface name="velocity"/>
    <state_interface name="velocity"/>
    <state_interface name="position"/>
  </joint>
</ros2_control>
```

### Launch file — load controllers after spawn

```python
# Source: ros-controls/gz_ros2_control — gz_ros2_control_demos/launch/diff_drive_example.launch.py (Apache 2.0)
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

joint_state_broadcaster_spawner = Node(
    package='controller_manager',
    executable='spawner',
    arguments=['joint_state_broadcaster'],
)

diff_drive_controller_spawner = Node(
    package='controller_manager',
    executable='spawner',
    arguments=[
        'diff_drive_base_controller',
        '--param-file', robot_controllers,     # path to ros2_controllers.yaml
        '--controller-ros-args',
        '-r /diff_drive_base_controller/cmd_vel:=/cmd_vel',
    ],
)

# Wait for joint_state_broadcaster before starting the diff drive controller
load_diff_drive_after_jsb = RegisterEventHandler(
    event_handler=OnProcessExit(
        target_action=joint_state_broadcaster_spawner,
        on_exit=[diff_drive_controller_spawner],
    )
)
```

The `RegisterEventHandler(OnProcessExit(...))` pattern ensures the diff_drive controller is not spawned until `joint_state_broadcaster` has fully started — a race condition that silently causes controllers to fail on fast hardware.

*(Source: [ros-controls/gz_ros2_control — jazzy branch](https://github.com/ros-controls/gz_ros2_control/tree/jazzy/gz_ros2_control_demos); [gz_ros2_control Jazzy docs](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html))*

---

## Bridging Topics

### Bridge direction syntax

The bridge direction is encoded by a single character between the message type strings:

```
/TOPIC@ROS_MSG_TYPE@gz.msgs.GzType    # bidirectional
/TOPIC@ROS_MSG_TYPE[gz.msgs.GzType    # Gz → ROS only
/TOPIC@ROS_MSG_TYPE]gz.msgs.GzType    # ROS → Gz only
```

*(Source: [gazebosim/ros_gz — ros_gz_bridge/README.md, jazzy branch](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/README.md))*

### Common type mappings

| ROS2 type | Gazebo type | Typical topic |
|---|---|---|
| `rosgraph_msgs/msg/Clock` | `gz.msgs.Clock` | `/clock` |
| `geometry_msgs/msg/Twist` | `gz.msgs.Twist` | `/cmd_vel` |
| `nav_msgs/msg/Odometry` | `gz.msgs.Odometry` | `/model/<name>/odometry` |
| `sensor_msgs/msg/LaserScan` | `gz.msgs.LaserScan` | `/scan` |
| `sensor_msgs/msg/PointCloud2` | `gz.msgs.PointCloudPacked` | `/scan/points` |
| `sensor_msgs/msg/Image` | `gz.msgs.Image` | `/camera/image` |
| `sensor_msgs/msg/CameraInfo` | `gz.msgs.CameraInfo` | `/camera/camera_info` |
| `sensor_msgs/msg/Imu` | `gz.msgs.IMU` | `/imu` |
| `sensor_msgs/msg/JointState` | `gz.msgs.Model` | `/world/<w>/model/<m>/joint_state` |
| `tf2_msgs/msg/TFMessage` | `gz.msgs.Pose_V` | `/model/<name>/pose` |
| `sensor_msgs/msg/MagneticField` | `gz.msgs.Magnetometer` | `/magnetometer` |
| `gps_msgs/msg/GPSFix` | `gz.msgs.NavSat` | `/gps` |

*(Full mapping table: [ros_gz_bridge README](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/README.md))*

### YAML bridge configuration

For anything beyond two or three topics, use a YAML config file. This is the production pattern — CLI argument lists become unmaintainable fast:

```yaml
# bridge.yaml — a typical diff-drive robot setup with sensors
# Source: YAML format from ros_gz_bridge README (gazebosim/ros_gz, Apache 2.0)

- ros_topic_name: "/clock"
  gz_topic_name: "/clock"
  ros_type_name: "rosgraph_msgs/msg/Clock"
  gz_type_name: "gz.msgs.Clock"
  direction: GZ_TO_ROS

- ros_topic_name: "/cmd_vel"
  gz_topic_name: "/cmd_vel"
  ros_type_name: "geometry_msgs/msg/Twist"
  gz_type_name: "gz.msgs.Twist"
  direction: ROS_TO_GZ

- ros_topic_name: "/odom"
  gz_topic_name: "/model/my_robot/odometry"
  ros_type_name: "nav_msgs/msg/Odometry"
  gz_type_name: "gz.msgs.Odometry"
  direction: GZ_TO_ROS

- ros_topic_name: "/scan"
  gz_topic_name: "/scan"
  ros_type_name: "sensor_msgs/msg/LaserScan"
  gz_type_name: "gz.msgs.LaserScan"
  direction: GZ_TO_ROS

- ros_topic_name: "/imu"
  gz_topic_name: "/imu"
  ros_type_name: "sensor_msgs/msg/Imu"
  gz_type_name: "gz.msgs.IMU"
  direction: GZ_TO_ROS

- ros_topic_name: "/joint_states"
  gz_topic_name: "/world/empty/model/my_robot/joint_state"
  ros_type_name: "sensor_msgs/msg/JointState"
  gz_type_name: "gz.msgs.Model"
  direction: GZ_TO_ROS
```

Launch with the bridge node:

```python
# Source: gazebosim/ros_gz — ros_gz_sim_demos/launch/diff_drive.launch.py (Apache 2.0)
from launch_ros.actions import Node

bridge = Node(
    package='ros_gz_bridge',
    executable='parameter_bridge',
    arguments=[
        # Inline args are fine for a few topics
        '/model/my_robot/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
        '/model/my_robot/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry',
    ],
    # Set QoS reliability on specific topics (default is best_effort for sensor data)
    parameters=[{
        'qos_overrides./model/my_robot.subscriber.reliability': 'reliable',
    }],
    output='screen',
)
```

For many topics, prefer the YAML file variant:

```bash
# Launch bridge with YAML config
ros2 launch ros_gz_bridge ros_gz_bridge.launch.py \
  bridge_name:=my_bridge \
  config_file:=/path/to/bridge.yaml

# Composable variant — runs bridge inside an existing component container
ros2 launch ros_gz_bridge ros_gz_bridge.launch.py \
  bridge_name:=my_bridge \
  config_file:=/path/to/bridge.yaml \
  use_composition:=True \
  create_own_container:=True
```

### Clock bridge

Gazebo is the only valid `/clock` publisher in a simulation. Use a unidirectional Gz→ROS bridge; with `gz_ros2_control` only `/clock` needs bridging (the controller manager runs in ROS):

```bash
ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock
```

**Note:** If Gazebo detects another `/clock` publisher already on the ROS graph at startup, it switches to publishing only the fully-qualified `/world/<worldname>/clock` topic. The unidirectional bridge above still works because it subscribes from the Gz side.

### Camera image bridge

For camera streams use `ros_gz_image` instead of `parameter_bridge` — it avoids a full deserialise/re-serialise on every frame:

```bash
ros2 run ros_gz_image image_bridge /camera/image
```

For an optical-frame `frame_id` override (required by most RViz2 and image processing nodes — see REP-103):

```bash
ros2 run ros_gz_bridge parameter_bridge \
  /camera/image@sensor_msgs/msg/Image@gz.msgs.Image \
  /camera/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo \
  --ros-args -p override_frame_id:=camera_optical_frame
```

*(Source: [gazebosim/ros_gz — ros_gz_sim_demos/launch/camera.launch.py (Apache 2.0)](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_sim_demos/launch/camera.launch.py))*

---

## Sensor Plugin Reference (URDF)

Sensors require world-level systems as well as model-level plugins. The world SDF (or added via xacro conditional blocks in launch) must include:

```xml
<!-- World-level systems required for all visual/lidar sensors -->
<plugin filename="gz-sim-sensors-system"
        name="gz::sim::systems::Sensors">
  <render_engine>ogre2</render_engine>
</plugin>
<plugin filename="gz-sim-imu-system"
        name="gz::sim::systems::Imu"/>
```

### LiDAR (GPU ray) sensor

```xml
<!-- 2D LiDAR on the lidar_link -->
<gazebo reference="lidar_link">
  <sensor name="lidar" type="gpu_lidar">
    <update_rate>10</update_rate>
    <topic>/scan</topic>
    <gz_frame_id>lidar_link</gz_frame_id>
    <lidar>
      <scan>
        <horizontal>
          <samples>360</samples>
          <min_angle>-3.14159</min_angle>
          <max_angle>3.14159</max_angle>
        </horizontal>
      </scan>
      <range>
        <min>0.12</min>
        <max>12.0</max>
        <resolution>0.01</resolution>
      </range>
      <noise>
        <type>gaussian</type>
        <stddev>0.005</stddev>
      </noise>
    </lidar>
    <visualize>true</visualize>
  </sensor>
</gazebo>
```

### RGB camera sensor

```xml
<!-- RGB camera on the camera_link -->
<!-- Source: pattern from gazebosim/ros_gz — ros_gz_sim_demos (Apache 2.0) -->
<gazebo reference="camera_link">
  <sensor name="camera" type="camera">
    <update_rate>30</update_rate>
    <topic>/camera</topic>
    <gz_frame_id>camera_link</gz_frame_id>
    <camera>
      <horizontal_fov>1.047</horizontal_fov>  <!-- 60° FOV -->
      <image>
        <width>640</width>
        <height>480</height>
        <format>R8G8B8</format>
      </image>
      <clip>
        <near>0.05</near>
        <far>50.0</far>
      </clip>
      <noise>
        <type>gaussian</type>
        <mean>0.0</mean>
        <stddev>0.007</stddev>
      </noise>
    </camera>
  </sensor>
</gazebo>
```

Bridge the camera stream (use `ros_gz_image` for efficiency; use `parameter_bridge` if you need `override_frame_id`):

```bash
# Efficient image bridge (Gz → ROS, no full CDR round-trip)
ros2 run ros_gz_image image_bridge /camera

# Or via parameter_bridge with optical frame override
ros2 run ros_gz_bridge parameter_bridge \
  /camera@sensor_msgs/msg/Image@gz.msgs.Image \
  /camera/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo \
  --ros-args -p override_frame_id:=camera_optical_frame
```

### IMU sensor

```xml
<!-- IMU on the base_link -->
<gazebo reference="base_link">
  <sensor name="imu_sensor" type="imu">
    <update_rate>100</update_rate>
    <topic>/imu</topic>
    <gz_frame_id>base_link</gz_frame_id>
    <imu>
      <angular_velocity>
        <x><noise type="gaussian"><mean>0</mean><stddev>0.009</stddev></noise></x>
        <y><noise type="gaussian"><mean>0</mean><stddev>0.009</stddev></noise></y>
        <z><noise type="gaussian"><mean>0</mean><stddev>0.009</stddev></noise></z>
      </angular_velocity>
      <linear_acceleration>
        <x><noise type="gaussian"><mean>0</mean><stddev>0.021</stddev></noise></x>
        <y><noise type="gaussian"><mean>0</mean><stddev>0.021</stddev></noise></y>
        <z><noise type="gaussian"><mean>0</mean><stddev>0.021</stddev></noise></z>
      </linear_acceleration>
    </imu>
  </sensor>
</gazebo>
```

---

## Diagnostic CLI

```bash
# List all Gazebo Transport topics (before the bridge is up)
gz topic -l

# Echo a Gz topic directly — useful when ROS side is silent
gz topic -e -t /model/my_robot/odometry

# Publish a test command directly to Gz Transport (bypasses bridge)
gz topic -t "/model/my_robot/cmd_vel" -m gz.msgs.Twist \
  -p "linear: {x: 0.5}, angular: {z: 0.0}"

# List active Gz services
gz service -l

# Check simulation stats (real-time factor, step count)
gz stats

# Pause / unpause the simulation from CLI
gz service -s /world/empty/control \
  --reqtype gz.msgs.WorldControl \
  --reptype gz.msgs.Boolean \
  --timeout 1000 \
  --req "pause: false"
```

---

## Common Pitfalls

**1. `use_sim_time` is per-node, not global.**
Unlike ROS1, there is no global `use_sim_time` switch in ROS2. Set it on *every* node — especially `robot_state_publisher`, your navigation stack, and any controller. Missing even one node produces TF extrapolation errors that log as generic transform failures with no mention of time configuration. Set it in your launch file for all nodes at once:
```python
parameters=[{'use_sim_time': True}]
```

**2. Spawning at z=0 triggers physics explosions.**
If a wheeled robot's collision geometry is placed exactly at the ground plane (z=0.0), the physics engine detects an immediate contact penetration and applies enormous corrective forces. Always spawn at a small positive z offset (`-z 0.01` is the convention — 1 cm).

**3. URDF→SDF conversion silently drops sensors on joints.**
Gazebo converts URDF to SDF internally, but sensors declared on a `<joint>` element are discarded — only sensors on `<link>` elements survive. If a sensor doesn't appear in Gz, check which element it's parented to and move it to a link.

**4. Mixed-direction bridge arguments are order-sensitive.**
On the CLI, the direction indicator (`@`, `[`, `]`) between the two message types sets direction: `[` = Gz→ROS, `]` = ROS→Gz. Getting this backwards means the bridge starts but no messages flow. When in doubt, use `@` (bidirectional) during development, then switch to directional for production to avoid loopback.

**5. Sensor topics may be fully-qualified, not plain `/scan`.**
When a sensor's `<topic>` tag is set to `/scan`, Gazebo may actually publish it as `/world/<worldname>/model/<robotname>/link/<linkname>/sensor/<sensorname>/scan` depending on the sensor type and plugin version. Run `gz topic -l` with the simulation running to see what Gazebo actually publishes, then match that in `gz_topic_name` in your bridge config.

**6. `gz-sim-sensors-system` missing at world level causes all sensors to silently produce nothing.**
The `gz::sim::systems::Sensors` plugin must be loaded at the **world** level (not inside the robot model) before any sensor plugins will fire. If your LiDAR or camera produces no messages, verify the world SDF includes `gz-sim-sensors-system`. When launching from a ROS2 launch file, this means adding a world SDF that includes the required world plugins, not just spawning your URDF.

**7. Camera `frame_id` from Gazebo is in body frame, not optical frame.**
Gazebo sets the camera `frame_id` to the link frame (Z-up). ROS2 vision tooling expects an optical frame (Z-forward, per REP-103). Use `override_frame_id` on the bridge and publish a static transform between the link frame and the optical frame, or the camera info will be rejected by most image processing nodes.

**8. Headless mode requires `-s` flag, not just no display.**
Setting `DISPLAY=` or running over SSH is not sufficient. Gazebo still tries to initialize a renderer unless you explicitly pass the `-s` server-only flag. Use `gz_args:="world.sdf -r -s"` in your launch arguments for CI environments.

**9. `gz_ros2_control` controller spawner race: start `joint_state_broadcaster` first.**
The `diff_drive_controller` reads joint state from the hardware interface, but `robot_state_publisher` and Nav2 need `/joint_states` before they can initialise. Use `RegisterEventHandler(OnProcessExit(...))` to sequence controller spawners — always start `joint_state_broadcaster` before any motion controller.

**10. Bridge QoS defaults to `best_effort` for sensor topics.**
`ros_gz_bridge` defaults to `BEST_EFFORT` reliability for sensor topics, matching the Gazebo Transport QoS. Any Nav2 node or subscriber with the default ROS2 `RELIABLE` QoS will connect but receive nothing. Set `qos_overrides.<topic>.subscriber.reliability: reliable` as a bridge parameter, or match your subscribers to `BEST_EFFORT` with `qos_profile_sensor_data`.

---

## Further reading

- [Use ROS 2 to interact with Gazebo — Gazebo Harmonic docs](https://gazebosim.org/docs/harmonic/ros2_integration/) — official bridge setup, YAML config format, composable node deployment
- [Moving the Robot — Gazebo Harmonic docs](https://gazebosim.org/docs/harmonic/moving_robot/) — diff-drive plugin reference, topic names, keyboard teleoperation
- [Migrating from Gazebo Classic — Gazebo Harmonic docs](https://gazebosim.org/docs/harmonic/migrating_gazebo_classic_ros2_packages/) — plugin name mapping from Classic to Gz Sim, URDF tag changes
- [gazebosim/ros_gz — ros_gz_bridge README (jazzy branch)](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/README.md) — full ROS2 ↔ Gz Transport type mapping table, YAML config spec, service bridge, `override_frame_id` parameter
- [ros_gz_sim_demos — gazebosim/ros_gz (GitHub)](https://github.com/gazebosim/ros_gz/tree/jazzy/ros_gz_sim_demos) — complete launch files for diff_drive, camera, GPU lidar, IMU, and RViz2 integration
- [gz_ros2_control — ROS 2 Control Jazzy docs](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html) — wiring ros2_control through the URDF into Gazebo Harmonic; GazeboSimSystem plugin, hold_joints parameter
- [gz_ros2_control_demos — ros-controls/gz_ros2_control (GitHub)](https://github.com/ros-controls/gz_ros2_control/tree/jazzy/gz_ros2_control_demos) — complete diff_drive and ackermann examples with URDF, YAML, and launch files
- [gz-sim diff_drive.sdf example — gazebosim/gz-sim (GitHub)](https://github.com/gazebosim/gz-sim/blob/gz-sim8/examples/worlds/diff_drive.sdf) — the canonical diff-drive plugin configuration used in this article

---
*2026-12-19 | ROS2 version: Jazzy / Humble — Gazebo Harmonic / Fortress*
