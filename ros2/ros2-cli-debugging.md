# ROS2 Debugging with ros2 CLI Tools

The `ros2` CLI is your first line of defence when a system misbehaves — before you reach for a debugger or rewrite anything. It exposes the full communication graph without touching source code: node discovery, topic introspection, service calls, parameter editing, bag recording, log-level tuning, lifecycle state inspection, composable node management, and network diagnostics, all from the shell.

This article covers the full CLI surface area in diagnostic order — from "what is running?" to "why isn't it talking?" to "what is the network doing?" to "capture it for offline analysis."

---

## The diagnostic funnel

Every investigation follows the same three-step funnel:

1. **List** — discover what entities exist in the graph
2. **Info** — inspect one entity's connections and QoS
3. **Echo / call** — observe live data or inject test traffic

If you skip to step 3 without steps 1 and 2, you waste time on the wrong topic or the wrong node.

---

## Node introspection

```bash
# All active nodes
ros2 node list

# Full node graph: publishers, subscribers, services, action servers/clients
ros2 node info /turtlesim

# Node info with full QoS details on every endpoint (verbose)
ros2 node info -v /my_robot_driver

# Count nodes and check process IDs (Jazzy+)
ros2 node list --all
```

`ros2 node info` is the fastest way to confirm whether a node has actually advertised the topics you expect. A node that crashes during startup may still appear briefly in `node list` before the daemon clears it — `node info` will return an empty graph in that case.

---

## Topic inspection

### Enumerate and inspect

```bash
ros2 topic list -t            # all active topics with their type
ros2 topic info /scan         # publisher count, subscriber count
ros2 topic info -v /scan      # + full QoS profile of every endpoint including GUIDs
```

`ros2 topic info -v` is the definitive tool for diagnosing silent QoS mismatches (see [Common pitfalls](#common-pitfalls)). Every endpoint's reliability, durability, depth, deadline, and liveliness are shown — look for mismatched lines between publisher and subscriber sections.

### Stream live data

```bash
ros2 topic echo /turtle1/cmd_vel          # all messages
ros2 topic echo --once /turtle1/pose      # single message then exit

# Print only a specific sub-field (dot-notation path)
ros2 topic echo /odom --field pose.pose.position

# Suppress large arrays to keep output readable (PointCloud2, Image)
ros2 topic echo /camera/color/image_raw --no-arr

# Full array output — overrides the default truncation limit
ros2 topic echo /camera/color/image_raw --full-length

# Include message metadata: source timestamp, received timestamp,
# publication and reception sequence numbers
ros2 topic echo /scan --include-message-info

# CSV output — all scalar fields comma-separated, one line per message.
# When combined with --include-message-info, timestamps are prepended.
# Useful for piping to awk, pandas, or a CSV recorder.
ros2 topic echo /odom --csv

# Filter messages with a Python expression (msg is the message object)
# Only print messages where the lidar returns something within 0.5 m
ros2 topic echo /scan --filter "min(msg.ranges) < 0.5"
```

`--filter` accepts an arbitrary Python expression evaluated with `msg` bound to the incoming message object. Use it to narrow high-rate topics to interesting cases without modifying source code.

*(Source: [ros2cli — ros2topic/verb/echo.py, jazzy](https://github.com/ros2/ros2cli/blob/jazzy/ros2topic/ros2topic/verb/echo.py))*

### Measure rate and bandwidth

```bash
ros2 topic hz /scan                 # measured publish frequency (Hz)
ros2 topic bw /camera/image_raw     # bandwidth in bytes/s
ros2 topic delay /odom              # header.stamp vs wall-clock lag (needs Header)
```

`ros2 topic hz` reports the *receiving* rate at your machine, not the publisher's true rate. Network congestion or large QoS queues can cause it to under-report. Cross-check with `ros2 topic bw`; use `ros2 topic delay` to quantify latency.

### Inject test traffic

```bash
# One-shot publish
ros2 topic pub --once /turtle1/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 1.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.5}}'

# Continuous at 10 Hz
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.5}, angular: {z: 0.0}}'

# Publish N times then exit
ros2 topic pub --times 3 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.1}}'
```

*(Source: [docs.ros.org — Understanding ROS 2 Topics, Jazzy](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Topics/Understanding-ROS2-Topics.html))*

---

## Interface inspection

Before calling a service or publishing a topic, inspect the exact field layout:

```bash
# Show the full field definition for any message, service, or action type
ros2 interface show geometry_msgs/msg/Twist
ros2 interface show turtlesim/srv/Spawn
ros2 interface show nav2_msgs/action/NavigateToPose

# Print a zero-filled YAML template ready to paste into ros2 topic pub / service call
ros2 interface proto nav_msgs/msg/Odometry

# List all interfaces exported by a package
ros2 interface list | grep nav_msgs

# List all interface packages
ros2 interface packages
```

`ros2 interface proto` outputs a minimal instantiation template — all fields set to their zero values — which is the fastest way to build a valid `ros2 topic pub` or `ros2 service call` YAML payload without memorising field names.

---

## Service calls

```bash
ros2 service list -t                          # all active services with type

# Call a service
ros2 service call /spawn turtlesim/srv/Spawn \
  '{x: 2.0, y: 2.0, theta: 0.2, name: "turtle2"}'

# Check the interface definition before calling
ros2 interface show turtlesim/srv/Spawn
```

The YAML payload must match the **Request** section of the `.srv` file exactly. `ros2 interface show` prints the separator `---` between request and response so you know which fields you need to fill.

---

## Action debugging

```bash
ros2 action list -t                           # all action servers with type
ros2 action info /navigate_to_pose            # client/server count

# Send a goal and stream feedback
ros2 action send_goal /navigate_to_pose \
  nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}'

# Send goal and also print feedback while executing
ros2 action send_goal --feedback /navigate_to_pose \
  nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}'
```

---

## Parameter inspection and editing

```bash
ros2 param list /turtlesim                        # all parameters on a node
ros2 param get /turtlesim background_r            # read one value
ros2 param set /turtlesim background_r 150        # write at runtime

# Describe: type, range constraints, description string
ros2 param describe /turtlesim background_r

# Snapshot all parameters to YAML (useful before making changes)
ros2 param dump /turtlesim > turtlesim_params.yaml

# Restore from snapshot at runtime
ros2 param load /turtlesim turtlesim_params.yaml

# Load a parameter file at node startup (affects read-only params too)
ros2 run turtlesim turtlesim_node --ros-args --params-file turtlesim_params.yaml
```

*(Source: [docs.ros.org — Using the ros2 param command-line tool, Jazzy](https://docs.ros.org/en/jazzy/How-To-Guides/Using-ros2-param.html))*

`ros2 param dump` before any parameter change gives you a restore point. `ros2 param load` at runtime skips read-only parameters with a warning — load at startup if you need those.

---

## Bag recording for offline analysis

```bash
# Record all topics
ros2 bag record -a

# Record specific topics only
ros2 bag record /scan /odom /cmd_vel

# Record with a named output directory
ros2 bag record -a -o my_robot_session

# Inspect: topic list, message count, duration, file size, QoS profiles
ros2 bag info my_robot_session/

# Replay at real time (with /clock for use_sim_time nodes)
ros2 bag play my_robot_session/ --clock

# Replay at half speed
ros2 bag play --rate 0.5 my_robot_session/

# Skip to 30 s into the bag
ros2 bag play my_robot_session/ --start-offset 30.0

# Replay only specific topics
ros2 bag play my_robot_session/ --topics /scan /odom

# Loop indefinitely
ros2 bag play --loop my_robot_session/
```

*(Source: [github.com/ros2/rosbag2 — jazzy branch](https://github.com/ros2/rosbag2/tree/jazzy))*

Bags are stored as directories containing an `.mcap` file (default since Humble) plus a `metadata.yaml`. The `.mcap` format supports random-access seeks — `--start-offset <seconds>` jumps without scanning the whole file.

---

## Log level control at runtime

ROS 2 uses five severity levels: `DEBUG`, `INFO`, `WARN`, `ERROR`, `FATAL`. The default is `INFO`. You can change the floor level globally or per named logger when launching a node:

```bash
# Set all loggers to DEBUG for this invocation
ros2 run my_pkg my_node --ros-args --log-level debug

# Set a specific named logger to DEBUG, leave others at INFO
ros2 run my_pkg my_node --ros-args --log-level my_node.MotionPlanner:=debug

# Multiple overrides in one command
ros2 run my_pkg my_node --ros-args \
  --log-level debug \
  --log-level my_node.SensorFusion:=info
```

Logger names follow the node name and class hierarchy. The named logger syntax is `logger_name:=level` — note the `:=` separator.

**Runtime log level change without restarting** (Jazzy+):

```bash
# Change a live node's logger level via service call — no restart needed
ros2 service call /my_node/set_logger_levels \
  rcl_interfaces/srv/SetLoggerLevels \
  '{levels: [{name: "my_node", level: 10}]}'
# level values: 10=DEBUG, 20=INFO, 30=WARN, 40=ERROR, 50=FATAL

# Query current logger levels on a live node
ros2 service call /my_node/get_logger_levels \
  rcl_interfaces/srv/GetLoggerLevels '{names: ["my_node"]}'
```

**Log file location** (default):
```bash
# Logs are written to ~/.ros/log/ — each session gets a UUID-named directory
ls ~/.ros/log/
# Latest session symlink
ls -la ~/.ros/log/latest
```

*(Source: [docs.ros.org — Logging and logger configuration, Jazzy](https://docs.ros.org/en/jazzy/Tutorials/Demos/Logging-and-logger-configuration.html))*

---

## Lifecycle node inspection

Lifecycle nodes go through states (`unconfigured → inactive → active → finalized`) managed by a lifecycle manager. You can inspect and manually drive state transitions from the CLI — useful when a Nav2 server stalls during bring-up.

```bash
# List available transitions from the node's current state
ros2 lifecycle list /my_lifecycle_node

# Query the node's current state
ros2 lifecycle get /my_lifecycle_node

# Trigger a named transition
ros2 lifecycle set /my_lifecycle_node configure
ros2 lifecycle set /my_lifecycle_node activate
ros2 lifecycle set /my_lifecycle_node deactivate
ros2 lifecycle set /my_lifecycle_node cleanup
ros2 lifecycle set /my_lifecycle_node shutdown

# Monitor all state transitions in real time
ros2 topic echo /my_lifecycle_node/transition_event
```

*(Source: [github.com/ros2/demos — lifecycle/README.rst](https://github.com/ros2/demos/blob/master/lifecycle/README.rst))*

If the lifecycle manager is driving the nodes you want to inspect, call `ros2 lifecycle get` without touching `set` — triggering a transition manually while the manager is active will put the system in an unexpected state.

---

## Composable node inspection

For systems using component containers, `ros2 component` lets you see which plugins are loaded and unload them at runtime without stopping the container:

```bash
# List all running containers and the components loaded in each
ros2 component list

# List components in a specific container by node name
ros2 component list /ComponentManager

# Load a plugin into a running container at runtime
ros2 component load /ComponentManager composition composition::Talker \
    -e use_intra_process_comms:=true

# Unload by numeric component ID (shown by ros2 component list)
ros2 component unload /ComponentManager 1

# Start a bare container (useful for ad-hoc debugging)
ros2 run rclcpp_components component_container \
    --ros-args -r __node:=ComponentManager
```

*(Source: [Composing multiple nodes in a single process — ROS 2 Jazzy docs](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Composition.html))*

If `ros2 component list` shows a component that should not be there, or a component is missing, check that the container's `--target_container` name in the launch file matches what `ros2 component list` reports.

---

## Environment validation with ros2 doctor

`ros2 doctor` examines your environment and the live graph, then reports warnings and errors. Run it first on a new machine or after any ROS distro change.

```bash
ros2 doctor           # summary: pass / warn / fail count
ros2 doctor --report  # full detail across five sections
```

The `--report` flag emits five sections:

| Section | What it checks |
|---|---|
| `NETWORK CONFIGURATION` | Interface IPs, multicast availability |
| `PLATFORM INFORMATION` | OS, kernel, Python/RMW versions |
| `RMW MIDDLEWARE` | Active RMW implementation, vendor |
| `ROS 2 INFORMATION` | Distribution, package versions |
| `TOPIC LIST` | All active topics and their QoS |

`ros2 wtf` is an alias for `ros2 doctor` — same output, different vibes.

*(Source: [docs.ros.org — ros2doctor package, Jazzy](https://docs.ros.org/en/jazzy/p/ros2doctor/))*

---

## Network multicast testing

When nodes can't see each other across hosts, the first question is whether multicast UDP is reaching the other machine at all — before diagnosing DDS configuration.

`ros2 multicast` sends or receives a single UDP multicast packet to the DDS well-known multicast group (`239.255.0.1:7400`):

```bash
# Terminal on Machine B — listen for a multicast packet
ros2 multicast receive

# Terminal on Machine A — send a multicast packet
ros2 multicast send
# Success: Machine B prints "Received from <IP>: 'Hello World!'"
# Failure: Machine B receives nothing → multicast blocked at network layer
```

This test bypasses ROS entirely — it goes straight to the IP multicast layer. If `ros2 multicast` succeeds but ROS nodes still can't discover each other:
1. Both machines are using different `ROS_DOMAIN_ID` → DDS ports don't match
2. Mixed `RMW_IMPLEMENTATION` values → different DDS wire protocols
3. A firewall is allowing IGMP join but blocking the data traffic

If `ros2 multicast` fails:
- Cloud VMs (AWS/GCP/Azure): multicast is disabled by default on the VPC; use Fast DDS Discovery Server or Zenoh RMW instead
- Docker default bridge: use `--network host` or configure multicast on the bridge
- Managed WiFi APs: multicast snooping may filter packets; test on a wired connection

*(Source: [ros2cli — ros2multicast, jazzy](https://github.com/ros2/ros2cli/tree/master/ros2multicast))*

---

## The ROS 2 daemon

CLI tools like `ros2 node list` and `ros2 topic list` talk to the daemon — a background process that maintains a cached view of the DDS graph so CLI queries return instantly rather than waiting for DDS discovery on every invocation.

```bash
# Start the daemon manually (auto-started by most CLI tools if not running)
ros2 daemon start

# Stop the daemon (required when changing RMW or domain ID in the same shell)
ros2 daemon stop

# Check daemon status
ros2 daemon status
```

**Critical:** the daemon **inherits** `RMW_IMPLEMENTATION` and `ROS_DOMAIN_ID` from the shell that started it. If you change either variable in a new terminal and get stale or empty results from `ros2 node list`, restart the daemon:

```bash
ros2 daemon stop && ros2 daemon start
```

The daemon is intentionally invisible in normal operation — but it is the first thing to suspect when `ros2 node list` returns a node you just killed, or misses a node you just launched.

---

## Remapping at launch time

When a node publishes on the wrong namespace, fix it without editing source:

```bash
ros2 run turtlesim turtlesim_node \
  --ros-args -r /turtle1/cmd_vel:=/robot/cmd_vel

# Remap the node name itself
ros2 run turtlesim turtlesim_node \
  --ros-args -r __node:=my_turtlesim

# Remap namespace
ros2 run turtlesim turtlesim_node \
  --ros-args -r __ns:=/robot1

# Multiple remappings + a parameter file in one invocation
ros2 run my_pkg my_node --ros-args \
  -r __ns:=/robot1 \
  -r /cmd_vel:=/robot1/cmd_vel \
  --params-file robot1_params.yaml
```

*(Source: [docs.ros.org — Passing ROS arguments to nodes via the command-line, Jazzy](https://docs.ros.org/en/jazzy/How-To-Guides/Node-arguments.html))*

---

## Tracing for latency and performance profiling

When you need to go below `ros2 topic hz` and measure actual callback latency and scheduling jitter, `ros2_tracing` provides LTTng-based kernel + userspace instrumentation. It is built in to ROS 2 Iron and Jazzy on Linux — no extra compilation needed.

```bash
# Install tracing support (Jazzy, Ubuntu 24.04)
sudo apt install ros-jazzy-ros2trace ros-jazzy-tracetools-analysis lttng-tools

# Start a trace session — collects all ROS 2 tracepoints
# (rclcpp callback invocations, message publishing, timer firings)
ros2 trace --session-name my_trace start

# Run your system normally while the trace is active, then stop
ros2 trace --session-name my_trace stop

# Trace output goes to ~/lttng-traces/my_trace/
# Analyse with tracetools_analysis in a Jupyter notebook, or:
ros2 run tracetools_analysis trace_to_csv ~/lttng-traces/my_trace/ output.csv
```

**What tracing shows that `ros2 topic hz` does not:**
- Exact timestamp when each callback starts and ends (not just message arrival)
- Scheduler overhead between publish and callback invocation
- Which executor thread picks up which callback
- Timer jitter distribution (is your 100 Hz control loop really 100 Hz?)

Tracing only works on Linux (LTTng is Linux-only). It has negligible overhead when enabled but adds ~200 ns per tracepoint — suitable for characterising latency but not for tight real-time control loops.

*(Source: [ros2/ros2_tracing — jazzy branch](https://github.com/ros2/ros2_tracing/tree/jazzy); [How to use ros2_tracing — ROS 2 Rolling docs](https://docs.ros.org/en/rolling/Tutorials/Advanced/ROS2-Tracing-Trace-and-Analyze.html))*

---

## GUI visual debugging

For graph-level problems — wrong topic connections, missing edges, unexpected remappings — a visual tool finds the issue in seconds where CLI `node info` calls take minutes.

```bash
# Install rqt tools (Jazzy)
sudo apt install ros-jazzy-rqt ros-jazzy-rqt-common-plugins ros-jazzy-rqt-graph

# Full ROS 2 graph: nodes as circles, topics as arrows between them
rqt_graph

# Multi-topic live plot (velocity, error, PID output on one chart)
rqt_plot /odom/pose/pose/position/x /cmd_vel/linear/x

# Structured log viewer with filtering by level, logger name, node
rqt_console

# Launch rqt with all plugins in a dockable window
rqt
```

`rqt_graph` is the fastest way to confirm that two nodes are or are not connected — it makes QoS incompatibilities and namespace mismatches visually obvious. Use the **Hide** checkboxes (dead sinks, dead sources, tf, params) to unclutter the display.

---

## Common pitfalls

**1. Silent QoS mismatches.**
`ros2 topic list` shows publisher and subscriber, but no data arrives. The culprit is almost always QoS incompatibility: a `BEST_EFFORT` publisher paired with a `RELIABLE` subscriber, or `VOLATILE` durability vs `TRANSIENT_LOCAL`. Run `ros2 topic info -v /your_topic` and compare profiles. Durability mismatches are particularly insidious because the connection is listed as established, not as an error.

**2. Wrong `ROS_DOMAIN_ID`.**
Nodes on different domain IDs are completely invisible to each other. If `ros2 node list` returns nothing but you know nodes are running, check every terminal, every launch file, and every container for the same `ROS_DOMAIN_ID` (default `0`). `ros2 doctor` flags this explicitly.

**3. `ros2 topic hz` under-reports the actual publish rate.**
`ros2 topic hz` measures the *receiving* rate — network congestion, large message payloads, or a mismatched QoS reliability flag on the measurement subscription all cause it to read low. Cross-check with `ros2 topic bw` and use `ros2 topic delay` to distinguish a slow publisher from a lossy transport path.

**4. `ros2 node list` returns a stale node after crash.**
The ROS 2 daemon caches node discovery. If a node crashes abruptly, it can persist in `node list` until the daemon's lease expires (seconds to tens of seconds). `ros2 node info /crashed_node` will return empty publishers/subscribers, confirming the node is gone despite appearing in the list.

**5. `ros2 param load` silently skips read-only parameters.**
Read-only parameters cannot be changed at runtime. `ros2 param load` prints a warning but continues — the read-only params keep their old values. To apply read-only params, pass the YAML file at node startup with `--ros-args --params-file`.

**6. Calling `ros2 lifecycle set` while the lifecycle manager is active.**
The lifecycle manager sends transitions on a schedule. Manually calling `ros2 lifecycle set` on a managed node at the same time causes a race condition that leaves the node in a transition state the manager did not expect. Use `ros2 lifecycle get` to monitor state; call `set` only when the lifecycle manager is not running.

**7. The daemon caches the wrong RMW or domain ID.**
The daemon inherits `RMW_IMPLEMENTATION` and `ROS_DOMAIN_ID` at start time. After changing either, `ros2 daemon stop && ros2 daemon start` is required or CLI tools will query the wrong scope and show an empty or partial graph.

**8. `ros2 multicast` succeeds but cross-host DDS discovery still fails.**
Multicast working at the IP layer does not guarantee DDS discovery succeeds. DDS uses multicast for SPDP participant announcements but then switches to unicast for SEDP endpoint exchange. A firewall that allows the multicast join but blocks UDP unicast on the DDS participant ports (7400 + domain_id * 2) will pass `ros2 multicast` but fail DDS discovery. Inspect with Wireshark (`filter: rtps`) to see which phase breaks.

---

## Further reading

- [Understanding ROS 2 Topics — ROS 2 Jazzy docs](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Topics/Understanding-ROS2-Topics.html) — topic list, echo, hz, bw, delay, pub with worked examples
- [Understanding ROS 2 Parameters — ROS 2 Jazzy docs](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Parameters/Understanding-ROS2-Parameters.html) — param list, get, set, dump, load
- [Using the ros2 param command-line tool — ROS 2 Jazzy how-to](https://docs.ros.org/en/jazzy/How-To-Guides/Using-ros2-param.html) — param describe, dump, load, startup file usage
- [Using ros2doctor to identify issues — ROS 2 Jazzy docs](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Getting-Started-With-Ros2doctor.html) — doctor report sections, common failure patterns
- [Logging and logger configuration — ROS 2 Jazzy docs](https://docs.ros.org/en/jazzy/Tutorials/Demos/Logging-and-logger-configuration.html) — per-logger level overrides, `--log-level` flag, named logger syntax, runtime reconfiguration service
- [Recording and playing back data — ROS 2 Jazzy docs](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Recording-And-Playing-Back-Data/Recording-And-Playing-Back-Data.html) — `ros2 bag record`, `play`, `info` with examples
- [Lifecycle node demo — ros2/demos (GitHub)](https://github.com/ros2/demos/blob/master/lifecycle/README.rst) — `ros2 lifecycle list/get/set` with the canonical demo node
- [Passing ROS arguments to nodes via the command-line — ROS 2 Jazzy how-to](https://docs.ros.org/en/jazzy/How-To-Guides/Node-arguments.html) — remapping, parameter files, log-level, enclave, all `--ros-args` options
- [Composing multiple nodes in a single process — ROS 2 Jazzy docs](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Composition.html) — `ros2 component list/load/unload`, container types
- [ros2multicast — ros2cli, jazzy (GitHub)](https://github.com/ros2/ros2cli/tree/master/ros2multicast) — `send`/`receive` verbs, multicast group and port
- [How to use ros2_tracing — ROS 2 Rolling docs](https://docs.ros.org/en/rolling/Tutorials/Advanced/ROS2-Tracing-Trace-and-Analyze.html) — LTTng session setup, trace start/stop, tracetools_analysis
- [ROS2 Networking Workshop — ROSCon 2024, Clearpath (GitHub)](https://github.com/clearpathrobotics/roscon2024-workshop-demystifying-ros2-networking/blob/main/exercises/2_daemon.md) — daemon behaviour, domain ID isolation, multicast vs unicast discovery
- [ros2cli repository — jazzy branch (GitHub)](https://github.com/ros2/ros2cli/tree/jazzy) — source for all CLI verbs; check here for exact flag names when the docs lag

---

*2026-11-28 | ROS2 version: Jazzy / Humble*
