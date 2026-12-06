# Velocity Inspector for RViz

A small RViz panel for checking a robot's velocity commands.
Choose the **final base velocity topic** and click **Monitor**.

The panel shows current linear X/Y and angular Z velocity, message rate, age and
publisher. Everything else stays out of the way:

- **Details…** opens the automatically discovered upstream pipeline and live plot.
- **Settings…** adds an optional odometry topic for a raw measured-velocity overlay.

Popups can stay open while you use RViz. Closing them leaves monitoring running.
Endpoints and connection state are saved with your RViz configuration.

## Build and use

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
rosdep install --from-paths src/ros2_velocity_inspector --ignore-src -r -y
colcon build --symlink-install --packages-select ros2_velocity_inspector
colcon test --packages-select ros2_velocity_inspector
colcon test-result --verbose
source install/setup.bash
rviz2
```

In RViz, choose **Panels → Add New Panel → VelocityInspector** under
`ros2_velocity_inspector`. Select or type the topic that drives the robot base.
The robot can start later; the panel waits for messages automatically.

If RViz cannot find `velocity_panel`, check `ros2 pkg prefix ros2_velocity_inspector`.
It must select the current workspace's `install/ros2_velocity_inspector`, rather than
an obsolete overlay. Start with a clean terminal and source `install/setup.bash`.
When upgrading from the old nested package layout, use `--cmake-clean-cache` once.

## Try it

```bash
ros2 launch ros2_velocity_inspector demo.launch.py
```

This opens RViz with the panel already monitoring an isolated synthetic
source → filter → base/odometry pipeline under `/velocity_inspector_demo/`.
Use `rviz:=false` to run only the synthetic nodes.

```bash
ros2 param set /velocity_inspector_demo/filter gain 0.5
ros2 param set /velocity_inspector_demo/filter suppress true
ros2 param set /velocity_inspector_demo/source active false
```

Those controls belong only to the demo. The inspector itself never publishes
velocity commands, changes robot parameters or sends goals.

## What the details mean

Discovery follows Twist and TwistStamped publishers backwards from the selected
input, including custom filters, branches and mixed message types. No Nav2 or mux
adapter is needed. Cycles and duplicate node names are handled explicitly.

Internal processing links are inferred. Seeing a message does not prove that a node
received or executed it. Publisher identity uses middleware GIDs where available;
unknown identity stays unknown. Odometry is plotted as raw values in its child frame,
without frame transforms or tracking diagnoses.

Discovery refreshes every second; the display refreshes at 10 Hz. Freeze details
pauses only the popup. Histories are bounded to 30 seconds or 2048 samples per stream.
Monitoring uses best-effort, volatile QoS, a five-second receive window and a
0.5-second stale threshold.

The plugin automatically matches the **installed RViz Qt major**. Jazzy is available
for local testing; Lyrical and Rolling remain CI targets until verified. See
[compatibility notes](docs/compatibility.md).

One package contains the Qt-free monitor, small panel, two popups and demo.
Keep additions driven by actual debugging needs; no profile manager, adapter
framework or separate standalone application is required.

Apache License 2.0. See [LICENSE](LICENSE) and [CONTRIBUTING.md](CONTRIBUTING.md).
