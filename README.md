# Trayecto

**History-aware filtering and tracking of dynamic obstacles in 2D LiDAR scans, for ROS 2.**

A robot often mistakes a person who stops walking for a wall. Trayecto (Spanish
for *path traveled*) remembers what has moved. It splits every laser scan into the
permanent structure and the people and objects that move, including those that
have only paused, and tracks each of them with its own identity, position,
speed and direction.

![Four people meet, stand together and part. Each keeps the same identity.](docs/images/demo.gif)

*Simulated demo in RViz. Gray: static scan. Colored: tracked people; those
marked "paused" stay out of the static scan.*

It needs a 2D laser scan, the robot pose in TF, and a CPU. No GPU, no training
data, no map.

```
               ┌─► static scan  ──► SLAM, localization, global costmap
scan ─► Trayecto ─► dynamic scan ──► local costmap
               └─► tracks       ──► planner, behavior, logging
```

## Mechanisms

| Mechanism | What it does |
|---|---|
| Motion memory | Something that has moved from one place to another is remembered as an object that can move, also while it stands still. |
| Evidence-based release | Every object must show a certain amount of stillness before it becomes static. Travel and small movements of a standing person raise this amount, stillness lowers it. New walls are accepted in a fraction of a second. |
| Identity keeping | Returns are assigned to the people who are already known before new ones are created, so people who cross or stand together keep separate identities and memories. |
| Pose-error guard | One small motion of the robot that explains the change of the whole scan is an error of the pose, not a moving wall. Drift, jumps, late and missing poses are compensated. |

The algorithm is a C++17 library without any ROS dependency (`trayecto_core`);
the node only connects it to ROS. [docs/ALGORITHM.md](docs/ALGORITHM.md)
explains it step by step.

## Packages

| Package | Content |
|---|---|
| `trayecto` | the core library, the node, its configuration and launch file |
| `trayecto_msgs` | tracks, scan labels and statistics |
| `trayecto_benchmark` | simulator with ground truth, experiments, figures, and a demo that needs no robot |

## Requirements

- ROS 2 Humble (other distributions untested)
- Eigen 3
- a `sensor_msgs/LaserScan` and the transform `odom -> laser` in TF

## Installation

```bash
cd ~/ros2_ws/src
unzip trayecto-ros2.zip          # or git clone
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to trayecto_benchmark
source install/setup.bash
```

## Usage

Without a robot:

```bash
ros2 launch trayecto_benchmark demo.launch.py
ros2 launch trayecto_benchmark demo.launch.py scenario:=tour     # or cart, crowd:10, jump:0.5, ...
```

On your robot:

```bash
ros2 launch trayecto trayecto.launch.py params_file:=/path/to/your.yaml
# in simulation, add: use_sim_time:=true      to look at it, add: rviz:=true
```

Then point SLAM to `/static_scan` and the local costmap to both scans.
[docs/INTEGRATION.md](docs/INTEGRATION.md) has the settings for SLAM Toolbox,
AMCL and Nav2, for 3D LiDARs on legged robots, and for use without ROS.

> Keep the raw scan as the input of safety functions such as an emergency stop.

## Configuration

Every setting is a ROS 2 parameter, documented line by line in
[`trayecto/config/trayecto.yaml`](trayecto/config/trayecto.yaml). Section 1 of that file
is robot-specific and must be reviewed for a new robot: topics, frames, the
range in which the robot sees itself, and its highest speed. Section 2 holds the
six settings that change the behavior. The rest are details whose defaults were
used, unchanged, for all results below, with 360 to 1440 rays per scan.

[`trayecto/config/call_m.yaml`](trayecto/config/call_m.yaml) is an example for the
CALL-M mobile manipulator and lists only what differs.

## Interface

| Topic | Type | Direction | Content |
|---|---|---|---|
| `scan` | `sensor_msgs/LaserScan` | in | the laser scan |
| `static_scan` | `sensor_msgs/LaserScan` | out | permanent structure only |
| `dynamic_scan` | `sensor_msgs/LaserScan` | out | moving and paused objects, and returns not proven yet |
| `trayecto/tracks` | `trayecto_msgs/TrackArray` | out | identity, state, position, velocity, size and uncertainty of each object |
| `trayecto/labels` | `trayecto_msgs/ScanLabels` | out | label and object of every single return |
| `trayecto/stats` | `trayecto_msgs/FilterStats` | out | state of the pose guard, returns per label, processing time |
| `detected_topic` (off by default) | `std_msgs/Bool` | out | whether anything is moving or paused |
| `trayecto/markers` | `visualization_msgs/MarkerArray` | out | objects for RViz |

| Service | Type | Effect |
|---|---|---|
| `trayecto/reset` | `std_srvs/Trigger` | clears the memory |

## Results in simulation

Ten runs per condition with default parameters. *Node 2* is the earlier Python
filter (v3.4.9) on the same scans. *Timeout* is Trayecto with one fixed release
time instead of evidence. The complete tables are in
[docs/RESULTS.md](docs/RESULTS.md).

| Situation | Measure | Node 2 | 60 s timeout | Trayecto |
|---|---|---|---|---|
| Person stops for 10 s | returns leaked while standing | 83.7 % | 0 % | 0 % |
| Person stops for 120 s | returns leaked while standing | 98.5 % | 49.1 % | 4.9 % |
| Cart left behind | time until it is static | 1.7 s | 61.7 s | 61.7 s |
| Two people stand 0.5 m apart | identities kept | 0 % | – | 100 % |
| Pose drifts by 5 cm/s | walls labeled dynamic | 16.5 % | – | below 0.01 % |
| Exploring an empty building | walls labeled dynamic | 0.46 % | – | below 0.01 % |
| Exploring an empty building | delay until a new wall is static | 0.30 s | – | 0.67 s |
| 20 people, 1440 rays | processing time per scan, mean | 9.6 ms | – | 1.0 ms |

![Leak of a standing person against the duration of the pause](docs/images/pauses.png)

These numbers come from a simulator written for this project. They show that
the mechanisms do what they should, and how the variants compare under equal
conditions; they do not replace experiments with real people. The gap between
Trayecto and the 60 s timeout depends on how often standing people move
noticeably at the height of the LiDAR. The simulator takes the intervals from a
published study, but the size of the movements is an assumption.

## Tests

```bash
colcon test --packages-select trayecto trayecto_benchmark
colcon test-result --verbose
```

They cover each module, the claims above on short runs, malformed scans, and
the node with real topics, TF, parameters and services.

## Status

Developed and tested in simulation under ROS 2 Humble. Not yet evaluated on a
robot. Known limits are listed at the end of
[docs/ALGORITHM.md](docs/ALGORITHM.md#8-known-limits), among them:

- in dense crowds (20 people within a few meters) nobody leaks into the static
  scan, but identities are exchanged often;
- a person who already stands there when the filter starts is structure until
  they walk;
- with noisy sensors (3 cm), 2 to 3 of 10 abandoned carts took longer than the
  expected minute to become static.

## Citation

A paper on this framework is in preparation. Until then, please cite this
repository.

## License

MIT. See [LICENSE](LICENSE).
