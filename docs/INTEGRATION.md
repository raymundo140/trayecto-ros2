# Using Trayecto with SLAM and navigation

Trayecto sits between the LiDAR driver and everything that reads the scan:

```
               ┌─► /static_scan     ──► SLAM, localization, global costmap
/scan ─► Trayecto ─► /dynamic_scan   ──► local costmap
               └─► /trayecto/tracks ──► planner, behavior, logging
```

Both output scans have the header and the rays of the input, so any node that
reads a `LaserScan` can read them.

## SLAM and localization

Point them to the static scan. No other change is needed.

```yaml
# SLAM Toolbox                      # AMCL
slam_toolbox:                       amcl:
  ros__parameters:                    ros__parameters:
    scan_topic: /static_scan            scan_topic: /static_scan
```

The first static scan is published after `warmup_s`, so that people who walk
past while the system starts do not enter the map.

Keep `fixed_frame: odom`. With `map`, the corrections of the SLAM system would
return to the filter as jumps of the robot pose. The pose guard can compensate
them, but there is no reason to create them.

## Nav2

People should affect the local plan, not the global one. Use the static scan
in the global costmap, and both scans in the local one:

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      obstacle_layer:
        plugin: nav2_costmap_2d::ObstacleLayer
        observation_sources: structure people
        structure:
          topic: /static_scan
          data_type: LaserScan
          marking: true
          clearing: true      # rays that reach the walls also clear old traces of people
        people:
          topic: /dynamic_scan
          data_type: LaserScan
          marking: true
          clearing: true
```

Together the two scans hold every return of the original, so nothing is hidden
from the local planner. Do not use the static scan alone there: it leaves
people out on purpose.

Before trusting it on a real robot, keep the raw scan as input of the safety
functions (emergency stop, collision monitor). A filter must never stand
between a sensor and a safety function.

## Reading the tracks

```python
from trayecto_msgs.msg import Track, TrackArray

def on_tracks(msg: TrackArray):
    for t in msg.tracks:
        if t.state == Track.MOVING:
            print(t.id, t.position.x, t.position.y, t.speed, t.heading)
```

The frame is `msg.header.frame_id`, normally `odom`. `SETTLED` objects are part
of the static scan and are listed only so that their identity is known.

## 3D LiDARs and legged robots

Flatten the cloud into a scan with `pointcloud_to_laserscan`. On a robot that
pitches and rolls, use a target frame that stays level, so that the slice does
not cut the floor:

```yaml
pointcloud_to_laserscan:
  ros__parameters:
    target_frame: base_footprint     # level frame below the body
    min_height: 0.20                 # above steps and the legs of the robot
    max_height: 1.20
    angle_increment: 0.0044          # 1440 rays
    range_max: 12.0
    use_inf: true
```

Set `min_range_m` in `trayecto.yaml` if the legs appear in the scan. The filter
warns if the scan plane is tilted by more than 10 degrees.

## Several LiDARs

Merge their scans first, or run one instance per sensor with its own namespace
(`namespace:=front`). Identities are not shared between instances.

## In one process with other nodes

`trayecto::ros::FilterNode` is a component. Loaded into the container of the
driver with intra-process communication, it receives the scans without copies:

```python
ComposableNode(
    package='trayecto', plugin='trayecto::ros::FilterNode', name='trayecto',
    parameters=[params_file],
    extra_arguments=[{'use_intra_process_comms': True}])
```

## Without ROS

`trayecto_core` is a plain C++17 library whose only dependency is Eigen:

```cpp
#include <trayecto/filter.hpp>

trayecto::Filter filter(trayecto::Config{});
trayecto::ScanView scan;            // points to your ranges, nothing is copied
scan.stamp = seconds;
scan.angle_min = -M_PI;
scan.angle_increment = 2.0 * M_PI / ranges.size();
scan.range_min = 0.1;
scan.range_max = 12.0;
scan.ranges = ranges.data();
scan.size = ranges.size();
const auto & result = filter.process(scan, trayecto::Pose2{x, y, yaw});
// result.labels[i], result.track_ids[i], result.tracks
```

## If something looks wrong

| What you see | Likely cause |
|---|---|
| Warning "No pose of ... for this scan" all the time | `fixed_frame` or the frame of the scan is not in TF, or `use_sim_time` differs between nodes |
| Edges of walls flicker in the dynamic scan | noisy sensor or vibration: raise `free_margin_m` to 0.35 |
| Something close to the robot is always dynamic | the robot sees itself: set `min_range_m` |
| Parked objects take too long to enter the map | lower `full_proof_s` |
| People who stand for long enter the map | raise `full_proof_s`; at ankle height, signs of life are rare |
| `guard_state` is often 3 (distrusted) | the scan plane is not horizontal, or `max_robot_speed_mps` is too low |

`ros2 topic echo /trayecto/stats` shows the state of the guard, the number of
returns per label and the processing time of every scan.
