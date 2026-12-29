# Experiments

`trayecto_benchmark` contains a simulator with ground truth, the scenarios, the
metrics and the scripts for the evaluation. Everything is deterministic: a
scenario and a seed always give the same scans.

```bash
ros2 run trayecto_benchmark run_experiments.py --out results --seeds 10
ros2 run trayecto_benchmark plot_results.py results/results.csv --out figures
```

`--only pauses,pose` runs a part, and `--node2 path/to/filter.py` adds the
earlier Python filter on exactly the same scans.

## What is covered here, and what is not

| Planned experiment | In this package |
|---|---|
| 1. Stop and go | `pauses`: pauses of 1 to 300 s |
| 2. Release trade-off | `release`: an abandoned cart against a person who stands |
| 3. Several people | `people`, `crowds` |
| 4. Pose errors | `pose` |
| 5. SLAM quality | not here: needs a SLAM system and rosbags |
| 6. Navigation | not here: needs a navigation stack in Gazebo, Isaac Sim or on a robot |
| 7. Computation | `timing`: 360 to 1440 rays, 0 to 20 people, on the machine it runs on |
| 8. Ablation and sensitivity | `ablation`, `lidar` |
| 9. Existing methods | the earlier filter through `run_node2.py`, fixed timeouts through `fixed_S`; others through the file format below |
| 10. Real robot | `record_outputs.py` records tracks and timing on a robot or from a rosbag |

The simulator is a tool for finding errors and comparing variants under equal
conditions. It does not replace experiments with real people.

## Methods

| Name | Meaning |
|---|---|
| `raw` | no filter: every return is static |
| `node2` | the earlier Python filter, v3.4.9, with its default parameters |
| `fixed_S` | tracking and memory as in Trayecto, but one release timeout of S seconds for everything |
| `ours`, `ours_S` | Trayecto with default parameters, or with `full_proof_s` = S |
| `no_memory` | without motion memory |
| `no_release` | without evidence-based release (one timeout, `full_proof_s`) |
| `no_life` | without signs of life |
| `no_guard` | without pose-error guard |
| `no_split` | without separation of people who touch each other |

`node2` receives every pose in time and no occupancy grid, so its optional map
evidence is not used. It runs in Python; its processing time says as much about
the language as about the algorithm.

## Scenarios

| Name | Situation |
|---|---|
| `stop:S` | one person walks in, stands for S seconds and leaves in another direction |
| `stop_rigid:S`, `stop_moving_robot:S` | the same without any small movement; the same with a robot that drives |
| `standing_start` | a person already stands there when the filter starts |
| `cart`, `cart_moving_robot` | a cart is pushed in and left for good |
| `crossing:M` | two people pass each other at M meters |
| `together:M` | two people meet, stand M meters apart for 5 s and part |
| `side_by_side:M` | two people walk next to each other |
| `occlusion` | one person walks behind another |
| `groups` | four people who meet, stand and part in changing pairs |
| `tour`, `tour_empty` | the robot explores a building, with and without people |
| `corridor:M` | a smooth corridor with jumps of the pose of M meters |
| `drift:V`, `jump:M`, `delay:N`, `missing:P` | errors of the robot pose: drift of V m/s, jumps of M meters every 7 s, poses N scans old, a share P of poses missing |
| `crowd:N` | N people walk and stop at random |

**Simulated sensor.** 1440 rays, 12 m, 10 Hz, 1 cm of Gaussian range noise and
0.5 % of missing returns unless stated otherwise (`--rays`, `--noise`).

**Simulated people.** A torso (two overlapping circles) or two walking legs,
according to the seed. People who stand sway continuously, fidget, and shift
their weight. The intervals of fidgets (59 s and 49 s along the two axes) and
shifts (316 s and 199 s, about 20 mm) follow Duarte and Zatsiorsky, "Patterns
of center of pressure migration during prolonged unconstrained standing",
*Motor Control* 3(1), 1999. **The size of a fidget (3 cm) and of the sway (3 mm)
at the height of the LiDAR are assumptions.** The advantage of evidence-based
release over a fixed timeout depends on them, so this is the first thing to
measure with real people.

## Metrics

| Metric | Meaning |
|---|---|
| `leak_moving_pct`, `leak_paused_pct`, `leak_pct` | share of the returns on people that end up in the static scan: while they move, while they stand, both |
| `state_accuracy_pct` | share of these returns with the right label, moving or paused, judged 0.7 s after a change |
| `structure_as_dynamic_pct` | share of the returns on structure labeled moving or paused |
| `structure_pending_pct` | share of the returns on structure still withheld |
| `wall_delay_mean_s`, `wall_delay_p95_s` | time from the first return on a newly seen surface until it is in the static scan |
| `release_s:1` | time from the last movement of the abandoned cart until it is in the static scan |
| `mota_pct`, `idf1_pct`, `id_switches` | standard tracking metrics, with a match within 0.5 m |
| `identity_kept_pct` | share of people with one identity from beginning to end, used by nobody else |
| `velocity_rmse_mps`, `direction_error_deg` | error of the velocity vector while walking |
| `time_to_zero_s` | time after a stop until the estimated speed stays below 0.1 m/s |
| `time_mean_ms`, `time_p99_ms`, `time_max_ms` | processing time per scan |

A person counts from the moment the sensor has seen them move for half a
second, because nobody can know that a person who already stood there has moved
before. Somebody who is out of sight for more than 30 s counts as a new person.

In `leak_paused_pct` for `cart`, the cart counts as an object that stands: a
method that releases it as intended has a leak there. Read it together with
`release_s:1`.

## Adding a method

```bash
trayecto_bench dump  --scenario stop:10 --seed 1 --out scans.bin
your_method scans.bin output.bin
trayecto_bench score --scenario stop:10 --seed 1 --method name --in output.bin
```

Both files are little-endian without padding. `run_node2.py` is an example.

`scans.bin`: int32 number of scans, int32 number of rays, then as float64 the
first angle, the angle step, the smallest and the largest range. For each scan:
float64 stamp, has_pose (0 or 1), x, y, yaw; float32 ranges, one per ray.

`output.bin`, for each scan: float64 processing time in ms; uint8 label for each
ray (0 none, 1 static, 2 moving, 3 paused, 4 withheld); int32 number of tracks.
For each track: int32 identity, state (1 moving, 2 paused, 3 settled), occluded
(0 or 1); float64 x, y, vx, vy in the frame of the given pose.

## On a robot or with a rosbag

```bash
ros2 launch trayecto trayecto.launch.py use_sim_time:=true params_file:=my_robot.yaml
ros2 run trayecto_benchmark record_outputs.py --ros-args -p folder:=run_01
ros2 bag play my_recording --clock
```

`stats.csv` holds the processing time and the state of the pose guard for every
scan, `tracks.csv` every object in every scan.
