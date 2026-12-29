# How Trayecto works

This document describes the algorithm as it is implemented, module by module.
Names in `code` are parameters of [`trayecto.yaml`](../trayecto/config/trayecto.yaml).

```
scan ──► pose guard ──► evidence memory ──► tracker ──► labels, tracks
pose ──►     ▲              ▲   │              │
             └──────────────┴───┘◄─────────────┘
                structure      release of settled objects
```

| Module | Files | Question it answers |
|---|---|---|
| Pose guard | `pose_guard` | Where is the robot, according to the pose *and* the walls? |
| Evidence memory | `evidence_grid` | Did this return arrive in empty space, or has it been revealed? |
| Clustering | `cluster` | Which returns belong together, and are their ends visible? |
| Tracker | `tracker`, `assignment` | Which returns belong to which known object? |
| Motion model | `motion_model` | How fast is it moving, or is it standing? |
| Motion memory | `motion_memory` | How much stillness must it show before it is structure? |

`filter` connects them. Nothing in these files depends on ROS.

## 1. The central idea

A single scan cannot tell a person who stands still from a pillar. Their
history can. Trayecto therefore never asks "is this moving now?" but "has this
moved, and how much evidence is there that it will not move again?".

Every object carries a **proof requirement** B, in seconds: the stillness it
still has to show before it is accepted as permanent structure.

| What is observed | Effect on B |
|---|---|
| It arrives in space that was known to be empty | B = `arrival_proof_s` |
| It has moved from one place to another | grows with the distance, to `full_proof_s` after `full_proof_distance_m` |
| It walks again after a pause | B = `full_proof_s` |
| It shifts by `micro_motion_m` or more while it is paused (a sign of life) | B grows by `full_proof_s`, up to `max_proof_s` |
| It stands still for a time dt | B shrinks by dt, or by dt/2 while the robot moves too much to notice a small shift |
| It is hidden | B does not change |

When B reaches zero the object is **released**: its returns become part of the
static scan. It keeps its identity as a *settled* object, and is recognized if
it moves again.

### Why this is more than a longer timeout

Suppose that people who stand make a noticeable small movement at a rate λ, and
that an abandoned object almost never seems to (false alarms at a rate α much
lower than λ). The log-odds that the object is a person then change as follows:

- while nothing is noticed for a time dt, they fall by about λ·dt;
- at each noticed movement, they rise by ln(λ/α).

Dividing by λ gives a quantity in seconds that falls by one second per second
of stillness and jumps up by ln(λ/α)/λ at each sign of life. This is B, and
`full_proof_s` plays the role of the jump. A fixed timeout is the special case
that ignores the second line, so it must treat a person who has stood for a
minute and a cart that has stood for a minute in the same way.

## 2. Evidence memory

A grid of `resolution_m` cells that follows the robot. Each cell stores how
long it has been observed free, how long occupied, when it was last seen free,
and the mean position of its structure. Storage is a fixed array addressed
modulo its size, and each entry records which cell it holds, so the robot can
drive without limit while memory use stays constant.

The place of each return is classified as:

- **structure**, or **near structure** (within one cell of its mean position);
- **free**: seen empty for `free_confirm_s` within the last `free_horizon_s`,
  together with at least 6 of its 8 neighbors. The neighborhood matters: rays
  that graze a wall not seen yet cross the cells next to it, and the unobserved
  cells on the far side give the wall away;
- **unknown** otherwise.

A return in free space has **arrived**: something is where nothing was. A
return in unknown space has been **revealed**: most likely the robot has
turned a corner. Revealed returns are *pending*, kept out of the static scan,
until they have been observed for `structure_admit_s` (long surfaces),
`compact_admit_s` (person-sized) or `stray_admit_s` (unexplained).

Time, not the number of scans, is what counts, so the behavior is the same at
10 and at 40 Hz.

Rays erase structure that they cross, more slowly than hits confirm it. Cells
within `free_margin_m` of a return, and structure seen in the last
`structure_hold_s`, are protected, so that thin and dark objects survive.

## 3. Pose guard

If localization slips by 20 cm, every wall seems to move. The guard uses the
difference between the two cases: *one* rigid motion explains the change of the
whole scan when the pose is wrong, but not when a person walks.

1. Up to a few hundred returns are sampled and a local line direction is
   estimated for each. Returns on known moving objects are left out.
2. The scan is aligned with the remembered structure by robust point-to-line
   Gauss-Newton steps, starting from the input pose, with a prior that keeps it
   there unless the walls say otherwise. Where they say nothing, as along a
   smooth corridor, the input pose decides.
3. If the input pose jumps, or does not fit, a second alignment starts from the
   previous motion, and the better explanation is taken.
4. The share of returns that would lie in free space measures how well the
   result fits. If nothing fits, the scan is *distrusted*: it is labeled but
   does not change the memory. After `guard_timeout_s` the memory restarts.

The memory lives in its own frame. The transform to the frame of the input pose
is updated with every scan, and the tracks are published in the latter.

## 4. From returns to objects

**Clustering.** Neighboring returns are joined if their distance fits the ray
spacing at their range. For each cluster the filter records its width, the
share of returns that have arrived, and what lies at its two ends: open space,
something in front (so that part of the object may be hidden), or a surface it
touches.

**Claims.** Each known object claims the returns that lie within 15 cm of its
shape in the previous scan, moved to its predicted position. This is done
before clusters are assigned, and solves the case in which two people form one
surface: when a cluster is wide enough for two and is claimed by both, each
return goes to the closer previous shape. Two people who stand shoulder to
shoulder keep separate returns, identities and memories.

**Assignment.** Clusters without a clear claim are matched to the remaining
objects by the Hungarian algorithm on predicted distance. A narrow cluster next
to a tracked person is their second leg. Two objects that appeared next to each
other and stay together, one of which only ever showed a single leg, are joined.

**Parting.** If surfaces that belong to one object move too far apart, it was
two people. The part closest to the prediction keeps the identity; the rest
becomes a new object that *inherits the memory*, so that nobody becomes static
because of a mistake of the tracker. Nobody vanishes either: if the place of an
object is empty and a new one has just appeared next to it, the identity is
handed over.

## 5. Has it moved?

The visible part of a wall also shifts when a robot drives past it. A
displacement of the center is therefore not a proof. An object has moved if it
is at least `prove_distance_m` from where it was first seen, and

- the place where it was first seen is now observed **empty**, or
- the place where it is now was **seen through** when it was first seen (this
  proves the motion of someone who walks straight towards the robot).

Until then the object has no identity and no credit beyond `arrival_proof_s`.
If an object reappears in unobserved space after being hidden for more than a
second, it has to pass the test again: it may be a piece of wall.

## 6. Moving, paused, settled

A Kalman filter with two hypotheses (constant velocity, and standing still)
estimates position and velocity. The second hypothesis lets the speed drop to
zero within a few scans when somebody stops, without making the estimate
sluggish while they walk.

| State | Enters when |
|---|---|
| `MOVING` | speed above `moving_speed_mps` |
| `PAUSED` | speed below `paused_speed_mps` for `pause_confirm_s` |
| `SETTLED` | its proof requirement B has reached zero |

If one side of an object is hidden, its center is measured from the visible
edge and its known width. An object that is not seen is deleted after half a
second if its place is visibly empty, after `occlusion_memory_s` if it was
moving and is hidden, and after at most `paused_occlusion_memory_s` if it was
paused and is hidden.

**Signs of life.** While an object is paused, its outline is compared with the
one it had when it was first seen from the same viewpoint. Along the line of
sight the shift is the median over its returns; across it, the object has moved
only if both of its edges have. Returns that come and go at an edge therefore
do not count. The shift is averaged over 0.3 s, and is a sign of life if it
exceeds `micro_motion_m`, what the ray spacing at that range can resolve, and
six times its own measured noise. The last two terms adapt to the sensor
without tuning.

## 7. What the outputs contain

| Label | Static scan | Dynamic scan |
|---|---|---|
| `STATIC` | yes | no |
| `MOVING`, `PAUSED` | no | yes |
| `PENDING` | no | yes (`pending_in_dynamic_scan`) |

With the default settings every return is in exactly one of the two scans:
SLAM never sees a doubtful return, and navigation never misses one.

## 8. Known limits

- Somebody who already stands there when the filter starts is structure until
  they move, and part of their returns stays static for up to a second after
  they start to walk.
- Somebody who walks out of range, or stays hidden for longer than the memory
  lasts, and is found standing in a place the robot has not seen for
  `free_horizon_s` is a new, unknown surface.
- People closer than about half a meter who are hidden from each other while
  they cross may exchange identities. Their returns stay dynamic all the same.
- An object larger than `max_object_size_m` (a car, a forklift with its load)
  is treated as structure once it stops.
- Signs of life need a visible movement. A LiDAR at ankle height sees feet, and
  those move less than the upper body.
