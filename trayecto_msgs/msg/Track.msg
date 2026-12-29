# One tracked object.

uint8 MOVING=1    # moving now
uint8 PAUSED=2    # has moved before and is still now
uint8 SETTLED=3   # has been still for long enough to be part of the static scan

uint32 id                 # constant for the life of the object
uint8 state
bool occluded             # not seen in this scan; the position is predicted

geometry_msgs/Point position      # [m] in the frame of the header
geometry_msgs/Vector3 velocity    # [m/s] in the frame of the header
float32 speed                     # [m/s]
float32 heading                   # [rad] direction of motion; NaN while still
float32 position_stddev           # [m] per axis
float32 velocity_stddev           # [m/s] per axis

float32 size              # [m] largest visible extent
float32 age               # [s] since the object was first seen
float32 time_in_state     # [s]
float32 proof_required    # [s] stillness still needed before it becomes static
uint32 points             # laser returns on the object in this scan
