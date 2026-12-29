# What the filter did with one scan.

uint8 GUARD_IDLE=0         # disabled, or nothing to align to yet
uint8 GUARD_CONSISTENT=1   # the robot pose agrees with the remembered structure
uint8 GUARD_CORRECTED=2    # the robot pose was wrong and has been compensated
uint8 GUARD_DISTRUSTED=3   # no pose explains the scan; the memory is frozen

std_msgs/Header header
uint64 scans
bool warming_up            # the static scan is not published yet
bool has_pose              # a robot pose was available for this scan

uint8 guard_state
float32 guard_shift_m      # correction applied to this scan
float32 guard_shift_rad
uint32 guard_corrections   # scans corrected so far
uint32 memory_resets       # times the memory had to be rebuilt

uint32 returns_static
uint32 returns_moving
uint32 returns_paused
uint32 returns_pending
uint32 active_tracks

float32 time_total_ms      # processing time of this scan
float32 time_guard_ms
float32 time_tracking_ms
float32 time_memory_ms
