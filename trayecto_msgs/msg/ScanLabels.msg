# Label of every return of one scan. The header equals that of the scan, and
# both arrays have one entry per ray, in the order of its ranges.

uint8 NONE=0      # no valid return
uint8 STATIC=1    # permanent structure
uint8 MOVING=2    # on an object that is moving
uint8 PAUSED=3    # on an object that has moved before and is still now
uint8 PENDING=4   # not proven yet; not part of the static scan

std_msgs/Header header
uint8[] labels
uint32[] track_ids    # 0 = no tracked object
