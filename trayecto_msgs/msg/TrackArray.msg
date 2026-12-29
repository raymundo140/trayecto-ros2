# All tracked objects after one scan.
#
# The frame is the fixed frame of the filter, or the frame of the sensor as long
# as no robot pose has been received.
std_msgs/Header header
Track[] tracks
