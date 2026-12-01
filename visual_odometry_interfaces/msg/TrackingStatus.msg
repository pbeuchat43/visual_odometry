# Emitted by the instrumented Isaac ROS wrapper immediately after Track.
# Stamp is the later stereo exposure in ROS time. No DDS join to a visual marker.
std_msgs/Header header
uint8 vo_state
uint8 GRAVITY_UNKNOWN=0
uint8 GRAVITY_UNAVAILABLE=1
uint8 GRAVITY_AVAILABLE=2
uint8 gravity_state
# First successful Track after tracker creation or loss. Zero on loss.
int64 tracking_start_stamp_ns
# First successful VIO capture reporting gravity in this native tracking epoch.
# Zero until established. Repeated even if the original DDS result was lost.
int64 first_gravity_stamp_ns
