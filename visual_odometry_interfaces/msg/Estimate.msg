uint16 schema_version 2
# Authoritative atomic association. Never join ordinary Odometry to latest Status.
nav_msgs/Odometry odometry
rgbd_camera_interfaces/StereoCapture capture
string estimator_generation
uint64 association_epoch
uint64 sequence
string configuration_id
string mode
int64 published_ns
# The pinned upstream success flag is neither calibrated confidence nor a
# discriminator of visual support during inertial continuation.
bool visual_support_known false
bool covariance_known false
# Native GetLastGravity result at this capture. UNKNOWN includes a stock backend.
uint8 GRAVITY_UNKNOWN=0
uint8 GRAVITY_UNAVAILABLE=1
uint8 GRAVITY_AVAILABLE=2
uint8 gravity_state
# ROS exposure stamps. Zero indicates no established native origin.
int64 tracking_start_stamp_ns
int64 first_gravity_stamp_ns
# Complete left camera capture identity for first_gravity_stamp_ns, if joined.
bool first_gravity_capture_known
rgbd_camera_interfaces/CaptureReference first_gravity_capture
