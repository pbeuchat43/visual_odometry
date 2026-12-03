# SDK stereo-pair event outcome. Consumers must opt in to this timing reference.
uint16 schema_version 1
string ZED_IMAGE=zed_sdk_image
std_msgs/Header header
rgbd_camera_interfaces/CaptureReference capture
string calibration_id
string configuration_id
string estimator_generation
string child_frame_id
string mode
string timing_reference
int64 sdk_image_ns
int64 sdk_pose_ns
int64 published_ns
int64 valid_until_ns
# capture, or input_timeout referencing the last admitted capture once.
string event
# visual, visual_inertial, inertial_only, lost, stale
string quality
string reason
string pose_state
string odometry_state
string fusion_state
uint64 association_epoch
bool anchor
bool pose_available
geometry_msgs/Pose pose
