# Odometry interface

The adapter/bringup version 0.2.0 requires camera interfaces 0.3.0 for clock
recovery status. The independent odometry interface package remains version
0.1.0; it needs neither NVIDIA binaries nor camera SDKs. Build all participants
against the same camera types.

The camera owns images, clocks and calibration. Standard mono8 image and
CameraInfo topics feed Isaac ROS Visual SLAM directly. The adapter receives only
small `StereoCapture`, camera `Status`, upstream Odometry and VisualSlamStatus.
It does not relay images or open a camera. Camera-internal TF is published by
the camera; deployment owns the measured robot mount.

The pinned upstream wrapper selects the maximum timestamp of the input image
set. With `min_num_images=2`, `override_publishing_stamp=false`, and a 1 ms stereo
matcher, it gives tracking odometry and status the later exposure midpoint.
See the [pinned timestamp selection](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_visual_slam/blob/v4.6-0/isaac_ros_visual_slam/src/impl/visual_slam_impl.cpp#L657-L676)
and [status publication](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_visual_slam/blob/v4.6-0/isaac_ros_visual_slam/src/impl/visual_slam_impl.cpp#L960-L973).
DDS delivery order across topics is unspecified. The adapter uses a bounded,
order-independent exact-stamp join of both source references, odometry and
same-stamp successful upstream status, requiring fresh camera inputs.

`~/estimate` is authoritative: odometry, the original stereo capture metadata,
estimator generation, association epoch, output sequence and configuration
identity are atomic. `~/odometry` is a convenience copy without generation
identity. Its stamp is acquisition time, never publication time. Unknown pose
and twist covariance are NaN; `covariance_known=false`. The adapter does not
produce calibrated uncertainty from an upstream default or zero covariance.

An association key comprises `(estimator_generation, association_epoch,
capture.left.source_id, capture.left.generation)`. Consumers clear pose history
and pending associations when it changes. Camera generation/calibration changes,
tracking failure, expired input/output, or a gap in accepted poses break
continuity. A supervised restart gives a new estimator generation. Pending work
is bounded to 32 joins with a 500 ms default expiry. Out-of-order older output
cannot overwrite newer estimates; stale/unmatched output is counted and omitted.

`~/status` emits every 200 ms and expires after 1 second in the host monotonic
clock. States are initializing, tracking, lost and error. Tracking means fresh,
matched input and upstream success. The upstream wrapper reports success when
its active tracker returns a pose; it supplies no independent visual-support
flag in VIO and no calibrated confidence. `visual_support_known=false` remains
explicit even while tracking. This interface alone does not qualify poses for
driving or calibrated cone compensation. Those require physical acceptance.

The upstream reset service emits no atomic reset marker and does not clear all
input synchronizers. Invoking it externally remains outside the continuity
contract. The odometry launch now owns a persistent supervisor that observes
camera timing generations. A camera clock recovery or generation change latches
the old adapter lost: it cannot accept a new generation using the old tracker.
The supervisor stops the estimator and adapter together, waits for their complete
process group to exit and for the camera streams to recover, then starts a new
pair with fresh subscriptions and a new estimator generation. The camera process
and its device session remain open. This works inside the existing native process
tree or Docker container; runtime ownership of that enclosing run is unchanged.

The supervisor forwards the adapter's status through the existing public topic
and reports initializing/lost during deliberate restarts. It does not relay images
or estimates. Unexpected child exits and duplicate/changing input publishers within
an estimator generation remain errors. ROS graph identity is not authentication.
Mapping/localization and upstream TF outputs are disabled.
Default poses use a correctly named camera-body frame. Enabling robot-frame TF
requires an approved measured mount and exactly one publisher for that edge.

The YAML preset records upstream VIO noise defaults: gyro density 0.000244
rad/(s·√Hz), gyro random walk 0.000019393 rad/(s²·√Hz), acceleration density
0.001862 m/(s²·√Hz), and acceleration random walk 0.003 m/(s³·√Hz), at a nominal
200 Hz calibration frequency. That frequency describes the noise model, not
measured sensor delivery. These are not device-specific calibration results.
[Pinned cuVSLAM units](https://github.com/nvidia-isaac/cuVSLAM/blob/33da60662b27c0c5b63e0597bd778066af2731ed/libs/cuvslam/cuvslam2.h#L204-L214).

## ZED GEN_3 pair-event outcomes (interfaces 0.2.0)

The host adapter publishes a reliable, volatile `~/outcome` for each admitted
camera sample. `timing_reference=zed_sdk_image` identifies the SDK stereo-pair
IMAGE event. Its ROS stamp is the raw event plus the fixed camera-session
Unix offset. Match the original RGB-D pixels using the entire CaptureReference
key. The UVC event may differ by up to 1,000 ns. A usable pose requires exact
raw SDK image/pose timestamp equality. Eye exposure midpoints and external IMU
sample identities remain unknown. The existing Isaac Estimate and stereo
contracts retain their schemas.

The pose maps the co-located camera body into its startup odometry frame in
metres. The adapter converts both SDK optical bases using the frozen mount.
It broadcasts no pose TF. The camera's internal inertial fusion is enabled
only for VIO. Raw tracking, odometry and fusion states travel with each outcome.

Use motion only for fresh `capture` outcomes with `pose_available`,
`quality=visual` or `visual_inertial` and matching timing policy. Check the
clock domain, validity deadline and generation. Start with an anchor. Form
increments only between successive sequence numbers in the same source,
camera and estimator generation, epoch, configuration and calibration. A
reader that misses a sample must anchor again. The inertial-only quality
carries a pose for explicitly degraded uses and ends visual continuity.
Frozen VO, unknown fusion and mismatched timestamps yield no usable pose.
A single `input_timeout` refers back to the last capture after expiry.
The heartbeat on `~/status` distinguishes starting, tracking, lost and
stale. Consumers must enforce both the capture deadline and heartbeat expiry
independently of arrivals. Reacquisition starts a new epoch with an anchor.
