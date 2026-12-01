# Odometry interface

Adapter version 0.3.0 uses odometry interfaces 0.2.0 and camera interfaces
0.3.0. Rebuild producers, subscribers and recorders against the same message
definitions. The interface packages can be installed independently of NVIDIA.

The camera owns images, clocks and calibration. Standard mono8 image and
CameraInfo topics feed Isaac ROS Visual SLAM directly. The adapter receives only
small `StereoCapture`, camera `Status`, upstream Odometry and tracking status.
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

### Capture-associated gravity

`Estimate` schema 2 includes the gravity evidence for that exact stereo exposure.
The instrumented wrapper samples the VIO tracker's `GetLastGravity()` immediately
after every successful `Track` call, including during subscriber discovery.
The new `visual_slam/tracking/capture_status` topic carries this sample and the
same call's tracking success. Select it using `gravity_source=native`.

| `gravity_state` | Meaning at the current exposure |
|---|---|
| `GRAVITY_UNKNOWN` (0) | Stock status, VO mode, or a failed gravity query |
| `GRAVITY_UNAVAILABLE` (1) | Native VIO returned an empty optional |
| `GRAVITY_AVAILABLE` (2) | Native VIO returned a gravity vector |

The native result repeats two ROS exposure stamps in nanoseconds.
`tracking_start_stamp_ns` identifies the first successful capture after creation,
loss or a tracking exception. `first_gravity_stamp_ns` identifies the first
capture in that native epoch reporting gravity. A zero means the origin has yet
to be established. A failed query before the first positive sample leaves the
origin uncertain for that epoch. The [pinned SDK implementation](https://github.com/nvidia-isaac/cuVSLAM/blob/33da60662b27c0c5b63e0597bd778066af2731ed/libs/cuvslam/cuvslam2.cpp#L590-L603)
defines the empty optional. The stock wrapper emits only positive visualization
markers when subscribed. Its default `gravity_source=stock` reports unknown.
[Pinned marker implementation](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_visual_slam/blob/6e23c6c4438ee599fa02cfaa53da928f26bc9b9c/isaac_ros_visual_slam/src/impl/visual_slam_impl.cpp#L602-L659)

`first_gravity_capture_known` means the adapter resolved that exact exposure
to its left `CaptureReference`, including original camera sequence, generation,
source and stream. A delayed sidecar can resolve the origin on a subsequent
estimate. The adapter retains up to 32 recent references and the resolved
origin. Missing evidence leaves the capture identity unknown. Use the left
camera sequence to count frames around the handoff. Sequence gaps retain their
acquisition meaning even when transport drops messages.

A local freshness, pose-time or stereo sequence gap can advance `association_epoch` while the native
tracker still reports the same origin. Conversely, a changed native tracking
origin breaks association continuity even when the loss status itself was
dropped. A restarted process receives a fresh estimator generation.

### Isaac exposure timing

The `isaac` camera preset uses rectified stereo. Images and IMU share a fixed
mapping from simulation sensor time into ROS time for the entire camera
generation. Stereo `exposure_midpoint_ns` follows this sensor timeline.
The capture's `acquisition_ns` and `received_ns` measure render acquisition
and receipt in host monotonic time. Camera health and adapter expiry use the
host clock. Stereo pairing, pose continuity and the gravity origin use exposure
time. This preserves sensor intervals when rendering runs faster or slower
than real time. Isaac publishes static rig calibration on its run-private TF
topics. A fresh initializing/locked Isaac status can start the supervised
tracker before the first rendered exposure.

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
