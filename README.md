# visual_odometry

D455 stereo VO/VIO backends for the real car and Isaac Sim. The ROS backend
consumes calibrated stereo and optional combined IMU from the camera producer
and publishes a capture-associated estimate. The desktop Python backend runs
the reference cuVSLAM binding on those same sensor inputs.

Isaac selects the estimator with `--odometry off|vo|vio` and the implementation
with `--odometry-backend desktop-reference|isaac-ros`. The reference remains the
Isaac default during qualification. The real car runs the ROS backend through
its existing native-prefix or container deployment. The [interface](docs/interface.md)
defines the acquisition sequence, clock, tracking epoch and first-gravity fields.

[StereoVO](python/visual_odometry_backends/desktop.py) accepts the stereo
images and original exposure time, IMU batch, acquisition sequence, camera
generation and clock identity. Supply the base-from-left-optical transform for
each exposure when the camera pans. The [ROS motion reader](python/visual_odometry_backends/ros_motion.py)
uses the corresponding transform for each atomic estimate. Both express a valid
increment in the preceding chassis frame, in metres and radians. Isaac's camera
model and issued pan commands supply those transforms.

The NumPy-based readers install with `python -m pip install ./python`. Desktop
estimation additionally requires the [pinned cuVSLAM wheel](python/requirements-desktop-cu12.txt)
and its CUDA 12 runtime libraries. The Isaac launcher uses its own isolated
desktop environment.

The development implementation provides Off/VO/VIO integration through
`robot_deployment`, with Docker or native execution chosen during installation.
Both use the same capture-aware estimate and health contract. See the
[interface](docs/interface.md), [installation](docs/installation.md), and
[deployment settings and troubleshooting](https://github.com/pbeuchat43/robot_deployment/blob/dev/docs/visual-odometry-troubleshooting.md).

The reference platform is Ubuntu 24.04 arm64, ROS 2 Jazzy and Isaac ROS 4.6
on a compatible Jetson. See the [native and Docker comparison](https://github.com/pbeuchat43/robot_deployment/blob/dev/docs/evidence/2026-11-13-visual-odometry/README.md).

In stationary trials, OAK and D455 each ran Docker VIO with both detectors,
live video and recording for 15 minutes. Physical mount calibration and accuracy
under motion remain open. See the [full-workload results](https://github.com/pbeuchat43/robot_deployment/blob/dev/docs/evidence/2026-11-15-vio-release-qualification/README.md)
and [moving-car acceptance checks](https://github.com/pbeuchat43/robot_deployment/blob/dev/docs/plans/2026-11-12-visual-odometry.md#8-separate-moving-car-acceptance-from-software-integration).

`visual_odometry_interfaces` is independently installable without NVIDIA or a
camera SDK. `visual_odometry` owns launch presets and the estimate/health adapter.
`robot_deployment` selects source/image identities and robot mounting calibration;
`robot_runtime` supervises the run and any owned Docker container.

Canonical repository: https://github.com/pbeuchat43/visual_odometry.
`dev` carries the consolidated implementation; `main` remains the initial
baseline scaffold and is not a qualified release.

MIT License, copyright 2026 Paul N. Beuchat. NVIDIA dependencies retain their
own licenses; this repository does not redistribute their source or binaries.
