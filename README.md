# visual_odometry

ROS 2 bringup and capture-aware output for NVIDIA Isaac ROS Visual SLAM and ZED SDK GEN_3.
Camera acquisition remains in `rgbd_camera`; this package consumes its stereo
images, calibration and optional combined IMU. It never opens a camera.

The development implementation provides Off/VO/VIO integration through
`robot_deployment`, with Docker or native execution chosen during installation.
Both use the same capture-aware estimate and health contract. See the
[interface](docs/interface.md), [installation](docs/installation.md), and
[deployment settings and troubleshooting](https://github.com/pbeuchat43/robot_deployment/blob/dev/docs/visual-odometry-troubleshooting.md).

The reference platform is Ubuntu 24.04 arm64, ROS 2 Jazzy and Isaac ROS 4.6
on a compatible Jetson. See the [native and Docker comparison](https://github.com/pbeuchat43/robot_deployment/blob/dev/docs/evidence/2026-11-13-visual-odometry/README.md).

The [experimental ZED 2i SVO2 workflow](docs/zed-svo-comparison.md) compares
Isaac ROS 4.6 and ZED SDK GEN_3 in VO and VIO on a single recording. Production
ZED 2i deployments default to Off. The bench adapter accepts an explicitly
identified SDK stereo-pair event and reports visual loss and inertial-only
continuation. Normal-launcher hardware qualification is pending. See the
[GEN_3 outcome and timing contract](docs/interface.md#zed-gen_3-pair-event-outcomes-interfaces-020).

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
