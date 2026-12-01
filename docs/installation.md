# Installation and launch

Normal robot integration belongs to `robot_deployment`. Enable
`visual_odometry: {enabled: true, backend: docker}` in the private site and stage
a new release during maintenance. Choose `native` there for a private prefix.
The runtime selector offers Off/VO/VIO; it does not change backend or download
dependencies. Existing sites stay Off. Camera, detector, recorder and odometry
must be rebuilt together against camera interfaces 0.3.0 and odometry interfaces 0.2.0.

The estimator recipe currently admits Ubuntu 24.04 arm64, ROS Jazzy, L4T 39.2.1
and CUDA 13.2. It deliberately rejects a different host rather than upgrading
shared GPU libraries. This is a qualified development recipe, not a general
Jetson installer. Native ELF resolution and a real sensor launch are separate
checks; a successful build alone does not establish runtime compatibility.

`deployment/dependencies.lock.json` pins the NVIDIA base image digest, Visual
SLAM package version, and hashes of 14 native archives. The native installer
extracts those archives under its destination, checks ELF dependencies, and
builds interfaces and the small adapter there. It uses existing host ROS,
OpenCV and GPU dependencies and records their critical versions. Preparation
refuses a changed recorded dependency version. It never replaces host packages.

Docker requires an already installed NVIDIA runtime. The build records its
resolved package list and immutable image ID. The complete transitive apt
closure is recorded rather than individually version locked; rebuilds at a
later date may produce a different image. Use the recorded image ID as the
release artifact identity. Runtime owns creation, graceful stop and recovery;
the estimator never receives the Docker socket or opens a camera.

## Building a backend separately

Run on the reserved target with clean checkouts at the selected commits. The
integration installer verifies those checkouts before invoking this helper.
For a separate build, the caller must provide the same verified identities:

```bash
python3 /absolute/visual_odometry/deployment/install.py \
  --backend native \
  --camera-source /absolute/rgbd_camera \
  --source-id FULL_VISUAL_ODOMETRY_COMMIT \
  --camera-source-id FULL_CAMERA_COMMIT \
  --destination /absolute/new-estimator-prefix \
  --work /absolute/new-build-directory \
  --cache /absolute/verified-archive-cache
```

Use `--backend docker` to build an image. Destination and work paths must be
new; failed attempts are retained for inspection. The cache is reusable and
every archive is checked before extraction. The resulting `manifest.json`
records source file hashes, source commits, preset and dependency identities,
host dependencies, and the explicit launch argv. Native prefixes contain
absolute paths and must remain at their installed location.

The independent `visual_odometry_interfaces` package needs only ROS standard
messages and `rgbd_camera_interfaces`; it can be built with colcon without
installing NVIDIA packages. Building the adapter additionally needs
`isaac_ros_visual_slam_interfaces`.

### Instrumented gravity status

The stock binary recipe keeps the upstream status interface. To build the
wrapper that reports native gravity at each stereo exposure, supply
`--instrumented-wrapper-source /absolute/isaac_ros_visual_slam` to the same
installer. Initialize its `cuvslam` submodule first. The installer exports the
Git revisions in `dependencies.lock.json`, applies the project patch, compiles
the wrapper against the pinned binary SDK, and records the source and patch
digests in the backend manifest. This requires the wrapper's normal development
dependencies including CUDA headers, Eigen, Boost and the ROS/NITROS headers.
The selected configuration must also set `gravity_source` to `native`.

### Isaac Sim workstation

The Ubuntu 24.04 x86-64 recipe uses the workstation's installed Isaac Sim 6.2.0
and detector RoboStack Jazzy/Pixi environment. It installs NVIDIA's amd64
packages and CUDA 13.2 math libraries in a separate directory. The component
links against the packaged cuVSLAM 15.0.0 SDK. The desktop reference uses
its own SDK. To build from a workspace containing the simulator, run:

```bash
python3 visual_odometry/deployment/install_workstation.py \
  --detector robot_sim/.local/detector --isaac robot_sim/.local/isaac-sim-6.2.0 \
  --prefix robot_sim/.local/odometry/ros --work /tmp/odometry-workstation-build \
  --cache robot_sim/.local/odometry/ros-archives
```

Choose new prefix and work directories. Archives can be reused across builds.
The installer checks every archive hash, fetches exact source revisions, builds
the message types and adapter with colcon, and builds the wrapper component with
CMake. The component uses Isaac's Boost and detector CUDA headers. Its installed
ament resource resolves to the instrumented shared object. `--wrapper-source`
and `--vision-source` can use existing Git checkouts. The wrapper checkout
must contain the pinned cuVSLAM submodule.

Source `<prefix>/setup.bash` to activate the runtime. The build runs the adapter
contract tests, checks ELF resolution and verifies component registration before
writing `manifest.json`. The manifest records the package hashes, source
revisions, Pixi lock, compiler, configuration and hashes of the adapter, SDK and
instrumented component. The prefix records absolute library locations. Keep the
detector, Isaac and estimator installations at their original paths.

## Launch contract

`ros2 launch visual_odometry odometry.launch.py config_file:=/absolute/config.json`
requires a bounded prepared JSON object. `robot_deployment` produces and freezes
it with the camera settings and mounting transform. Its fields are:

| Field | Meaning |
|---|---|
| `schema_version` | `1` |
| `mode` | `vo` or `vio` |
| `camera_backend` | `oak`, `realsense` or rectified `isaac` stereo |
| `namespace`, `camera_node` | Absolute ROS namespace and camera node path |
| `frames` | Distinct `body`, `odom`, `left`, `right`, `imu` frame names |
| `executor` | `single` for RealSense, `multi` for OAK and Isaac |
| `gravity_source` | Optional `native` for the instrumented wrapper or `stock` (default) |
| `imu_calibration` | Optional Isaac VIO overrides for the five positive finite noise and frequency parameters in the preset |
| `preset_sha256` | SHA-256 of the installed `config/estimator.yaml` |
| `backend_identity` | Immutable Docker image ID or `sha256:` plus native manifest hash |

Host and container need the same ROS domain, middleware, local discovery and
clock domain. Runtime mounts the prepared file read-only, uses host network,
IPC and PID namespaces and the runtime account UID/GID. Large images go directly
from the host camera to the NVIDIA node; the adapter subscribes only to metadata,
upstream odometry and status. It publishes atomic `odometry/estimate` and
`odometry/status`, plus a convenience `odometry/odometry` topic.

Mapping, localization and upstream TF publication are disabled. Whole-run
restart is the operator reset operation. During camera clock recovery, the
supervisor stops the estimator and adapter together and starts a fresh pair
after the camera is stable; the camera session stays open. The runtime still
owns the enclosing process tree or container. The default pose frame is the camera
body; publishing robot-frame odometry requires a measured approved mount.
Stationary throughput and successful tracking do not establish moving-car
accuracy, IMU axes/noise calibration, or calibrated cone compensation.
