# Repository guidance

Follow the [Lucid Conduct naming conventions](../robot_runtime/docs/naming-conventions.md) when introducing or reviewing names.

Use the [code structure and control flow guide](../robot_runtime/docs/code-structure-and-control-flow.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/code-structure-and-control-flow.md)) when organizing implementation code.
Use the [interface ownership and behavioral contracts guide](../robot_runtime/docs/interface-ownership-and-behavioral-contracts.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/interface-ownership-and-behavioral-contracts.md)) when defining or changing a public interface.
Follow the [tests and verification guide](../robot_runtime/docs/tests-and-verification.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/tests-and-verification.md)) when choosing checks, maintaining tests, or retaining verification evidence.
Follow the [ROS 2 node repository guide](../robot_runtime/docs/ros-node-repositories.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/ros-node-repositories.md)) when adding or changing a ROS node, launch file, or ROS parameter file.

This repository owns reusable VO/VIO bringup, input validation and atomic
estimate/health outputs. Camera acquisition, clocks, internal calibration and
combined IMU belong to `rgbd_camera`. Installation and robot mounting calibration
belong to `robot_deployment`; process/container ownership belongs to `robot_runtime`.

- Read README.md and docs/interface.md before changing public behavior.
- Keep the interfaces independently installable, without NVIDIA or camera SDKs.
- Preserve capture timestamps and generation/calibration identity. Bound retained
  work and reject stale, unmatched or discontinuous estimates explicitly.
- Run execution checks only on reserved Jah (`ssh jah`), using isolated files,
  processes, ROS domains and containers. Local editing, Git and inspection are
  allowed. Preserve the selected deployment and unrelated workloads.
- Record exact software/configuration identities and evidence limits. Software
  and stationary tests do not establish physical calibration or driving accuracy.
- Follow the shared [repository setup and release guide](../robot_runtime/docs/repository-setup-and-releases.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/repository-setup-and-releases.md)) for branching, integration and releases.
- Coordinate interface changes and source pins with affected repositories.
- Follow the user's workflow preferences; ordinary work needs no new ceremony.
- Project-owned material is MIT, copyright Paul N. Beuchat. Preserve third-party
  notices and licenses; do not commit device identity, private imagery or secrets.
