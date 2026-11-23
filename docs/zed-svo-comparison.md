# ZED 2i SVO2 odometry comparison

Replay one lossless ZED 2i recording through Isaac ROS 4.6 and SDK 5.6.0
GEN_3. `--estimator isaac|zed` selects the algorithm and `--mode vo|vio`
selects IMU fusion. Run each choice separately on the same SVO2. The process
opens the recording and uses a private directory for its logs and results.
This workflow has been exercised with native packages on Jah. The deployment
installer's native and Docker selections describe the runtime packaging. The
shared replay executable builds against the Isaac status message package. An
SDK run starts no Isaac estimator process.

The shared time key is the recorded SDK `TIME_REFERENCE::IMAGE` timestamp in
nanoseconds. Each rectified eye gets that pair stamp. IMU samples keep their
individual acquisition stamps. Wall-clock pacing controls replay delivery and
leaves the recorded stamps intact. The pair stamp has no measured relationship
to the two exposure midpoints or to current host freshness. The production
odometry selector keeps ZED 2i Off under the existing exposure-midpoint
contract. [Production interface](interface.md) ·
[ZED 2i integration design](https://github.com/pbeuchat43/robot_deployment/blob/dev/docs/design/2026-11-23-zed-2i.md)

## Run on reserved Jah

Use the ZED SDK 5.6.0 and the hash-verified Isaac ROS 4.6 dependency archives
from the repository lock. Source ROS Jazzy and the pinned Isaac environment so
CMake and the ROS launch process both resolve it. Set `SDK` to the private ZED
SDK root, `SETTINGS` to the directory containing the recording camera's
calibration, `RECORDING` to the absolute SVO2 path, and `EXPERIMENT` to an
existing private directory on Jah. Set `REPLAY_DOMAIN` to an unused local ROS
domain between 1 and 101. Each output directory must be new.
[Installation](installation.md) ·
[Dependency lock](../deployment/dependencies.lock.json)

```bash
umask 077
tool="$PWD/tools/zed_svo_compare"
cmake -S "$tool" -B "$EXPERIMENT/build" -DZED_ROOT="$SDK" -DCMAKE_BUILD_TYPE=Release
cmake --build "$EXPERIMENT/build" -j2

for estimator in isaac zed; do
  for mode in vo vio; do
    python3 "$tool/run.py" --estimator "$estimator" --mode "$mode" \
      --svo "$RECORDING" --settings "$SETTINGS" --sdk-root "$SDK" \
      --binary "$EXPERIMENT/build/zed_svo_replay" \
      --output "$EXPERIMENT/$estimator-$mode" --domain "$REPLAY_DOMAIN"
  done
done

python3 "$tool/compare.py" \
  --run "$EXPERIMENT/isaac-vo" --run "$EXPERIMENT/isaac-vio" \
  --run "$EXPERIMENT/zed-vo" --run "$EXPERIMENT/zed-vio" \
  --window 0:30 --window 90:120
```

The example windows describe the 120-pair stationary clip. Use half-open
SVO position ranges selected from the reference motion, for example `60:110`,
`350:410` and `650:710` for the hand-turn recording. Isaac's default pacing is
half speed. Both eyes use the native calibrated dimensions. VO sends no IMU
to Isaac and disables SDK fusion. VIO sends each available recorded batch
sample once, converts angular velocity to rad/s and preserves acceleration in
m/s². The SDK supplies its own internal GEN_3 inputs. The decoded samples are
logged for all four choices to verify an identical source recording and replay
calibration. Per-open SDK self-calibration is disabled. Isaac uses the shared
4.6 preset with rectified images and reliable replay QoS.
[SDK sensor API](https://docs.stereolabs.com/docs/development/zed-sdk/modules/sensors/using-the-api/) ·
[SDK calibration](https://docs.stereolabs.com/docs/development/zed-sdk/modules/camera/camera-calibration)

## Pose and evidence

Both poses use the left-eye origin and a body basis with +X forward, +Y left
and +Z up. The recorder publishes only the calibrated static input transforms
to Isaac, with projection matrices for the rectified stereo geometry and the
SDK IMU-to-left transform. Isaac's mapping and odometry TF are disabled. SDK
area memory, depth stabilization, pose smoothing, and floor and gravity origin
alignment are disabled. The SDK world and camera poses are expressed in the body
basis by a rigid change of basis. [SDK pose frames](https://docs.stereolabs.com/docs/development/zed-sdk/modules/positional-tracking/coordinate-frames)

The comparison requires the same SVO and SDK hashes, identical calibration,
frame sequence and IMU rows. A usable pose needs an exact recorded stamp and
successful status at the same stamp. Duplicate and unrelated timestamps fail
comparison. Reports keep missing outputs and reported failures visible. Motion
metrics use the intersection of successful stamps across every selected run in
each window. The report uses the difference of median poses expressed in the
first hold's body frame. Positive heading is to the left. SDK status is read
synchronously for each decoded frame, and the SDK pose supplies its own stamp.
Isaac reports both timestamps through its upstream topics. [Isaac status and timestamp](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_visual_slam/blob/v4.6-0/isaac_ros_visual_slam/src/impl/visual_slam_impl.cpp)

The stationary and hand-turn clips can establish agreement, drift, and axes
over their recorded intervals. A hand-held turn mixes rotation and translation
at the left eye. Scale accuracy and tracking loss under degraded visibility
require recordings with suitable independent references. Keep SVO2s, calibration
and raw logs in private storage. Record aggregate results and hashes when
sharing evidence.

## Jah bench results

The native comparison ran under the 15 W Orin NX profile with ROS Jazzy,
CUDA 13.2.86, the lockfile's Isaac Visual SLAM archive build
`4.6.0-0noble.20260818193828000` (cuVSLAM `15.0.0+33da606`), and ZED SDK
5.6.0. The private fixture hashes and the operator's rotation cues are
documented with the original SDK bench.
[Fixture provenance](https://github.com/pbeuchat43/robot_deployment/blob/dev/docs/evidence/2026-11-23-zed-2i/README.md)

All four stationary runs succeeded on the same 120 SVO pairs over 3.967 s.
The matched source ledger held 1,581 IMU samples with a 2.851 ms median sample
interval and a 4.454 ms maximum. First and last 30-pair median poses differed
by the following amounts.

| Estimator | Translation | Rotation |
| --- | ---: | ---: |
| Isaac VO | 0.447 mm | 0.0303° |
| Isaac VIO | 0.251 mm | 0.0204° |
| SDK GEN_3 VO | 0.049 mm | 0.0044° |
| SDK GEN_3 VIO | 0.051 mm | 0.0562° |

The initial stationary test used best-effort Isaac input QoS and returned 117
exact VIO poses out of 120 pairs. The three missing pairs had no status. Final
replay used reliable input QoS and provided a recorded IMU sample before
publishing calibration for initialization.

Every mode returned successful exact-stamp poses for all 720 movement pairs
over 24.168 s. The SVO2 had six image intervals over 50 ms. Its 10,522 IMU
samples included 982 measured pre-roll samples spanning 2.487 s before the
first image. The initial Isaac VIO rotation run stopped at the replay's IMU
queue limit. The corrected replay streams those earlier samples in order and
bounds the queue for IMU samples whose stamps are later than the current pair.

| Estimator | Heading at turn | Heading after return | Left-eye displacement at turn / return |
| --- | ---: | ---: | ---: |
| Isaac VO | −41.58° | −0.54° | 61.4 / 8.1 mm |
| Isaac VIO | −41.70° | −0.75° | 64.2 / 10.2 mm |
| SDK GEN_3 VO | −41.73° | −0.74° | 63.3 / 6.3 mm |
| SDK GEN_3 VIO | −41.68° | −0.71° | 63.6 / 7.2 mm |

The estimates agree on clockwise rotation and the direction of left-eye
translation during the turn. The approximately 30–40° operator cue is a rough
reference. Both fixtures retained tracking in the final trials, so the two
recordings leave loss and reacquisition untested. Physical exposure timing,
metric scale accuracy and live simultaneous performance remain open.

The private results are under
`~/.local/state/robot-experiments/zed-2i-implementation-20261123/odometry/`
on Jah. The manifests identify the replay executable, SDK library and Isaac
library and preset for each run. The final `stationary-summary-preroll.json`
digest is `8064c47d43e41d7f18ef5b726e531c45b116c4c7d7dd58e8b33429fc8011f734`.
The `rotation-summary-preroll.json` digest is
`76a11cbd5426da5cf6da3241bbd588483e6658a65490efa6f27f747e3ad3437d`.
