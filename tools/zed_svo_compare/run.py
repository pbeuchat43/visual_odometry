#!/usr/bin/env python3
"""Run one offline ZED 2i SVO2 estimator in a private output directory."""
# Copyright (c) 2026 Paul N. Beuchat. MIT License.
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from xml.etree import ElementTree


HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]


def sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def stop(child):
    if child is None:
        return
    if child.poll() is None:
        child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            pass
    for action in (signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(child.pid, action)
        except ProcessLookupError:
            break
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            continue
    child.wait(timeout=3)


def run(args):
    estimator = args.estimator
    if estimator == 'isaac' and (args.domain is None or not 1 <= args.domain <= 101):
        raise ValueError('choose a dedicated unused local ROS domain in 1–101 for Isaac replay')
    svo, settings, sdk, binary, output = (path.resolve() for path in (
        args.svo, args.settings, args.sdk_root, args.binary, args.output))
    if svo.suffix != '.svo2' or not svo.is_file() or not settings.is_dir() or not binary.is_file():
        raise ValueError('expected a regular .svo2 file, a private calibration directory and the built replay executable')
    if not 0.1 <= args.rate <= 1.0:
        raise ValueError('replay rate must be between 0.1 and 1.0')
    calibrations = sorted(sha(path) for path in settings.glob('SN*.conf') if path.is_file())
    if not calibrations:
        raise ValueError('no ZED camera calibration file in the private settings directory')
    sdk_lib = sdk / 'lib/libsl_zed.so'
    env = os.environ.copy()
    env.update(ZED_DIR=str(sdk), ROS_LOG_DIR=str(output / 'ros-logs'), RCUTILS_COLORIZED_OUTPUT='0')
    env['LD_LIBRARY_PATH'] = ':'.join(filter(None, [str(sdk_lib.parent), env.get('LD_LIBRARY_PATH')]))
    manifest = dict(schema=1, complete=False, estimator=estimator, mode=args.mode,
                    timestamp='zed_sdk_svo_image_ns', body='zed_svo_body',
                    sdk_version='5.6.0', sdk_sha256=sha(sdk_lib), svo_sha256=sha(svo),
                    calibrations_sha256=calibrations, runner_sha256=sha(Path(__file__)), replay_sha256=sha(binary))
    output.mkdir(mode=0o700)
    manifest_path = output / 'manifest.json'

    def write_manifest():
        temporary = output / 'manifest.tmp'
        temporary.write_text(json.dumps(manifest, indent=2) + '\n')
        temporary.replace(manifest_path)

    launch_command = None
    if estimator == 'isaac':
        import yaml
        from ament_index_python.packages import get_package_prefix

        prefix = Path(get_package_prefix('isaac_ros_visual_slam'))
        library = prefix / 'lib/libvisual_slam_node.so'
        package_xml = prefix / 'share/isaac_ros_visual_slam/package.xml'
        if ElementTree.parse(package_xml).findtext('version') != '4.6.0':
            raise ValueError('Isaac ROS Visual SLAM 4.6.0 is required')
        preset = yaml.safe_load((REPO / 'visual_odometry/config/estimator.yaml').read_text())
        preset.update(tracking_mode=int(args.mode == 'vio'), rectified_images=True,
                      image_qos='DEFAULT', imu_qos='DEFAULT',
                      base_frame='zed_svo_body', odom_frame='zed_svo_odom', map_frame='zed_svo_unused_map',
                      camera_optical_frames=['zed_svo_left_optical', 'zed_svo_right_optical'],
                      imu_frame='zed_svo_imu', verbosity=1)
        preset_file = output / 'isaac.yaml'
        preset_file.write_text(yaml.safe_dump(preset))
        launch_path = HERE / 'isaac.launch.py'
        manifest.update(isaac_version='4.6.0', isaac_library_sha256=sha(library), isaac_launch_sha256=sha(launch_path),
                        isaac_preset_sha256=sha(preset_file), replay_rate=args.rate, ros_domain=args.domain)
        env.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        env.pop('ROS_STATIC_PEERS', None)
        env.pop('ROS_LOCALHOST_ONLY', None)
        launch_command = ['ros2', 'launch', str(launch_path), f'preset:={preset_file}']
    write_manifest()

    estimator_process = replay_process = None
    with (output / 'estimator.log').open('w') as estimator_log, (output / 'replay.log').open('w') as replay_log:
        try:
            if launch_command:
                estimator_process = subprocess.Popen(launch_command, cwd=output, env=env, start_new_session=True,
                                                     stdout=estimator_log, stderr=subprocess.STDOUT)
            replay_process = subprocess.Popen(
                [binary, estimator, args.mode, svo, settings, output, str(args.rate)],
                cwd=output, env=env, start_new_session=True, stdout=replay_log, stderr=subprocess.STDOUT)
            while True:
                if estimator_process is not None and estimator_process.poll() is not None:
                    raise RuntimeError(f'Isaac exited during replay, see {output / "estimator.log"}')
                result = replay_process.poll()
                if result is not None:
                    if result:
                        raise RuntimeError(f'replay exited with {result}, see {output / "replay.log"}')
                    break
                time.sleep(0.1)
        finally:
            stop(replay_process)
            stop(estimator_process)

    manifest['complete'] = True
    write_manifest()
    print(output)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--estimator', choices=['isaac', 'zed'], required=True)
    parser.add_argument('--mode', choices=['vo', 'vio'], required=True)
    for option in ('svo', 'settings', 'sdk-root', 'binary', 'output'):
        parser.add_argument('--' + option, type=Path, required=True)
    parser.add_argument('--domain', type=int, help='private local ROS domain for Isaac')
    parser.add_argument('--rate', type=float, default=0.5, help='Isaac wall-clock pace relative to SVO time')
    try:
        run(parser.parse_args())
    except (OSError, ValueError, RuntimeError, KeyboardInterrupt) as error:
        parser.exit(1, f'{error or "replay interrupted"}\n')
