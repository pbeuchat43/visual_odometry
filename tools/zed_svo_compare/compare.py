#!/usr/bin/env python3
"""Compare completed offline runs using only shared, exact SVO image stamps."""
# Copyright (c) 2026 Paul N. Beuchat. MIT License.
import argparse
from collections import Counter
import csv
from itertools import pairwise
import json
import math
from pathlib import Path
from statistics import median


def rows(path, columns):
    fields = columns.split(',')
    with path.open(newline='') as stream:
        reader = csv.reader(stream)
        if next(reader, []) != fields:
            raise ValueError(f'unexpected CSV fields in {path}')
        for row in reader:
            if len(row) != len(fields):
                raise ValueError(f'expected {len(fields)} fields in {path}')
            yield row


def stamped(path, columns):
    result = {}
    for stamp, *values in rows(path, columns):
        ns = int(stamp)
        if ns <= 0 or ns in result:
            raise ValueError(f'invalid or duplicate timestamp in {path}')
        result[ns] = values
    return result


def deltas(stamps):
    result = [later - earlier for earlier, later in pairwise(stamps)]
    if any(delta <= 0 for delta in result):
        raise ValueError('recorded stamps must increase')
    return result


def multiply(a, b):
    x, y, z, w = a
    u, v, t, s = b
    return (w*u + x*s + y*t - z*v, w*v - x*t + y*s + z*u,
            w*t + x*v - y*u + z*s, w*s - x*u - y*v - z*t)


def inverse(quaternion):
    x, y, z, w = quaternion
    return (-x, -y, -z, w)


def unit(quaternion):
    norm = math.hypot(*quaternion)
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError('invalid pose quaternion')
    return tuple(v/norm for v in quaternion)


def centre(poses):
    translations, rotations = zip(*poses)
    reference = rotations[0]
    aligned = [q if sum(a*b for a, b in zip(reference, q)) >= 0 else tuple(-v for v in q)
               for q in rotations]
    return tuple(map(median, zip(*translations))), unit(tuple(map(median, zip(*aligned))))


def relative(origin, current):
    p0, q0 = origin
    p1, q1 = current
    world_delta = tuple(1000*(b-a) for a, b in zip(p0, p1))
    translation = multiply(multiply(inverse(q0), (*world_delta, 0)), q0)[:3]
    rotation = unit(multiply(inverse(q0), q1))
    forward = multiply(multiply(rotation, (1, 0, 0, 0)), inverse(rotation))
    return dict(translation_xyz_mm=translation, displacement_mm=math.hypot(*translation),
                heading_deg=math.degrees(math.atan2(forward[1], forward[0])),
                rotation_deg=2 * math.degrees(math.atan2(math.hypot(*rotation[:3]), abs(rotation[3]))))


def load(path):
    manifest = json.loads((path / 'manifest.json').read_text())
    estimator, mode = manifest['estimator'], manifest['mode']
    if (not manifest['complete'] or manifest['schema'] != 1 or
            manifest['timestamp'] != 'zed_sdk_svo_image_ns' or manifest['body'] != 'zed_svo_body' or
            estimator not in ('isaac', 'zed') or mode not in ('vo', 'vio')):
        raise ValueError(f'{path} is not a completed comparison run')
    frames = [tuple(map(int, item)) for item in rows(path / 'frames.csv', 'svo_position,image_ns,imu_batch_count')]
    if not frames or any(position != index or stamp <= 0 or count < 0
                         for index, (position, stamp, count) in enumerate(frames)):
        raise ValueError(f'invalid frame ledger in {path}')
    stamps = [stamp for _, stamp, _ in frames]
    frame_periods = deltas(stamps)
    imu_path = path / 'imu.csv'
    imu = stamped(imu_path, 'imu_ns,gx_rad_s,gy_rad_s,gz_rad_s,ax_m_s2,ay_m_s2,az_m_s2')
    if len(imu) != sum(count for _, _, count in frames):
        raise ValueError(f'IMU ledger count differs from recorded batches in {path}')
    imu_periods = deltas(imu)
    states = stamped(path / 'status.csv', 'status_ns,state')
    poses = stamped(path / 'poses.csv', 'pose_ns,x_m,y_m,z_m,qx,qy,qz,qw')
    if (states.keys() | poses.keys()) - set(stamps):
        raise ValueError(f'output timestamp has no exact SVO association in {path}')
    success = '1' if estimator == 'isaac' else 'OK'
    if any(states.get(stamp) is not None and states[stamp] != [success] for stamp in poses):
        raise ValueError(f'pose contradicts estimator status in {path}')
    matched = {}
    for stamp, pose in poses.items():
        if states.get(stamp) != [success]:
            continue
        numbers = tuple(map(float, pose))
        if not all(map(math.isfinite, numbers)) or not 0.99 < math.hypot(*numbers[3:]) < 1.01:
            raise ValueError(f'invalid estimator pose in {path}')
        matched[stamp] = (numbers[:3], unit(numbers[3:]))
    current_gap = worst_gap = reacquisitions = 0
    reported_failure = False
    for stamp in stamps:
        current_gap = 0 if stamp in matched else current_gap + 1
        worst_gap = max(worst_gap, current_gap)
        if stamp in states and states[stamp] != [success]:
            reported_failure = True
        if stamp in matched and reported_failure:
            reacquisitions += 1
            reported_failure = False
    summary = dict(estimator=estimator, mode=mode, exact_poses=len(matched),
                   status_by_state=Counter(state[0] for state in states.values()),
                   missing_status=len(stamps) - len(states), pose_without_status=len(poses.keys() - states.keys()),
                   success_without_pose=sum(state == [success] and stamp not in poses for stamp, state in states.items()),
                   reported_failure_followed_by_exact_pose=reacquisitions,
                   longest_span_without_exact_pose_pairs=worst_gap)
    timing = dict(pairs=len(stamps), duration_s=(stamps[-1] - stamps[0]) / 1e9,
                  image_median_period_ms=median(frame_periods)/1e6 if frame_periods else None,
                  image_max_period_ms=max(frame_periods)/1e6 if frame_periods else None,
                  image_gaps_over_50_ms=sum(period > 50_000_000 for period in frame_periods),
                  imu_samples=len(imu), imu_median_period_ms=median(imu_periods)/1e6 if imu_periods else None,
                  imu_max_period_ms=max(imu_periods)/1e6 if imu_periods else None,
                  imu_gaps_over_10_ms=sum(period > 10_000_000 for period in imu_periods))
    identity = (manifest['svo_sha256'], manifest['sdk_sha256'], manifest['calibrations_sha256'], frames,
                (path / 'intrinsics.csv').read_bytes(), (path / 'extrinsics.csv').read_bytes(), imu)
    return identity, stamps, matched, summary, timing


def compare(paths, windows):
    runs = [load(path) for path in paths]
    first_identity, stamps, _, _, timing = runs[0]
    if any(identity != first_identity for identity, *_ in runs[1:]):
        raise ValueError('recordings, SDK, exact frame/IMU ledgers or effective calibrations differ')
    choices = {(summary['estimator'], summary['mode']) for _, _, _, summary, _ in runs}
    if len(choices) != len(runs) or {choice[0] for choice in choices} != {'isaac', 'zed'}:
        raise ValueError('select distinct estimator/mode runs including both Isaac and ZED')
    overlapping = set.intersection(*(set(poses) for _, _, poses, _, _ in runs))
    if not windows or any(not 0 <= start < stop <= len(stamps) for start, stop in windows):
        raise ValueError('provide valid zero-based, half-open pose windows')
    selected = [[stamp for stamp in stamps[start:stop] if stamp in overlapping] for start, stop in windows]
    coverage = [dict(start=start, stop=stop, exact_common_pairs=len(selection))
                for (start, stop), selection in zip(windows, selected)]
    for _, _, poses, summary, _ in runs:
        centres = [centre([poses[stamp] for stamp in selection]) if selection else None for selection in selected]
        summary['holds_from_first'] = [relative(centres[0], value) if centres[0] and value else None
                                      for value in centres]
    return dict(timestamp='zed_sdk_svo_image_ns', body='zed_svo_body', input=timing,
                exact_common_pairs=len(overlapping), windows=coverage, runs=[run[3] for run in runs])


def window(value):
    try:
        start, stop = map(int, value.split(':'))
    except ValueError as error:
        raise argparse.ArgumentTypeError('expected start:stop as frame positions') from error
    return start, stop


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, action='append', required=True)
    parser.add_argument('--window', type=window, action='append', required=True)
    args = parser.parse_args()
    try:
        if len(args.run) < 2:
            raise ValueError('provide at least two run directories')
        print(json.dumps(compare(args.run, args.window), indent=2))
    except (OSError, ValueError, KeyError) as error:
        parser.exit(1, f'{error}\n')
