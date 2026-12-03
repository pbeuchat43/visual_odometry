# Copyright (c) 2026 Paul N. Beuchat. MIT License.
from copy import deepcopy
import math

import pytest
from rgbd_camera_interfaces.msg import ZedTrackingSample
from zed_odometry_adapter.tracking import Tracking


def tracker(mode='vio'):
    return Tracking(dict(schema_version=1, estimator='zed_gen3', timing_reference='zed_sdk_image',
                         mode=mode, source_id='zed:test', frames=dict(body='body', optical='eye', odom='odom'),
                         optical_rotation_rpy_rad=[-math.pi/2, 0, -math.pi/2], max_age_ns=500_000_000), 'domain')


def sample(seq, mode='vio', fusion='VISUAL INERTIAL'):
    msg = ZedTrackingSample()
    c = msg.capture
    c.source_id, c.generation, c.stream_id, c.clock_domain = 'zed:test', 'g1', 'rgbd', 'domain'
    c.sequence = seq
    c.acquisition_ns = seq * 33_333_333
    c.received_ns = c.acquisition_ns + 10_000_000
    msg.sdk_image_ns = msg.sdk_pose_ns = c.acquisition_ns + 500
    msg.header.frame_id = 'eye'
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(msg.sdk_image_ns, 10**9)
    msg.mode, msg.calibration_id, msg.pose_valid = mode, 'cal', True
    msg.pose_state, msg.odometry_state, msg.fusion_state = 'OK', 'OK', fusion
    msg.pose.position.z, msg.pose.orientation.w = 0.34, 1.0
    return msg


def admit(t, m):
    return t.receive(m, m.capture.received_ns)


@pytest.mark.parametrize('mode,visual,dark', [('vo', 'VISUAL', 'UNAVAILABLE'), ('vio', 'VISUAL INERTIAL', 'INERTIAL')])
def test_cover_and_recovery(mode, visual, dark):
    t = tracker(mode)
    first = admit(t, sample(1, mode, visual))
    assert first.anchor and first.pose_available and first.pose.position.x == pytest.approx(.34)
    assert not admit(t, sample(2, mode, visual)).anchor
    cover = sample(3, mode, dark)
    if mode == 'vo':
        cover.odometry_state = 'INSUFFICIENT_FEATURES'
    loss = admit(t, cover)
    assert (loss.quality, loss.pose_available) == (('lost', False) if mode == 'vo' else ('inertial_only', True))
    assert t.state == 'lost'
    recovered = admit(t, sample(4, mode, visual))
    assert recovered.anchor and recovered.association_epoch > first.association_epoch
    assert not admit(t, sample(5, mode, visual)).anchor


def test_duplicate_identity_gap_stale_and_restart():
    t = tracker()
    msg = sample(1)
    first = admit(t, msg)
    assert first.capture == msg.capture and first.capture.exposure_midpoint_ns == 0
    assert admit(t, msg) is None
    assert t.expire(first.valid_until_ns) is None
    stale = t.expire(first.valid_until_ns + 1)
    assert stale.capture == first.capture and stale.quality == 'stale' and not stale.pose_available
    assert t.expire(first.valid_until_ns + 2) is None
    next_capture = sample(20)
    assert admit(t, next_capture).anchor
    restarted = sample(21)
    restarted.capture.generation, restarted.capture.sequence = 'g2', 1
    assert admit(t, restarted).anchor
    assert admit(t, next_capture) is None
    assert tracker().generation != t.generation


def test_invalid_join_stamps_and_unknown_fusion():
    t = tracker()
    msg = sample(1)
    bad = deepcopy(msg)
    bad.header.stamp.nanosec += 1
    assert admit(t, bad) is None
    msg.sdk_pose_ns -= 1
    assert admit(t, msg).reason == 'pose_time_mismatch'
    assert not admit(t, sample(2, fusion='GNSS')).pose_available
    bad = sample(3)
    bad.pose.orientation.w = float('nan')
    assert admit(t, bad).reason == 'invalid_pose'
    assert admit(t, sample(4)).anchor
