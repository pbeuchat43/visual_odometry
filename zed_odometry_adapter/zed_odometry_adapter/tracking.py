"""Admission and continuity for SDK IMAGE pair events on the camera host."""
# Copyright (c) 2026 Paul N. Beuchat. MIT License.
import hashlib
import json
import math
import uuid

from geometry_msgs.msg import Pose
from visual_odometry_interfaces.msg import TrackingOutcome


def multiply(a, b):
    x, y, z, w = a
    i, j, k, r = b
    return (w*i+x*r+y*k-z*j, w*j+y*r+z*i-x*k,
            w*k+z*r+x*j-y*i, w*r-x*i-y*j-z*k)


def body_rotation(rpy):
    roll, pitch, yaw = (v / 2 for v in rpy)
    rx = (math.sin(roll), 0, 0, math.cos(roll))
    ry = (0, math.sin(pitch), 0, math.cos(pitch))
    rz = (0, 0, math.sin(yaw), math.cos(yaw))
    return multiply(multiply(rz, ry), rx)


def body_pose(pose, rotation):
    t, q = pose.position, pose.orientation
    xyz = (t.x, t.y, t.z)
    xyzw = (q.x, q.y, q.z, q.w)
    if not all(map(math.isfinite, (*xyz, *xyzw))) or abs(math.hypot(*xyzw) - 1) > 1e-5:
        return None
    # Body and optical frames are co-located. Convert both WORLD and camera axes.
    inverse = (-rotation[0], -rotation[1], -rotation[2], rotation[3])
    result = Pose()
    p = multiply(multiply(rotation, (*xyz, 0)), inverse)
    o = multiply(multiply(rotation, xyzw), inverse)
    result.position.x, result.position.y, result.position.z = p[:3]
    result.orientation.x, result.orientation.y, result.orientation.z, result.orientation.w = o
    return result


class Tracking:
    def __init__(self, config, clock_domain):
        if (config['schema_version'] != 1 or config['estimator'] != 'zed_gen3' or
                config['timing_reference'] != TrackingOutcome.ZED_IMAGE or config['mode'] not in ('vo', 'vio')):
            raise ValueError('unsupported GEN_3 configuration')
        self.config = config
        self.domain = clock_domain
        self.identity = hashlib.sha256(json.dumps(config, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
        self.generation = str(uuid.uuid4())
        self.rotation = body_rotation(config['optical_rotation_rpy_rad'])
        self.epoch = 0
        self.last = None
        self.visual = False
        self.rejected = self.estimates = self.unmatched = 0
        self.last_output_ns = 0
        self.state, self.reason = 'starting', 'awaiting_capture'

    def envelope(self, sample, now, event):
        result = TrackingOutcome()
        result.header.frame_id = self.config['frames']['odom']
        result.header.stamp = sample.header.stamp
        result.child_frame_id = self.config['frames']['body']
        result.capture = sample.capture
        result.calibration_id = sample.calibration_id
        result.mode = sample.mode
        result.estimator_generation = self.generation
        result.configuration_id = self.identity
        result.timing_reference = TrackingOutcome.ZED_IMAGE
        result.sdk_image_ns, result.sdk_pose_ns = sample.sdk_image_ns, sample.sdk_pose_ns
        result.pose_state, result.odometry_state, result.fusion_state = sample.pose_state, sample.odometry_state, sample.fusion_state
        result.published_ns = now
        result.valid_until_ns = sample.capture.acquisition_ns + self.config['max_age_ns']
        result.association_epoch = self.epoch
        result.event = event
        return result

    def receive(self, sample, now):
        c, last = sample.capture, self.last
        stamp = sample.header.stamp.sec * 10**9 + sample.header.stamp.nanosec
        if (sample.schema_version != 1 or c.schema_version != 2 or c.source_id != self.config['source_id'] or
                c.clock_domain != self.domain or c.stream_id != 'rgbd' or not c.generation or
                not sample.calibration_id or sample.mode != self.config['mode'] or
                sample.header.frame_id != self.config['frames']['optical'] or
                not 0 < c.acquisition_ns <= c.received_ns <= now or now - c.acquisition_ns > self.config['max_age_ns'] or
                abs(sample.sdk_image_ns - c.acquisition_ns) > 1000 or stamp != sample.sdk_image_ns + c.unix_offset_ns):
            self.rejected += 1
            return None
        same = last is not None and c.generation == last.capture.generation
        if last and (c.received_ns <= last.capture.received_ns or
                     (same and (c.sequence <= last.capture.sequence or sample.sdk_image_ns <= last.sdk_image_ns or
                                c.unix_offset_ns != last.capture.unix_offset_ns))):
            self.rejected += 1
            return None
        consecutive = (same and c.sequence == last.capture.sequence + 1 and
                       sample.calibration_id == last.calibration_id and
                       now <= last.capture.acquisition_ns + self.config['max_age_ns'])
        self.last = sample
        outcome = self.envelope(sample, now, 'capture')
        quality, reason = 'lost', 'visual_support_unavailable'
        pose = None
        fusion = sample.fusion_state.replace(' ', '_')
        if sample.sdk_pose_ns != sample.sdk_image_ns:
            self.unmatched += 1
            reason = 'pose_time_mismatch'
        elif sample.pose_valid and sample.pose_state == 'OK' and sample.odometry_state == 'OK':
            pose = body_pose(sample.pose, self.rotation)
            if pose is None:
                reason = 'invalid_pose'
            elif fusion == 'VISUAL' or (sample.mode == 'vio' and fusion == 'VISUAL_INERTIAL'):
                quality, reason = ('visual' if fusion == 'VISUAL' else 'visual_inertial'), 'vision_contributing'
            elif sample.mode == 'vio' and fusion == 'INERTIAL':
                quality, reason = 'inertial_only', 'vision_lost_inertial_only'
        elif not sample.pose_valid:
            reason = 'invalid_sdk_pose'
        visual = quality in ('visual', 'visual_inertial')
        if visual and (not self.visual or not consecutive):
            self.epoch += 1
            outcome.anchor = True
        self.visual = visual
        outcome.association_epoch = self.epoch
        outcome.quality, outcome.reason = quality, reason
        outcome.pose_available = quality in ('visual', 'visual_inertial', 'inertial_only')
        if outcome.pose_available:
            outcome.pose = pose
        if visual:
            self.estimates += 1
            self.last_output_ns = sample.sdk_image_ns
        self.state, self.reason = ('tracking' if visual else 'lost'), reason
        return outcome

    def expire(self, now):
        if (self.last is None or self.state == 'stale' or
                now <= self.last.capture.acquisition_ns + self.config['max_age_ns']):
            return None
        self.visual = False
        self.state, self.reason = 'stale', 'capture_expired'
        result = self.envelope(self.last, now, 'input_timeout')
        result.quality, result.reason = self.state, self.reason
        return result
