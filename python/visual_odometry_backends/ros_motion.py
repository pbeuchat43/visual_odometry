# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Capture-associated ROS estimate to chassis motion using each exposure's measured or estimated mount."""
import math
from types import SimpleNamespace

import numpy as np

from .desktop import pose_matrix


def rigid_pose(matrix):
    return (matrix.shape == (4,4) and np.isfinite(matrix).all() and
            np.allclose(matrix[3], [0.,0.,0.,1.], atol=1e-7, rtol=0.) and
            np.allclose(matrix[:3,:3].T @ matrix[:3,:3], np.eye(3), atol=1e-6, rtol=0.) and
            abs(np.linalg.det(matrix[:3,:3])-1.) < 1e-6)


class RosMotion:
    """Difference consecutive camera-body poses using the mount at each exposure."""

    def __init__(self, mode, configuration_id, *, odom_frame, body_frame, left_optical_from_body):
        self.odom_frame = odom_frame
        self.body_frame = body_frame
        self.left_optical_from_body = np.asarray(left_optical_from_body,dtype=float)
        if not rigid_pose(self.left_optical_from_body):
            raise ValueError("left_optical_from_body must be a finite rigid transform")
        self.latest_capture = None
        self.mode = mode
        self.configuration_id = configuration_id
        self.previous = None

    def update(self, capture, estimate, base_from_left, sensor_ns, missing_reason="estimate_unavailable"):
        left = capture.left
        row = dict(backend="isaac_ros_visual_slam", mode=self.mode, configuration_id=self.configuration_id,
                   timestamp_ns=sensor_ns, capture_sequence=left.sequence, camera_generation=left.generation,
                   clock_domain=left.clock_domain, source_id=left.source_id, calibration_id=capture.calibration_id,
                   exposure_midpoint_ns=left.exposure_midpoint_ns, acquisition_ns=left.acquisition_ns,
                   valid=False, delta=None, reason=missing_reason, gravity_state="unknown",
                   first_gravity_sequence=None, tracking_epoch=None, estimator_generation=None, association_epoch=None)
        camera = (left.source_id,left.generation,left.clock_domain)
        if self.latest_capture is not None:
            last_camera, last_sequence, last_stamp = self.latest_capture
            if camera == last_camera and (left.sequence <= last_sequence or sensor_ns <= last_stamp):
                return dict(row,reason="out_of_order_capture")
        self.latest_capture = (camera,left.sequence,sensor_ns)
        if estimate is None:
            self.previous = None
            return row
        odom = estimate.odometry
        if (estimate.schema_version != 2 or estimate.capture != capture or estimate.mode != self.mode
                or estimate.configuration_id != self.configuration_id or odom.header.frame_id != self.odom_frame
                or odom.child_frame_id != self.body_frame or odom.header.stamp != capture.header.stamp):
            self.previous = None
            return dict(row,reason="estimate_identity_mismatch")
        pose = odom.pose.pose
        p, q = pose.position, pose.orientation
        quat = [q.x,q.y,q.z,q.w]
        if not np.isfinite([p.x,p.y,p.z,*quat]).all() or abs(np.dot(quat,quat)-1)>1e-3:
            self.previous = None
            return dict(row,reason="invalid_pose")
        odom_from_body = pose_matrix(SimpleNamespace(rotation=quat,translation=(p.x,p.y,p.z)))
        base_from_left = np.asarray(base_from_left,dtype=float)
        if not rigid_pose(base_from_left):
            self.previous = None
            return dict(row,reason="invalid_mount")
        odom_from_base = odom_from_body @ np.linalg.inv(base_from_left @ self.left_optical_from_body)
        native_epoch = estimate.tracking_start_stamp_ns or None
        tracker = (estimate.estimator_generation,native_epoch)
        epoch = (left.source_id,left.generation,left.clock_domain,capture.calibration_id,
                 estimate.association_epoch,tracker)
        row.update(odom_from_body=odom_from_body.tolist(), estimator_generation=estimate.estimator_generation,
                   association_epoch=estimate.association_epoch, tracking_epoch=native_epoch,
                   estimate_sequence=estimate.sequence, published_ns=estimate.published_ns,
                   gravity_state={0:"unknown",1:"unavailable",2:"available"}[estimate.gravity_state],
                   first_gravity_stamp_ns=estimate.first_gravity_stamp_ns or None,
                   visual_support_known=estimate.visual_support_known, covariance_known=estimate.covariance_known,
                   reason="initializing")
        if estimate.first_gravity_capture_known:
            first = estimate.first_gravity_capture
            # The marker carries the left reference. NVIDIA stamps a stereo pair
            # at the later eye, which can lag that reference on physical cameras.
            skew = estimate.first_gravity_stamp_ns - (first.exposure_midpoint_ns+first.unix_offset_ns)
            if (first.sequence <= left.sequence and 0 <= skew <= capture.pairing_tolerance_ns
                    and (first.source_id, first.generation, first.clock_domain, first.stream_id) == (
                    left.source_id,left.generation,left.clock_domain,left.stream_id)):
                row["first_gravity_sequence"] = first.sequence
        if self.previous:
            prior_epoch, prior_seq, prior_pose = self.previous
            if prior_epoch == epoch and prior_seq+1 == left.sequence:
                delta = np.linalg.solve(prior_pose,odom_from_base)
                row.update(valid=True, reason="tracked", delta=[float(delta[0,3]), float(delta[1,3]),
                                                                 math.atan2(delta[1,0],delta[0,0])])
            else:
                row.update(reason="initializing_after_gap", native_tracker_restarted=prior_epoch[-1]!=tracker)
        self.previous = epoch, left.sequence, odom_from_base
        return row
