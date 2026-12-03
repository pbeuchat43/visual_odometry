"""Sole public GEN_3 odometry outcome publisher for a frozen perception run."""
# Copyright (c) 2026 Paul N. Beuchat. MIT License.
import json
from pathlib import Path
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from rgbd_camera_interfaces.msg import ZedTrackingSample
from visual_odometry_interfaces.msg import Status, TrackingOutcome

from .tracking import Tracking


class Adapter(Node):
    def __init__(self, config):
        super().__init__('odometry', namespace=config['namespace'])
        domain = 'linux_monotonic:' + Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        self.tracking = Tracking(config, domain)
        self.outcome = self.create_publisher(TrackingOutcome, '~/outcome', 10)
        self.health = self.create_publisher(Status, '~/status', 1)
        self.create_subscription(ZedTrackingSample, config['camera_node'] + '/zed_tracking_sample', self.receive, 10)
        self.create_timer(0.1, self.heartbeat)

    def receive(self, sample):
        now = time.monotonic_ns()
        previous = (self.tracking.state, self.tracking.reason)
        result = self.tracking.receive(sample, now)
        if result is not None:
            self.outcome.publish(result)
            if previous != (self.tracking.state, self.tracking.reason):
                self.status(now)

    def heartbeat(self):
        now = time.monotonic_ns()
        expired = self.tracking.expire(now)
        if expired is not None:
            self.outcome.publish(expired)
        self.status(now)

    def status(self, now):
        t = self.tracking
        status = Status()
        status.header.stamp = self.get_clock().now().to_msg()
        status.header.frame_id = t.config['frames']['odom']
        status.configuration_id, status.mode = t.identity, t.config['mode']
        status.source_id, status.clock_domain = t.config['source_id'], t.domain
        status.estimator_generation, status.association_epoch = t.generation, t.epoch
        status.state, status.reason = t.state, t.reason
        status.observed_ns, status.expires_after_ns = now, 300_000_000
        status.estimates, status.rejected, status.unmatched = t.estimates, t.rejected, t.unmatched
        status.upstream_vo_state = 255  # No Isaac diagnostic in this estimator.
        status.last_output_ns = t.last_output_ns
        if t.last is not None:
            status.calibration_id = t.last.calibration_id
            status.camera_generation = t.last.capture.generation
            status.last_input_ns = t.last.capture.acquisition_ns
            status.visual_support_known = t.reason in ('vision_contributing', 'vision_lost_inertial_only') or (
                t.state == 'lost' and t.last.odometry_state.replace(' ', '_') == 'INSUFFICIENT_FEATURES')
            if t.state == 'tracking':
                status.expires_after_ns = min(status.expires_after_ns, max(0, status.last_input_ns + t.config['max_age_ns'] - now))
        self.health.publish(status)


def main():
    _, configuration = remove_ros_args(sys.argv)
    config = json.loads(Path(configuration).read_text())
    rclpy.init()
    node = Adapter(config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
