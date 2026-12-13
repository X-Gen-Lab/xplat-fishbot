#!/usr/bin/env python3
"""Read-only monitor. A latched fault remains visible if the stream stops."""
from time import monotonic_ns, time_ns

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from fishbot_interfaces.msg import Feedback
from lifecycle import serve
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class Diagnostics(Node):
    def __init__(self):
        super().__init__('fishbot_diagnostics')
        self.last = None
        self.arrival = 0
        self.out = self.create_publisher(DiagnosticArray, '/diagnostics', 5)
        virtual = self.resolve_topic_name('/fishbot/status') == '/sim/fishbot/status'
        # Only the local simulator offers a reliable latest snapshot.
        self.create_subscription(Feedback, '/fishbot/status', self.feedback,
                                 1 if virtual else qos_profile_sensor_data)
        self.hardware = 'fishbot_simulation' if virtual else 'fishbot'
        self.source_ns = monotonic_ns if virtual else time_ns
        self.create_timer(.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def feedback(self, frame):
        old = self.last
        if old and frame.session_id == old.session_id:
            if not 0 < (frame.cycle - old.cycle) % 2**32 < 2**31:
                return
        elif old and frame.sample_us <= old.sample_us:
            return
        if 0 <= self.source_ns() // 1000 - frame.sample_us < 200000:
            self.arrival = monotonic_ns()
            self.last = frame

    def tick(self):
        f = self.last
        status = DiagnosticStatus(name='fishbot/chassis', hardware_id=self.hardware)
        if f is not None:
            status.values = [KeyValue(key=k, value=str(getattr(f, k))) for k in (
                'cycle', 'sample_us', 'state', 'disabled', 'commissioned', 'reason',
                'faults', 'fault_write_mask', 'off_failed', 'off_failures',
                'timing_failed', 'timing_faults', 'write_mask', 'failed_wheel', 'worst_us', 'imu_status',
                'sonar_status', 'odom_valid', 'imu_fused', 'led_failed')]
        if (f is None or monotonic_ns() - self.arrival >= 150000000
                or not 0 <= self.source_ns() // 1000 - f.sample_us < 200000):
            status.level, status.message = DiagnosticStatus.STALE, 'Feedback unavailable or stale'
        elif f.state == 5 or f.faults:
            status.level, status.message = DiagnosticStatus.ERROR, 'Latched controller fault'
        elif not f.commissioned:
            status.level, status.message = DiagnosticStatus.WARN, 'Observation only'
        elif f.imu_status or f.sonar_status or not f.odom_valid or f.led_failed:
            status.level, status.message = DiagnosticStatus.WARN, 'Observation degraded'
        else:
            status.level, status.message = DiagnosticStatus.OK, 'Feedback fresh'
        report = DiagnosticArray(status=[status])
        report.header.stamp = self.get_clock().now().to_msg()
        self.out.publish(report)


if __name__ == '__main__':
    serve(Diagnostics)
