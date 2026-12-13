#!/usr/bin/env python3
"""One source per arm epoch. Receipt time is only a proxy for unstamped Twist."""
import os
import socket
from math import cos, sin, isfinite
from time import monotonic_ns, time_ns

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from lifecycle import serve
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, Range, LaserScan
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster
from fishbot_interfaces.msg import Feedback, DriveCommand, Permit

IDLE, ARMED, RUN = 1, 2, 3
ZERO = (0., 0., 0.)
LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
PLANAR = (0, 1, 5)
# Humble's generated setters use the decimal bound 3.402823466e38.
# The largest binary32 exceeds it, including after a CDR round trip.
FLOAT32_MAX = float.fromhex('0x1.fffffcp+127')


def covariance(values):
    """Embed a row-major x/y/yaw covariance without claiming z, roll or pitch."""
    result = [0.] * 36
    for i in (2, 3, 4):
        result[7 * i] = 1.e6
    for i, row in enumerate(PLANAR):
        for j, col in enumerate(PLANAR):
            result[6 * row + col] = float(values[3 * i + j])
    return result


def valid_covariance(values):
    if not all(map(isfinite, values)):
        return False
    a, b, c, d, e, f, g, h, i = map(float, values)
    # Check principal minors, allowing float32 rounding on the determinant.
    if not (a >= 0 and e >= 0 and i >= 0 and a + e + i > 0
            and b == d and c == g and f == h):
        return False
    return (b*b <= a*e * 1.000001 and c*c <= a*i * 1.000001 and f*f <= e*i * 1.000001
            and a*e*i * 1.000001 + 2*b*c*f >= a*f*f + e*c*c + i*b*b)


def advances(previous, sequence, sample_us):
    """Require both increasing sample time and serial-number progression."""
    return not previous or (sample_us > previous[1] and
                            0 < (sequence - previous[0]) % 2**32 < 2**31)


def mono():
    return monotonic_ns() // 1000


def utc():
    return time_ns() // 1000


def stamp(us):
    return Time(nanoseconds=us * 1000).to_msg()


def source_us(stamp):
    if stamp.sec < 0 or stamp.nanosec >= 1000000000:
        return 0
    return stamp.sec * 1000000 + stamp.nanosec // 1000


class Bridge(Node):
    virtual = False
    reservation = None
    parked_since = 0
    nav_guard = None
    nav_active = False
    heartbeat = 0
    nav_traffic = 0
    arm_mark = 0
    mobile_queued = None

    def __init__(self):
        super().__init__('fishbot_bridge')
        self.state = None
        self.status_at = self.scan_at = self.map_at = 0
        self.last_imu = self.last_range = self.last_odom = 0
        self.frames = {}
        self.source = None
        self.revoking = False
        self.revoke_at = self.revoke_session = self.revoke_token = 0
        self.epoch = self.request = self.pending = self.seq = self.sent = 0
        self.nav_ready = self.declare_parameter('navigation_calibrated', False).value
        self.odom = self.create_publisher(Odometry, '/odom', 5)
        self.imu = self.create_publisher(Imu, '/imu/data_raw', LATEST)
        self.sonar = self.create_publisher(Range, '/range', LATEST)
        self.tf = TransformBroadcaster(self)
        for name in ('teleop', 'nav'):
            self.create_subscription(Twist, '/' + name + '/cmd_vel',
                                     lambda t, src=name: self.command(src, t), LATEST)
        if not self.nav_ready:
            self.create_subscription(Twist, '/cmd_vel', lambda t: self.command('standard', t), LATEST)
        status = self.create_subscription(Feedback, '/fishbot/status', self.feedback, LATEST)
        self.virtual = status.topic_name == '/sim/fishbot/status'
        # Virtual-only, no second writer on the chassis protocol topics.
        if self.virtual:
            prefix = '/sim/fishbot/mobile/'
            self.create_subscription(Permit, prefix + 'permit', self.mobile_permit, 2)
            self.create_subscription(Permit, prefix + 'navigation',
                                     lambda p: self.mobile_permit(p, True), 2)
            self.create_subscription(Permit, prefix + 'heartbeat', self.pulse, 1)
            self.create_subscription(Permit, prefix + 'active', self.activate, 1)
            self.create_subscription(DriveCommand, prefix + 'drive', self.mobile_drive, LATEST)
            self.create_timer(.005, self.forward_mobile,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_subscription(LaserScan, '/scan', self.scan, LATEST)
        self.create_subscription(TFMessage, '/tf', self.transforms, 10)
        self.create_service(SetBool, '/fishbot/enable', self.enable)
        # Advertise command writers after the feedback path is wired.
        self.permits = self.create_publisher(Permit, '/fishbot/permit', 1)
        self.drives = self.create_publisher(DriveCommand, '/fishbot/drive', LATEST)
        # A missing /clock must never suspend revocation.
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def source_now(self):
        return mono() if self.virtual else utc()

    def recent(self, t, budget):
        return 0 < t and 0 <= self.source_now() - t < budget

    def scan(self, scan):
        if self.source in ('nav', 'mobile_nav') and not self.nav_ok():
            self.stop()
        valid = (0 <= scan.range_min < scan.range_max and isfinite(scan.range_max)
                 and any(isfinite(x) and scan.range_min <= x <= scan.range_max for x in scan.ranges))
        self.scan_at = source_us(scan.header.stamp) if valid and scan.header.frame_id == 'laser' else 0
        if self.source in ('nav', 'mobile_nav') and not self.nav_ok():
            self.stop()

    def transforms(self, msg):
        if self.source in ('nav', 'mobile_nav') and not self.nav_ok():
            self.stop()
        for t in msg.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                position, q = t.transform.translation, t.transform.rotation
                timestamp = source_us(t.header.stamp)
                valid = (all(map(isfinite, (position.x, position.y, position.z)))
                         and abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1) < 1.e-3)
                # AMCL and SLAM Toolbox may post-date TF by their transform tolerance.
                # Never extend the age limit by counting that time as future health.
                now = self.source_now()
                self.map_at = min(now, timestamp) if valid and timestamp <= now + 100000 else 0
                if self.source in ('nav', 'mobile_nav') and not self.nav_ok():
                    self.stop()

    @staticmethod
    def valid_odom(frame):
        return (frame is not None and frame.odom_valid
                and all(map(isfinite, (*frame.pose, *frame.twist)))
                and valid_covariance(frame.pose_cov) and valid_covariance(frame.twist_cov))

    def nav_ok(self):
        return (self.nav_ready and self.recent(self.scan_at, 300000)
                and self.recent(self.map_at, 500000) and self.valid_odom(self.state))

    def mobile_permit(self, p, navigation=False):
        """Relay the original zero request. A nav watchdog never arms twice."""
        if not self.virtual:
            return
        identity = (p.session_id, p.request_id)
        if not p.enable:
            if navigation:
                # Only the matching, settled action may retire a nav barrier.
                if identity == self.nav_guard:
                    self.nav_guard = None
            else:
                self.stop()
            return
        valid = (self.healthy() and self.recent(p.issued_us, 150000)
                 and self.state.session_id == p.session_id
                 and (p.vx, p.vy, p.wz) == ZERO)
        f = self.state
        if (not valid or self.source or self.revoking or self.nav_guard
                or f.state != IDLE or not f.disabled or not p.idle_token or p.idle_token != f.idle_token
                or p.request_id <= max(self.request, f.request_id)):
            return
        if navigation:
            if not self.nav_ok() or self.recent(self.nav_traffic, 150000):
                return
            self.nav_guard = identity
            self.heartbeat = p.issued_us
            self.nav_active = False
        self.frames.clear()
        self.source = 'mobile_nav' if navigation else 'mobile'
        self.request, self.pending = p.request_id, mono()
        self.permits.publish(p)

    def pulse(self, p):
        if self.source != 'mobile_nav' or self.nav_guard != (p.session_id, p.request_id):
            return
        if (not p.enable or not self.healthy() or not self.nav_ok()
                or not self.recent(self.heartbeat, 150000)
                or not self.recent(p.issued_us, 150000) or p.issued_us <= self.heartbeat):
            self.stop()
        else:
            self.heartbeat = p.issued_us

    def activate(self, p):
        """Do not consume the unstamped planner stream before goal acceptance."""
        if (self.source == 'mobile_nav' and self.epoch and p.enable and
                self.nav_guard == (p.session_id, p.request_id)
                and self.recent(p.issued_us, 150000) and p.issued_us >= self.arm_mark):
            self.nav_active = True

    def mobile_drive(self, frame):
        if self.source != 'mobile' or not self.epoch:
            return
        last = self.mobile_queued.seq if self.mobile_queued else self.seq
        if (not self.healthy() or frame.session_id != self.state.session_id
                or frame.arm_epoch != self.epoch or frame.seq <= last or frame.issued_us < self.arm_mark
                or not self.recent(frame.issued_us, 150000) or frame.ttl_ms != 150
                or not all(abs(x) <= FLOAT32_MAX for x in (frame.vx, frame.vy, frame.wz))):
            self.stop()
            return
        self.mobile_queued = frame
        self.forward_mobile()

    def forward_mobile(self):
        # Independent 20 Hz timers in series can waste almost one command
        # period. Dispatch as soon as the 50 ms spacing allows, latest only.
        if self.source != 'mobile' or not self.mobile_queued or mono() - self.sent < 50000:
            return
        frame, self.mobile_queued = self.mobile_queued, None
        if not self.healthy() or not self.recent(frame.issued_us, 150000):
            self.stop()
            return
        self.seq, self.sent = frame.seq, mono()
        self.drives.publish(frame)

    def command(self, src, twist):
        if src == 'nav':
            self.nav_traffic = mono()
            if self.source == 'mobile_nav':
                if not self.nav_active:
                    return
                src = 'mobile_nav'
        v = (twist.linear.x, twist.linear.y, twist.angular.z)
        if (not all(abs(x) <= FLOAT32_MAX for x in v)
                or any((twist.angular.x, twist.angular.y, twist.linear.z))):
            self.frames.pop(src, None)
            if self.source == src:
                self.stop()
            return
        if self.source in ('nav', 'mobile_nav') and src not in ('nav', 'mobile_nav'):
            self.stop()
        now = mono()
        if self.source == src:
            previous = self.frames[src][0] if src in self.frames else self.pending
            if now - previous >= 150000 or not self.healthy():
                self.stop()
        if not self.revoking:
            self.frames[src] = now, self.source_now(), v

    def fresh(self, src):
        return src in self.frames and mono() - self.frames[src][0] < 150000

    def healthy(self):
        f = self.state
        return (f and f.session_id and f.commissioned and not f.faults
                and 0 <= mono() - self.status_at < 150000
                and self.recent(f.sample_us, 200000))

    def stop(self):
        session = self.state.session_id if self.state else 0
        if not self.revoking:
            self.parked_since = 0
            self.revoke_at = self.source_now()
            self.revoke_session = session
            self.revoke_token = self.state.idle_token if self.state else 0
        self.permits.publish(Permit(enable=False, session_id=session, issued_us=self.source_now()))
        self.revoking = True
        self.mobile_queued = None
        self.nav_active = False
        self.source = None
        self.pending = self.epoch = self.sent = 0
        self.frames.clear()

    def enable(self, req, res):
        if not req.data:
            self.stop()
            res.success, res.message = True, 'revoke sent, check disabled in /fishbot/status'
            return res
        f = self.state
        src = next((s for s in ('teleop', 'standard', 'nav') if self.fresh(s)), None)
        if (self.revoking or self.source or self.nav_guard or not self.healthy() or not f.disabled or f.state != IDLE
                or not f.idle_token or not src or self.frames[src][2] != ZERO
                or max(self.request, f.request_id) >= 2**64 - 1
                or (src == 'nav' and not self.nav_ok())):
            res.success, res.message = False, 'requires commissioned idle, fresh zero and source health'
            return res
        if self.virtual:
            if self.reservation:
                res.success, res.message = False, 'waiting for post-revoke quiet interval'
                return res
            # Atomic with CLAIM_CONTROL in the Linux adapter. Active until
            # newer disabled feedback, even if the enable reply is delayed.
            try:
                self.reservation = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
                domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
                self.reservation.bind(f'\0fishbot.sim.v1.{domain}')
            except (OSError, ValueError):
                if self.reservation:
                    self.reservation.close()
                    self.reservation = None
                res.success, res.message = False, 'simulation domain reserved'
                return res
        self.source = src
        self.pending = mono()
        self.request = max(self.request + 1, f.request_id + 1, self.source_now())
        self.permits.publish(Permit(enable=True, session_id=f.session_id, idle_token=f.idle_token,
                                    request_id=self.request, issued_us=self.frames[src][1]))
        res.success, res.message = True, 'requested ' + src + ', wait for matching ARMED status'
        return res

    def tick(self):
        if self.revoking:
            self.stop()
            return
        if not self.source:
            return
        if not self.healthy() or self.seq >= 2**64 - 1 or (self.source in ('nav', 'mobile_nav') and not self.nav_ok()):
            self.stop()
            return
        if self.source == 'mobile_nav' and not self.recent(self.heartbeat, 150000):
            self.stop()
            return
        if not self.epoch:
            if mono() - self.pending >= 250000:
                self.stop()
            return
        if self.source == 'mobile':
            return
        if self.source == 'mobile_nav' and self.source not in self.frames:
            # Bounded zero-only interval before the first planner output.
            if mono() - self.pending >= 1500000:
                self.stop()
            elif self.sent < self.heartbeat and self.heartbeat > self.pending:
                self.sent = self.heartbeat
                self.seq += 1
                self.drives.publish(DriveCommand(session_id=self.state.session_id,
                                    arm_epoch=self.epoch, seq=self.seq,
                                    issued_us=self.heartbeat, ttl_ms=150))
            return
        if not self.fresh(self.source):
            if mono() - self.pending >= 150000:
                self.stop()
            return
        arrival, created, v = self.frames[self.source]
        if arrival <= self.sent or arrival <= self.pending:
            return
        self.seq += 1
        self.sent = arrival
        self.drives.publish(DriveCommand(session_id=self.state.session_id, arm_epoch=self.epoch,
                                        seq=self.seq, issued_us=created,
                                        ttl_ms=150 if self.source == "mobile_nav" else 250,
                                        vx=v[0], vy=v[1], wz=v[2]))

    def feedback(self, f):
        old = self.state
        if old and old.session_id != f.session_id and f.sample_us <= old.sample_us:
            return
        if old and f.session_id == old.session_id and not 0 < (f.cycle - old.cycle) % 2**32 < 2**31:
            return
        # Forward progress of cycle numbers cannot excuse an older/newly
        # duplicated acquisition. Do not publish its transforms as current.
        if (old and f.sample_us <= old.sample_us) or not self.recent(f.sample_us, 200000):
            if self.source:
                self.stop()
            return
        # A recovery before the next timer tick cannot mask a stale sample.
        if self.source and (not self.healthy() or
                            (self.source in ('nav', 'mobile_nav') and not self.nav_ok())):
            self.stop()
        if old and f.session_id != old.session_id:
            if self.source:
                self.stop()
            self.frames.clear()
            self.last_imu = self.last_range = self.last_odom = 0
            self.nav_guard = None
        self.state, self.status_at = f, mono()
        if self.revoking and f.disabled and not f.arm_epoch and f.sample_us > self.revoke_at:
            new_idle = f.state == IDLE and (f.session_id != self.revoke_session or
                                            f.idle_token != self.revoke_token)
            if f.state in (4, 5) or new_idle:
                self.revoking = False
                self.frames.clear()
        if self.reservation and not self.source and f.sample_us > self.revoke_at:
            if not (f.state == IDLE and f.disabled and not f.arm_epoch and f.idle_token
                    and f.odom_valid and not f.faults and not any(f.wheel)
                    and (f.session_id != self.revoke_session or f.idle_token != self.revoke_token)):
                self.parked_since = 0
            elif (not self.parked_since or not old or f.session_id != old.session_id
                  or f.sample_us - old.sample_us >= 50000 or tuple(f.counts) != tuple(old.counts)):
                self.parked_since = f.sample_us
            elif f.sample_us - self.parked_since >= 100000 and f.sample_us - self.revoke_at >= 150000:
                self.reservation.close()
                self.reservation = None
        if self.source:
            if (not self.healthy() or f.state not in (IDLE, ARMED, RUN)
                    or (self.source in ('nav', 'mobile_nav') and not self.nav_ok())):
                self.stop()
            elif self.epoch:
                if f.arm_epoch != self.epoch or f.state == IDLE or f.request_id != self.request:
                    self.stop()
            elif mono() - self.pending >= 250000:
                self.stop()
            elif f.state == ARMED and f.request_id == self.request and f.arm_epoch:
                # Independent DDS readers can receive this same sample in
                # either order. Test its timestamp, not our callback time.
                self.arm_mark = f.sample_us
                self.epoch, self.pending, self.seq = f.arm_epoch, mono(), 0
                self.frames.clear()
            elif f.state != IDLE:
                self.stop()
        # Preserve every valid source stamp. SLAM needs the transform at scan time.
        if self.valid_odom(f) and f.sample_us > self.last_odom:
            self.publish_odom(f)
            self.last_odom = f.sample_us
        if (not f.imu_status and advances(self.last_imu, f.imu_seq, f.imu_us)
                and self.recent(f.imu_us, 100000)
                and all(map(isfinite, (*f.acceleration, *f.angular)))):
            imu = Imu()
            imu.header.stamp, imu.header.frame_id = stamp(f.imu_us), 'imu_link'
            imu.orientation_covariance[0] = -1.
            imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = map(float, f.acceleration)
            imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = map(float, f.angular)
            self.imu.publish(imu)
            self.last_imu = f.imu_seq, f.imu_us
        if (not f.sonar_status and advances(self.last_range, f.sonar_seq, f.sonar_us) and
                self.recent(f.sonar_us, 250000) and .02 <= f.range_m <= 4.):
            sonar = Range()
            sonar.header.stamp, sonar.header.frame_id = stamp(f.sonar_us), 'sonar_link'
            sonar.radiation_type, sonar.field_of_view = Range.ULTRASOUND, .26
            sonar.min_range, sonar.max_range, sonar.range = .02, 4., f.range_m
            self.sonar.publish(sonar)
            self.last_range = f.sonar_seq, f.sonar_us

    def publish_odom(self, f):
        if not all(map(isfinite, (*f.pose, *f.twist))):
            if self.source:
                self.stop()
            return
        odom, tf = Odometry(), TransformStamped()
        odom.pose.covariance = covariance(f.pose_cov)
        odom.twist.covariance = covariance(f.twist_cov)
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp(f.sample_us), 'odom', 'base_link'
        x, y, yaw = map(float, f.pose)
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        q = odom.pose.pose.orientation
        q.z, q.w = sin(yaw / 2), cos(yaw / 2)
        t = odom.twist.twist
        t.linear.x, t.linear.y, t.angular.z = map(float, f.twist)
        tf.header, tf.child_frame_id = odom.header, odom.child_frame_id
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation = q
        self.odom.publish(odom)
        self.tf.sendTransform(tf)


def main():
    serve(Bridge, Bridge.stop)


if __name__ == '__main__':
    main()
