"""Nonblocking adapter between the mobile service and one local Humble graph."""
import ctypes as ct
import math
import os
import time
from pathlib import Path as File

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from fishbot_interfaces.msg import Feedback, DriveCommand, Permit
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from tf2_msgs.msg import TFMessage

from .fields import Sample


def now():
    return time.monotonic_ns() // 1000


def stamp(header):
    value = header.stamp
    return value.sec * 1000000 + value.nanosec // 1000


def yaw(q):
    if (not all(map(math.isfinite, (q.x, q.y, q.z, q.w)))
            or abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.) > .001
            or abs(q.x) + abs(q.y) > .001):
        return None
    return 2 * math.atan2(q.z, q.w)


def origin(position, rotation):
    angle = yaw(rotation)
    if angle is not None and math.isfinite(position.x) and math.isfinite(position.y):
        return [position.x, position.y, angle]
    return None


class ObservationClock:
    """UTC to monotonic, for display only. Never extend a board sample."""

    def __init__(self):
        self.offset = None

    def project(self, sample, before, utc, after):
        # Charge the whole MCU sync budget plus local measurement span.
        # Reject recovery with a previous offset across a civil clock step.
        previous, self.offset = self.offset, utc - before
        if (not 0 <= after - before <= 1000
                or previous is not None and abs(self.offset - previous) > 20000):
            return False
        for field in ('sample_us', 'imu_us', 'sonar_us'):
            stamp = getattr(sample, field)
            age = utc - stamp
            projected = before - age - 40000
            setattr(sample, field, projected if stamp and age >= 0 and projected > 0 else 0)
        return 0 < sample.sample_us <= after and after - sample.sample_us < 150000


def bind(lib):
    lib.fb_external_open.argtypes = (ct.c_bool,)
    lib.fb_external_open.restype = None
    lib.fb_external_invalidate.argtypes = ()
    lib.fb_external_invalidate.restype = None
    lib.fb_external_feedback.argtypes = (ct.POINTER(Sample), ct.c_size_t)
    lib.fb_external_feedback.restype = ct.c_bool
    lib.fb_external_take.argtypes = (ct.POINTER(ct.c_uint64), ct.POINTER(ct.c_double))
    lib.fb_external_take.restype = ct.c_int
    lib.fb_external_graph.argtypes = (ct.c_bool, ct.c_bool)
    lib.fb_external_graph.restype = None
    lib.fb_external_navigating.argtypes = ()
    lib.fb_external_navigating.restype = ct.c_bool


class Gateway:
    """One owner pumps rclpy, polls the C slot and serializes browser feedback."""

    def __init__(self, lib, observe=False):
        if (os.getenv("ROS_LOCALHOST_ONLY") != "1"
                or not 1 <= int(os.getenv("ROS_DOMAIN_ID", 0)) <= 101):
            raise RuntimeError("A separate localhost-only ROS domain is required")
        Sample.check(Feedback)
        bind(lib)
        lib.fb_external_open(observe)
        self.lib = lib
        self.observation = ObservationClock() if observe else None
        self.frame = self.transform = self.grid = None
        self.tf_time = self.grid_time = self.last_grid = self.path_time = 0
        self.path = []
        self.nav_traffic = 0
        self.following = False
        self.remaining = None
        self.status = 'UNAVAILABLE'
        self.request = self.goal = self.pending = self.handle = self.result = self.cancel = None
        self.release = self.pulse = self.started = self.epoch = 0
        self.terminal = None
        self.release_session = self.release_token = self.manual = 0
        base = File(get_package_share_directory('fishbot_bringup'))
        os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(base / 'config/virtual_dds.xml')
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = node = rclpy.create_node('fishbot_observer' if observe else 'fishbot_mobile',
                                            use_global_arguments=False, enable_rosout=False,
                                            start_parameter_services=False)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(node)
        best = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if observe:
            node.create_subscription(Feedback, '/fishbot/status', self._feedback, best)
            return
        node.create_subscription(Feedback, '/sim/fishbot/status', self._feedback, best)
        node.create_subscription(TFMessage, '/tf', self._transform, 10)
        node.create_subscription(OccupancyGrid, '/map', self._map, best)
        node.create_subscription(Path, '/plan', self._path, best)
        node.create_subscription(Twist, '/cmd_vel', self._planner, best)
        node.create_subscription(GoalStatusArray, '/follow_path/_action/status', self._follow, best)
        prefix = '/sim/fishbot/mobile/'
        self.permit = node.create_publisher(Permit, prefix + 'permit', 2)
        self.drive = node.create_publisher(DriveCommand, prefix + 'drive', best)
        self.arm = node.create_publisher(Permit, prefix + 'navigation', 2)
        self.active = node.create_publisher(Permit, prefix + 'active', 1)
        self.heartbeat = node.create_publisher(Permit, prefix + 'heartbeat', 1)
        self.action = ActionClient(node, NavigateToPose, '/navigate_to_pose')

    def _feedback(self, f):
        sample = Sample.copy(f)
        if self.observation:
            if not self.observation.project(sample, now(), time.time_ns() // 1000, now()):
                self.lib.fb_external_invalidate()
                return
        if not self.lib.fb_external_feedback(sample, ct.sizeof(sample)):
            return
        if self.frame and self.frame.session_id != f.session_id:
            self.grid = self.transform = None
            self.path = []
            if self.request:
                self._stop('ABORTED')
        self.frame = f

    def _follow(self, status):
        terminal = (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED)
        self.following = any(s.status not in terminal for s in status.status_list)

    def _planner(self, _msg):
        # The smoother may publish after the action has already terminated.
        # Wait for its sampled stream to stop before allowing another lease.
        self.nav_traffic = now()

    def _map(self, msg):
        info = msg.info
        self.grid = None
        if (msg.header.frame_id != 'map' or not 0 < info.width * info.height <= 32768
                or info.width * info.height != len(msg.data) or not 0 < info.resolution <= 1
                or min(msg.data) < -1 or max(msg.data) > 100):
            return
        offset = origin(info.origin.position, info.origin.orientation)
        if offset is None:
            return
        self.grid_time = stamp(msg.header)
        self.grid = dict(width=info.width, height=info.height, resolution=info.resolution,
                         origin=offset, data=list(msg.data))

    def _path(self, msg):
        if not self.request or self.release or msg.header.frame_id != 'map':
            return
        self.path = []
        self.path_time = stamp(msg.header)
        if not self.started <= self.path_time <= now() or len(msg.poses) > 512:
            return
        points = [[p.pose.position.x, p.pose.position.y] for p in msg.poses]
        if all(math.isfinite(v) for point in points for v in point):
            self.path = points

    def _transform(self, msg):
        for t in msg.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                timestamp = stamp(t.header)
                current = now()
                self.tf_time = min(current, timestamp) if timestamp <= current + 100000 else 0
                self.transform = origin(t.transform.translation, t.transform.rotation)

    def _pose(self):
        f = self.frame
        if (not self.transform or not f or not f.odom_valid or not all(map(math.isfinite, f.pose))
                or not 0 <= now() - self.tf_time < 500000 or not 0 <= now() - f.sample_us < 150000):
            return None
        x, y, angle = self.transform
        c, s = math.cos(angle), math.sin(angle)
        return [x + c*f.pose[0] - s*f.pose[1], y + s*f.pose[0] + c*f.pose[1],
                math.remainder(angle + f.pose[2], math.tau)]

    def _available(self):
        return (self._pose() is not None and self.grid is not None
                and 0 <= now() - self.grid_time < 2000000 and self.action.server_is_ready()
                and self.arm.get_subscription_count() == 1 and self.heartbeat.get_subscription_count() == 1
                and self.active.get_subscription_count() == 1)

    def _start(self, ids, values):
        session, token, request, issued = ids
        self.request = Permit(session_id=session, idle_token=token, request_id=request,
                              issued_us=issued, enable=True)
        self.status = 'ARMING'
        self.started = self.pulse = issued
        self.epoch = self.release = 0
        self.terminal = None
        self.path = []
        self.remaining = None
        if not self._available():
            self._stop('ABORTED')
            return
        self.goal = NavigateToPose.Goal()
        pose = self.goal.pose
        pose.header.frame_id = 'map'
        pose.pose.position.x, pose.pose.position.y, theta = values
        pose.pose.orientation.z = math.sin(theta/2)
        pose.pose.orientation.w = math.cos(theta/2)
        self.arm.publish(self.request)

    def _progress(self, feedback):
        if self.handle and not self.release and feedback.goal_id == self.handle.goal_id:
            distance = feedback.feedback.distance_remaining
            self.remaining = distance if math.isfinite(distance) and distance >= 0 else None

    def _stop(self, result='CANCELED'):
        if self.release:
            return
        self.release = now()
        self.release_session = self.frame.session_id if self.frame else 0
        self.release_token = self.frame.idle_token if self.frame else 0
        self.status = 'CANCELLING'
        self.terminal = result
        self.path = []
        self.remaining = None
        self.permit.publish(Permit(session_id=self.frame.session_id if self.frame else 0,
                                   issued_us=self.release, enable=False))

    def _next(self):
        ids = (ct.c_uint64 * 4)()
        values = (ct.c_double * 3)()
        op = self.lib.fb_external_take(ids, values)
        if op == 1:
            self.manual = 0
            if self.request or self.lib.fb_external_navigating():
                self._stop()
            else:
                self.permit.publish(Permit(session_id=ids[0], issued_us=now(), enable=False))
        elif op == 2:
            self.manual = ids[2]
            self.permit.publish(Permit(session_id=ids[0], idle_token=ids[1], request_id=ids[2],
                                       issued_us=ids[3], enable=True))
        elif op == 3:
            self.drive.publish(DriveCommand(session_id=ids[0], arm_epoch=ids[1], seq=ids[2],
                                            issued_us=ids[3], ttl_ms=150,
                                            vx=values[0], vy=values[1], wz=values[2]))
        elif op == 4:
            self._start(ids, values)

    def _settled(self):
        f = self.frame
        if self.status == 'FAULT':
            return False
        if now() - self.release >= 3000000:
            self.status = 'FAULT'
            return False
        if (self.pending or self.result or self.following or not f or f.sample_us <= self.release
                or now() - self.nav_traffic < 150000
                or not 0 <= now() - f.sample_us < 150000 or not f.disabled or f.arm_epoch
                or f.session_id != self.release_session or f.state not in (1, 4) or f.faults
                or (f.state == 1 and (not f.idle_token or f.idle_token == self.release_token))):
            return False
        if self.request:
            self.request.enable = False
            self.request.issued_us = now()
            self.arm.publish(self.request)
        self.request = self.handle = self.cancel = self.goal = None
        self.release = 0
        self.status = self.terminal
        return True

    def _poll_action(self):
        if self.pending and self.pending.done():
            self.handle = self.pending.result()
            self.pending = None
            if not self.handle.accepted:
                self.handle = None
                self._stop('ABORTED')
            else:
                self.result = self.handle.get_result_async()
                if not self.release:
                    self.status = 'ACTIVE'
                    self.request.issued_us = now()
                    self.active.publish(self.request)
        if self.result and self.result.done():
            code = self.result.result().status
            self.result = None
            if not self.release:
                self._stop('SUCCEEDED' if code == GoalStatus.STATUS_SUCCEEDED else 'ABORTED')
            elif code != GoalStatus.STATUS_CANCELED:
                self.terminal = 'ABORTED'
        if self.release and self.result and not self.cancel:
            self.cancel = self.handle.cancel_goal_async()
        if self.cancel and self.cancel.done() and self.result:
            if not self.cancel.result().goals_canceling:
                self.status = 'FAULT'

    def _advance(self, available):
        req, f = self.request, self.frame
        current = now()
        if (not available or not f or f.faults or not f.commissioned
                or f.session_id != req.session_id or current - self.pulse >= 150000
                or current - self.started >= 120000000):
            self._stop('ABORTED')
            return
        if not self.epoch:
            if f.state == 2 and f.request_id == req.request_id and f.arm_epoch:
                self.epoch = f.arm_epoch
                self.goal.pose.header.stamp.sec, us = divmod(current, 1000000)
                self.goal.pose.header.stamp.nanosec = us * 1000
                self.pending = self.action.send_goal_async(self.goal, feedback_callback=self._progress)
                self.status = 'PENDING'
            elif current - self.started >= 250000 or f.state != 1:
                self._stop('ABORTED')
                return
        elif f.state not in (2, 3) or f.arm_epoch != self.epoch or f.request_id != req.request_id:
            self._stop('ABORTED')
            return
        if current - self.pulse >= 40000:
            self.pulse = req.issued_us = current
            self.heartbeat.publish(req)
            if self.handle and self.status == 'ACTIVE':
                self.active.publish(req)

    def tick(self):
        # Explicit callback budget. Observer floods cannot queue unbounded work here.
        for _ in range(12):
            self.executor.spin_once(timeout_sec=0.)
        if self.observation:
            return
        self._next()
        self._poll_action()
        available = self._available()
        if self.request and not self.release:
            self._advance(available)
        done = bool(self.release and self._settled())
        if not self.request and not self.release and self.status in ('IDLE', 'UNAVAILABLE'):
            self.status = 'IDLE' if available else 'UNAVAILABLE'
        self.lib.fb_external_graph(available and not self.release, done)

    def telemetry(self):
        if self.observation:
            return None
        current = now()
        result = dict(v=1, type='NAVIGATION', status=self.status, pose=self._pose(),
                      path=self.path if 0 <= current-self.path_time < 2000000 else [],
                      remaining_m=self.remaining)
        if not self.grid or not 0 <= current-self.grid_time < 2000000:
            result['map'] = None
        elif current - self.last_grid >= 1000000:
            result['map'] = self.grid
            self.last_grid = current
        return result

    def _withdraw(self):
        # A lost process also loses its bridge heartbeat. No automatic resumption.
        if self.request or self.lib.fb_external_navigating():
            self._stop()
            self._poll_action()
        elif self.manual and self.frame and self.frame.request_id <= self.manual:
            self.permit.publish(Permit(session_id=self.frame.session_id, issued_us=now(), enable=False))

    def close(self):
        if not self.observation:
            self._withdraw()
        self.executor.remove_node(self.node)
        if not self.observation:
            self.action.destroy()
        self.node.destroy_node()
        self.executor.shutdown(timeout_sec=0.)
        rclpy.shutdown()
