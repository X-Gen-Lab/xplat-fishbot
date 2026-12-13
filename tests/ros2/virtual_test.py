"""Diagnostics-only isolation, then an X-roller lateral move on the C simulator."""
from contextlib import contextmanager
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from fishbot_interfaces.msg import DriveCommand, Feedback, Permit
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data as best
from sensor_msgs.msg import JointState, Range
from std_srvs.srv import SetBool

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts'))
from ros_processes import confirmed, observe

assert os.environ['ROS_LOCALHOST_ONLY'] == '1' and 1 <= int(os.environ['ROS_DOMAIN_ID']) <= 101


@contextmanager
def graph(*args):
    child = subprocess.Popen(['ros2', 'launch', 'fishbot_bringup', 'robot.launch.py', *args],
                             start_new_session=True)
    try:
        yield
    finally:
        child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGTERM)
            child.wait(timeout=3)
        assert child.returncode in (0, 130, -signal.SIGINT)


def until(predicate, seconds, publish=None):
    deadline = time.monotonic() + seconds
    next_command = 0.
    while not predicate():
        now = time.monotonic()
        assert now < deadline, (predicate, state[-1:])
        if publish is not None and now >= next_command:
            velocity.publish(publish)
            next_command = now + .025
        rclpy.spin_once(node, timeout_sec=.005)


def open_session(previous):
    """Use fresh volatile readers, writers and clients for every graph."""
    global node, state, wheels, ranges, permits, enable, velocity
    node = rclpy.create_node('fishbot_motion_qa')
    state, wheels, ranges, permits = [], [], [], []

    def feedback(frame):
        assert frame.session_id != previous
        observe(state, frame)

    node.create_subscription(Feedback, '/sim/fishbot/status', feedback, best)
    node.create_subscription(Permit, '/sim/fishbot/permit', permits.append, 1)
    node.create_subscription(JointState, '/joint_states', wheels.append, best)
    node.create_subscription(Range, '/range', ranges.append, best)
    enable = node.create_client(SetBool, '/sim/fishbot/enable')
    velocity = node.create_publisher(Twist, '/cmd_vel', 1)


def arm():
    # Require a working round trip through this bridge, not just DDS discovery.
    until(lambda: state and wheels and ranges and state[-1].disabled and state[-1].commissioned
          and state[-1].state == 1 and state[-1].idle_token and 40 < state[-1].cycle % 200 < 150
          and enable.service_is_ready() and velocity.get_subscription_count()
          and node.count_publishers('/sim/fishbot/permit')
          and node.count_subscribers('/sim/fishbot/permit') >= 2, 10., zero)
    token = state[-1].idle_token
    stamp = state[-1].sample_us
    until(lambda: ranges[-1].header.stamp.sec * 1000000 + ranges[-1].header.stamp.nanosec // 1000 > stamp
          and 0 <= time.monotonic_ns() // 1000 - state[-1].sample_us < 150000, 1., zero)
    assert state[-1].disabled and state[-1].idle_token == token and not state[-1].faults
    request = enable.call_async(SetBool.Request(data=True))
    until(request.done, 2.)
    assert request.result().success and 'standard' in request.result().message, request.result()
    until(lambda: permits and state[-1].state == 2, 1.)
    f, ack = state[-1], permits[-1]
    assert ack.enable and ack.idle_token == token and f.session_id == ack.session_id
    assert f.arm_epoch and f.request_id == ack.request_id
    # Require a complete post-acknowledgement sample interval before the
    # first command. A queued pre-epoch Twist cannot establish this proof.
    until(lambda: state[-1].cycle != f.cycle, 1.)
    assert state[-1].state == 2 and state[-1].arm_epoch == f.arm_epoch
    print('PASS fresh session', f.session_id, 'request', ack.request_id, 'epoch', f.arm_epoch)


def check_startup(first, second):
    """A partial navigation graph cannot start the virtual time series."""
    global node, state
    node = rclpy.create_node('fishbot_startup_qa')
    state = []
    node.create_subscription(Feedback, '/sim/fishbot/status', state.append, best)
    sim = Path(get_package_prefix('fishbot_bringup')) / 'lib/fishbot_bringup/simulator'
    child = subprocess.Popen([sim, '--ros-args', '-p', 'wait_for_bridge:=true'])
    try:
        writers = {Permit: '/sim/fishbot/permit', DriveCommand: '/sim/fishbot/drive'}
        one = node.create_publisher(first, writers[first], 1)
        until(lambda: node.count_publishers('/sim/fishbot/status') and
              one.get_subscription_count(), 5.)
        quiet = time.monotonic() + .35
        until(lambda: time.monotonic() >= quiet or state, 1.)
        assert not state and child.poll() is None, len(state)
        two = node.create_publisher(second, writers[second], 1)
        until(lambda: len(state) >= 5, 5.)
        node.destroy_publisher(one)
        node.destroy_publisher(two)
        cycle = state[-1].cycle
        until(lambda: state[-1].cycle > cycle + 30, 2.)
        assert all(f.disabled and not f.arm_epoch and not f.faults for f in state)
    finally:
        child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=8)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
            raise
        node.destroy_node()
        assert child.returncode == 0


rclpy.init()
zero = Twist()
node = rclpy.create_node('fishbot_modes_qa')
reports = []
state = []
node.create_subscription(DiagnosticArray, '/diagnostics', reports.append, best)
with graph('mode:=diagnostics'):
    until(lambda: len(reports) >= 3, 8.)
    assert reports[-1].status[0].level == DiagnosticStatus.STALE
    assert not node.count_publishers('/fishbot/drive') and not node.count_publishers('/fishbot/permit')
    assert '/fishbot/enable' not in dict(node.get_service_names_and_types())
    print('PASS read-only diagnostics launches without any command publisher or enable service')

node.destroy_node()
open_session(0)
with graph('mode:=simulation', 'mecanum:=true'):
    arm()
    assert state[-1].imu_fused and 1.8 < ranges[-1].range < 1.9
    left = Twist()
    left.linear.y = .08
    until(lambda: state[-1].pose[1] > .055, 3., left)
    assert abs(state[-1].pose[0]) < .01 and state[-1].state == 3
    assert tuple(v > 0 for v in wheels[-1].position) == (False, True, True, False)
    released = time.monotonic_ns() // 1000
    until(lambda: confirmed('expiry', state, released), 1.)
    assert all(f.faults == 0 for f in state)
    print('PASS standard cmd_vel, X-roller strafe, fused gyro, virtual range, wheels and source expiry')
until(lambda: not velocity.get_subscription_count(), 5.)
previous = state[-1].session_id
node.destroy_node()
open_session(previous)
with graph('mode:=simulation'):
    arm()
    pivot = .25 * .177 / 2  # Half the nominal track times yaw rate.
    for v in (pivot, -pivot):
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, (.25 if v > 0 else -.25)
        first = state[-1].cycle
        until(lambda: state[-1].cycle - first > 125, 2., cmd)
        assert state[-1].state == 3 and state[-1].wheel[1] * v > 0
        assert all(not f.faults and not f.counts[0] and not f.counts[2] for f in state)
    revoke = enable.call_async(SetBool.Request(data=False))
    requested = time.monotonic_ns() // 1000
    until(lambda: revoke.done() and confirmed('pivot', state, requested), 2.)
    assert revoke.result().success and all(not f.faults for f in state)
    print('PASS DDS signed pivot, zero left encoders, RUN beyond stall budget and revoke')
node.destroy_node()
check_startup(Permit, DriveCommand)
check_startup(DriveCommand, Permit)
print('PASS navigation starts with both writers, keeps stepping after disconnect')
rclpy.shutdown()
