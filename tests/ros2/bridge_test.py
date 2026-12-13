"""Deterministic gaps between timer callbacks, using Humble message classes."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'ros2/src/fishbot_bringup'))
import bridge as b
from rclpy.serialization import serialize_message, deserialize_message

clock = 1000000
b.mono = lambda: clock
b.utc = lambda: clock + 1700000000000000
COV = [.001, 0., .0001, 0., .002, 0., .0001, 0., .003]

for cls, size in ((b.Permit, 52), (b.DriveCommand, 52), (b.Feedback, 280)):
    msg = cls(session_id=42)
    if cls is b.Feedback:
        msg.pose_cov = COV
        msg.twist_cov = COV
        msg.imu_fused = True
        msg.off_failed = msg.timing_failed = True
        msg.off_failures, msg.timing_faults, msg.fault_write_mask = 3, 2, 7
    data = serialize_message(msg)
    assert len(data) == size and deserialize_message(data, cls) == msg
    print(f'PASS {cls.__name__} fixed-size CDR {len(data)} B including header, round trip')


class Record(list):
    def publish(self, msg):
        self.append(msg)
    sendTransform = publish


def feedback(state=1, token=85, delay=0, odom=False):
    global cycle
    cycle += 1
    f = b.Feedback(state=state, session_id=45, cycle=cycle, idle_token=token if state == 1 else 0,
                   sample_us=b.utc()-delay, commissioned=True, disabled=state != 3,
                   arm_epoch=7 if state in (2, 3) else 0, request_id=node.request,
                   imu_status=1, sonar_status=1, odom_valid=odom, pose_cov=COV, twist_cov=COV)
    node.feedback(f)


def fresh():
    global node, cycle, clock
    node = b.Bridge.__new__(b.Bridge)
    node.state = node.source = None
    node.status_at = node.scan_at = node.map_at = 0
    node.last_odom = node.last_imu = node.last_range = 0
    node.epoch = node.request = node.pending = node.seq = node.sent = 0
    node.frames = {}
    node.revoking = node.nav_ready = False
    node.drives = Record()
    node.permits = Record()
    node.odom = Record()
    node.tf = Record()
    cycle = 0
    clock += 1000000
    feedback()
    node.command('teleop', b.Twist())
    assert node.enable(b.SetBool.Request(data=True), b.SetBool.Response()).success
    clock += 10000


def speed():
    t = b.Twist()
    t.linear.x = .1
    node.command('teleop', t)
    node.tick()


for gap in (149999, 150000, 159000):
    fresh()
    feedback(2)
    clock += 20000
    speed()
    assert len(node.drives) == 1
    clock += 100000
    feedback(3)
    clock += gap - 100000
    speed()
    assert len(node.drives) == (2 if gap < 150000 else 1)
    assert node.revoking == (gap >= 150000)

fresh()
feedback(2)
clock += 100000
feedback(2)
clock += 50000
speed()
assert node.revoking and not node.drives

fresh()
node.stop()
clock += 10000
feedback(delay=30000)
assert node.revoking
clock += 10000
feedback()
assert node.revoking
clock += 10000
feedback(token=91)
assert not node.revoking and not node.frames
print('PASS ROS source gap 149999/150000/159000 us, late first command, pre-revoke IDLE and token reuse')

fresh()
feedback(2)
node.nav_ready = True
node.source = 'nav'
node.state.odom_valid = True
node.scan_at = node.map_at = b.utc()
assert node.nav_ok()
node.scan_at -= 300000
node.tick()
assert node.revoking and not node.drives
fresh()
feedback(2)
node.nav_ready = True
node.source = 'nav'
node.state.odom_valid = True
node.scan_at = node.map_at = b.utc()
node.map_at -= 500000
node.tick()
assert node.revoking and not node.drives
fresh()
feedback(2)
node.source = 'nav'
node.command('teleop', b.Twist())
assert node.revoking and not node.drives
print('PASS T10 host guards for scan loss, localization timeout and manual preemption')


fresh()
previous = node.state
clock += 20000
node.feedback(b.Feedback(session_id=99, sample_us=b.utc(), cycle=1,
                         state=4, disabled=True, imu_status=1, sonar_status=1))
assert node.revoking and node.state.session_id == 99
node.feedback(previous)
assert node.state.session_id == 99 and node.revoking
healthy = dict(odom_valid=True, pose_cov=COV, twist_cov=COV)
assert not b.Bridge.valid_odom(b.Feedback(**healthy, pose=[1., 0., float('nan')]))
assert not b.Bridge.valid_odom(b.Feedback(**healthy, twist=[float('inf'), 0., 0.]))
assert b.Bridge.valid_odom(b.Feedback(**healthy))
assert b.covariance(COV)[5] == b.covariance(COV)[30] == COV[2]
for values in ([0.] * 9, [-1., *COV[1:]], [float('nan'), *COV[1:]],
               [.001, 0., 1., 0., .002, 0., 1., 0., .003],
               [1., .8, .8, .8, 1., -.8, .8, -.8, 1.]):
    assert not b.valid_covariance(values)
    assert not b.Bridge.valid_odom(b.Feedback(odom_valid=True, twist_cov=COV, pose_cov=values))
print('PASS ROS covariance expansion, malformed and indefinite covariance rejection')
print('PASS delayed previous session cannot replace the new one, non-finite pose and twist rejected')


# A bad sample and a recovery can both occur between consecutive timer ticks.
for invalid_nav in (True, False):
    fresh()
    feedback(2)
    if invalid_nav:
        node.nav_ready = True
        node.source = 'nav'
        node.state.odom_valid = True
        node.scan_at = node.map_at = node.last_odom = b.utc()
    clock += 10000
    feedback(2, delay=0 if invalid_nav else 190000)
    clock += 20000
    feedback(2, odom=invalid_nav)
    clock += 10000
    node.command('nav' if invalid_nav else 'teleop', b.Twist())
    node.tick()
    assert node.revoking and not node.drives and not node.permits[-1].enable
print('PASS ROS transient odometry loss and intervening feedback expiry both revoke')

fresh()
feedback(2)
node.seq = 2**64 - 1
speed()
assert node.revoking and not node.drives
fresh()
node.stop()
clock += 10000
feedback(token=91)
node.state.request_id = 2**64 - 1
node.command('standard', b.Twist())
assert not node.enable(b.SetBool.Request(data=True), b.SetBool.Response()).success
node.state.request_id = 6
node.state.faults = 1
assert not node.enable(b.SetBool.Request(data=True), b.SetBool.Response()).success
print('PASS ROS exhausted sequence and request counters, inconsistent idle fault count')

for out_of_range in (1.e100, -1.e100, float('nan'), float('inf')):
    fresh()
    feedback(2)
    invalid = b.Twist()
    invalid.linear.x = out_of_range
    node.command('teleop', invalid)
    node.tick()
    assert node.revoking and not node.drives
print('PASS non-finite and float32-overflowing Twist revoke before serialization')

for src in ('nav', 'teleop', 'standard'):
    for group, axis in (('linear', 'x'), ('linear', 'y'), ('angular', 'z')):
        for sign in (1, -1):
            for magnitude in (0., .045, b.FLOAT32_MAX, math.nextafter(b.FLOAT32_MAX, math.inf),
                              3.402823466e38, float.fromhex('0x1.fffffep+127'), math.inf, math.nan):
                fresh()
                feedback(2)
                node.source = src
                node.nav_ok = lambda: True
                clock += 1000
                v = b.Twist()
                setattr(getattr(v, group), axis, sign * magnitude)
                node.command(src, v)
                node.tick()
                if magnitude <= float.fromhex('0x1.fffffcp+127'):
                    assert not node.revoking and len(node.drives) == 1
                    deserialize_message(serialize_message(node.drives[0]), b.DriveCommand)
                else:
                    assert node.revoking and not node.drives and not node.frames
                    clock += 1000
                    feedback(token=99)
                    assert not node.revoking
                    node.command(src, b.Twist())
                    assert node.enable(b.SetBool.Request(data=True), b.SetBool.Response()).success
print('PASS three sources, axes, signs, CDR float32 boundaries and recovery')

fresh()
feedback(2, odom=True)
clock += 20000
feedback(2, odom=True)
assert len(node.odom) == len(node.tf) == 2
assert all(o.header == t.header for o, t in zip(node.odom, node.tf))
print('PASS every 50 Hz odometry sample and TF share an identical acquisition stamp')

fresh()
node.source = None
node.imu, node.sonar = Record(), Record()
for session, seq, delay, accepted in (
        (45, 20, 10000, 1), (45, 19, 20000, 1), (45, 20, 10000, 1),
        (45, 21, 35000, 1), (45, 22, 1000, 2), (45, 21, 500, 2),
        (46, 2**32-1, 5000, 3), (46, 0, 500, 4), (46, 2**31, 200, 4)):
    cycle += 1
    clock += 100
    node.feedback(b.Feedback(session_id=session, sample_us=b.utc(), cycle=cycle,
                             sonar_seq=seq, imu_seq=seq, imu_us=b.utc()-delay,
                             sonar_us=b.utc()-delay, range_m=.5))
    assert len(node.imu) == len(node.sonar) == accepted
print('PASS ROS sensor reordering, duplicate stamps, session restart and wrap')

# A host civil-time step changes the age of real observations only. Local
# simulation time and the revocation timer must still advance without /clock.
before = b.utc
for shift in (755621, -251874):
    fresh()
    feedback(2)
    clock += 20000
    speed()
    assert node.drives
    b.utc = lambda: before() + shift
    node.tick()
    assert node.revoking and not node.healthy()
    b.utc = before

    fresh()
    node.virtual = True
    node.state.sample_us = clock
    node.source = 'nav'
    node.nav_ready = node.state.odom_valid = True
    node.map_at = node.scan_at = clock
    b.utc = lambda: before() + shift
    clock += 20000
    assert node.healthy() and node.nav_ok()
    clock = node.status_at + 150000
    node.tick()
    assert node.revoking and node.permits[-1].issued_us == clock
    b.utc = before
print('PASS physical UTC discontinuities revoke, simulated source and watchdog stay monotonic')


def mobile(nav=False):
    """Use real fixed messages and the same control admission as the DDS callbacks."""
    global clock
    fresh()
    node.source = None
    node.frames.clear()
    node.request = 0
    node.virtual = True
    node.state.sample_us = node.scan_at = node.map_at = clock
    node.state.request_id = 0
    node.nav_ready = node.state.odom_valid = True
    node.permits.clear()
    ask = b.Permit(session_id=45, request_id=108, issued_us=clock, idle_token=85, enable=True)
    node.mobile_permit(ask, nav)
    assert node.source == ('mobile_nav' if nav else 'mobile') and node.permits == [ask]
    node.mobile_permit(ask, nav)
    node.mobile_permit(ask, not nav)
    assert node.permits == [ask]
    clock += 10000
    node.feedback(b.Feedback(state=2, session_id=45, cycle=2, sample_us=clock, request_id=108,
                             commissioned=True, arm_epoch=77, odom_valid=True, pose_cov=COV,
                             twist_cov=COV, disabled=True, imu_status=1, sonar_status=1))
    assert node.epoch == 77
    return ask


def manual(sequence, issued, epoch=77):
    return b.DriveCommand(session_id=45, seq=sequence, arm_epoch=epoch,
                          issued_us=issued, ttl_ms=150, vx=.07)


mobile()
clock += 100
node.mobile_drive(manual(1, clock))
clock += 10000
node.mobile_drive(manual(2, clock))
clock += 10000
latest = manual(3, clock)
node.mobile_drive(latest)
clock += 29999
node.forward_mobile()
assert [m.seq for m in node.drives] == [1]
clock += 1
node.forward_mobile()
assert [m.seq for m in node.drives] == [1, 3] and node.drives[-1] == latest
node.mobile_drive(latest)
assert node.revoking and not node.mobile_queued
mobile()
node.mobile_drive(manual(1, clock, 78))
assert node.revoking and not node.drives
mobile()
node.mobile_drive(manual(1, clock-150000))
assert node.revoking and not node.drives
mobile()
node.mobile_drive(manual(1, clock))
node.mobile_drive(manual(2, clock))
node.stop()
clock += 100000
node.forward_mobile()
assert [m.seq for m in node.drives] == [1]
print('PASS ROS mobile latest-only dispatch at 50 ms, expiry, duplicate and revoke races')

goal = mobile(True)
clock += 5000
node.command('nav', b.Twist())
assert not node.frames and not node.drives
goal.issued_us = clock
node.activate(goal)
node.pulse(goal)
clock += 1000
move = b.Twist()
move.linear.x = .1
node.command('nav', move)
node.tick()
assert len(node.drives) == 1 and node.drives[0].vx == .1 and node.drives[0].ttl_ms == 150
node.command('teleop', b.Twist())
assert node.revoking and node.nav_guard and node.source is None
clock += 20000
node.feedback(b.Feedback(state=1, session_id=45, cycle=3, sample_us=clock, idle_token=86,
                         commissioned=True, request_id=108, disabled=True))
assert not node.revoking
node.command('teleop', b.Twist())
assert not node.enable(b.SetBool.Request(data=True), b.SetBool.Response()).success
node.mobile_permit(b.Permit(session_id=44, request_id=108), True)
assert node.nav_guard
node.mobile_permit(b.Permit(session_id=45, request_id=108), True)
assert node.nav_guard is None
node.pulse(goal)
assert node.source is None
goal = mobile(True)
clock += 140000
node.tick()
assert node.revoking and not node.drives and node.nav_guard
print('PASS ROS mobile navigation waits for action, loss at 150 ms, wrong-session cleanup rejected')

fresh()
before = node.state
feedback(delay=11000, odom=True)
assert node.revoking and node.state is before and not node.odom
print('PASS ROS higher cycle with an older timestamp cannot publish odometry or retain permission')

mobile()
# The Web gateway received the same ARMED sample first. Its new, matching
# drive was issued before the second reader finished dispatching that sample.
node.pending += 1120
clock += 2000
node.mobile_drive(manual(1, node.arm_mark + 614))
assert not node.revoking and len(node.drives) == 1
print('PASS ROS independently delivered ARMED feedback uses the shared acquisition stamp')
