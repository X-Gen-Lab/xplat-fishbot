"""Deterministic gaps between timer callbacks, using Humble message classes."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'ros2/src/fishbot_bringup'))
import bridge as b

clock = 1000000
b.mono = lambda: clock
b.utc = lambda: clock + 1700000000000000


class Record(list):
    def publish(self, msg):
        self.append(msg)


def feedback(state=1, token=85, delay=0, odom=False):
    global cycle
    cycle += 1
    f = b.Feedback(state=state, session_id=45, cycle=cycle, idle_token=token if state == 1 else 0,
                   sample_us=b.utc()-delay, commissioned=True, disabled=state != 3,
                   arm_epoch=7 if state in (2, 3) else 0, request_id=node.request,
                   imu_status=1, sonar_status=1, odom_valid=odom)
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
assert not b.Bridge.valid_odom(b.Feedback(odom_valid=True, pose=[1., 0., float('nan')]))
assert not b.Bridge.valid_odom(b.Feedback(odom_valid=True, twist=[float('inf'), 0., 0.]))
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
