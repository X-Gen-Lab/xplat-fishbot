"""Exercise a real local SLAM and Nav2 graph against the C production loop."""
import os
import math
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from fishbot_interfaces.msg import DriveCommand, Feedback, Permit
from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data as best
from sensor_msgs.msg import JointState, LaserScan
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts'))
from ros_processes import NAV_NODES, confirmed, observe

assert os.environ['ROS_LOCALHOST_ONLY'] == '1' and 1 <= int(os.environ['ROS_DOMAIN_ID']) <= 101
launch = ['ros2', 'launch', 'fishbot_bringup', 'robot.launch.py']
for arguments in (['mode:=simulation', 'calibrated:=true'],
                  ['mode:=navigation', 'calibrated:=true'], ['mode:=mapping']):
    bad = subprocess.run(launch + arguments, capture_output=True, text=True, timeout=10)
    assert bad.returncode and ('never accepts physical' in bad.stdout + bad.stderr
                               or 'require measured' in bad.stdout + bad.stderr)
print('PASS launch refuses mixed calibration and missing measured extrinsics', flush=True)

base = Path(get_package_share_directory('fishbot_bringup'))
os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(base / 'config/virtual_dds.xml')
rclpy.init()
node = rclpy.create_node('fishbot_navigation_qa',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
state, diag, odom, scan, joints, grid, motion, leakage = [], [], [], [], [], [], [], []
edges = {}
base_stamps = set()
map_stamps = set()


def feedback(frame):
    observe(state, frame)


for msg, topic, dest in [(Feedback, '/sim/fishbot/status', state),
                         (DriveCommand, '/sim/fishbot/drive', motion),
                         (Feedback, '/fishbot/status', leakage),
                         (DriveCommand, '/fishbot/drive', leakage),
                         (Permit, '/fishbot/permit', leakage),
                         (Odometry, '/odom', odom), (LaserScan, '/scan', scan),
                         (JointState, '/joint_states', joints), (OccupancyGrid, '/map', grid)]:
    node.create_subscription(msg, topic, feedback if dest is state else dest.append, best)
node.create_subscription(DiagnosticArray, '/diagnostics',
                         lambda a: diag.extend(s for s in a.status if s.name == 'fishbot/chassis'), best)


def transforms(msg):
    for frame in msg.transforms:
        edges.setdefault(frame.child_frame_id, set()).add(frame.header.frame_id)
        if frame.child_frame_id == 'base_link':
            base_stamps.add(ns(frame))
        if frame.child_frame_id == 'odom':
            map_stamps.add(ns(frame))


def ns(msg):
    return msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec


node.create_subscription(TFMessage, '/tf', transforms, 20)
node.create_subscription(TFMessage, '/tf_static', transforms, QoSProfile(
    depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
control = node.create_client(SetBool, '/sim/fishbot/enable')
active = node.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
nav = ActionClient(node, NavigateToPose, '/navigate_to_pose')
zero = node.create_publisher(Twist, '/cmd_vel', 1)
commanded = []
node.create_subscription(Twist, '/cmd_vel',
                         lambda v: commanded.append(v) if v.linear.x > 0 else None, best)
child = subprocess.Popen(launch + ['mode:=simulation', 'stack:=navigation'], start_new_session=True)


def pump(check, deadline_s, idle=False):
    deadline = time.monotonic() + deadline_s
    next_zero = 0.
    while not check():
        now = time.monotonic()
        assert now < deadline, (check, edges, len(grid), len(diag), len(odom), state[-1:])
        assert child.poll() is None and not leakage
        if idle and not commanded and now >= next_zero:
            zero.publish(Twist())
            next_zero = now + .03
        rclpy.spin_once(node, timeout_sec=.005)


def result(future, timeout=3., idle=False):
    pump(future.done, timeout, idle)
    return future.result()


def wait_for_navigation():
    # Lifecycle requests can queue behind all seven startup transitions.
    # Keep one request in flight within the graph's single startup budget.
    pending = None
    next_query = 0.

    def ready():
        nonlocal pending, next_query
        if pending is not None and pending.done():
            if pending.result().success and nav.server_is_ready():
                return True
            pending = None
            next_query = time.monotonic() + .1
        if pending is None and time.monotonic() >= next_query:
            pending = active.call_async(Trigger.Request())
        return False

    pump(ready, 25.)


def shutdown_navigation():
    # The Humble manager acknowledges SHUTDOWN even if a transition fails.
    # Observe each managed node before terminating launch.
    stop = node.create_client(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
    readers = {name: node.create_client(GetState, f'/{name}/get_state') for name in NAV_NODES}
    pump(lambda: stop.service_is_ready() and
         all(client.service_is_ready() for client in readers.values()), 3.)
    request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
    assert result(stop.call_async(request)).success
    states = {name: client.call_async(GetState.Request()) for name, client in readers.items()}
    pump(lambda: all(item.done() for item in states.values()), 3.)
    for name, item in states.items():
        observed = item.result().current_state
        assert observed.id == State.PRIMARY_STATE_FINALIZED, (name, observed)
    readback = time.monotonic_ns() // 1000
    pump(lambda: confirmed('finalized', state, readback), 2.)
    assert not leakage and all(not f.faults and f.session_id == state[0].session_id for f in state)
    print('PASS Nav2 finalized', ' '.join(NAV_NODES), flush=True)


def status_discovered():
    # Endpoint QoS may arrive before its node name in the local graph cache.
    qos.clear()
    for endpoint in node.get_subscriptions_info_by_topic('/sim/fishbot/status'):
        qos[endpoint.node_name] = endpoint.qos_profile.reliability
    return {'fishbot_bridge', 'fishbot_diagnostics'} <= qos.keys()


try:
    qos = {}
    pump(lambda: state and diag and diag[-1].values and odom and scan and joints and grid
         and {'base_link', 'odom', 'laser', 'wheel_fl', 'imu_link', 'sonar_link'} <= edges.keys()
         and active.service_is_ready() and control.service_is_ready() and status_discovered(), 35.)
    assert not leakage and state[-1].disabled and not motion
    assert joints[-1].name == ['hub_fl', 'hub_fr', 'hub_rl', 'hub_rr']
    assert diag[-1].level == DiagnosticStatus.OK and diag[-1].hardware_id == 'fishbot_simulation'
    assert edges['odom'] == {'map'} and edges['base_link'] == {'odom'}
    assert all(edges[k] == {'base_link'} for k in ('laser', 'imu_link', 'sonar_link', 'wheel_fl'))
    assert len(scan[-1].ranges) == 360 and grid[-1].info.width > 80
    assert 0 in grid[-1].data and max(grid[-1].data) > 0
    wait_for_navigation()
    assert qos['fishbot_bridge'] == ReliabilityPolicy.BEST_EFFORT, qos
    assert qos['fishbot_diagnostics'] == ReliabilityPolicy.RELIABLE, qos
    print('PASS installed physical-topic isolation, diagnostics, wheel TF, SLAM map and Nav2 active',
          flush=True)

    # Allow a complete quiet interval before requesting the current idle token.
    ready = time.monotonic() + .25
    pump(lambda: time.monotonic() >= ready and 25 < state[-1].cycle % 200 < 170, 2., idle=True)
    reply = result(control.call_async(SetBool.Request(data=True)), idle=True)
    assert reply.success and 'nav' in reply.message, reply
    pump(lambda: state[-1].state in (2, 3), 2., idle=True)
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    assert node.count_publishers('/clock') == 1
    assert 0 <= time.monotonic_ns() - ns(goal.pose) < 150000000
    goal.pose.pose.position.x = .55
    goal.pose.pose.orientation.w = 1.
    handle = result(nav.send_goal_async(goal), idle=True)
    assert handle.accepted
    outcome = result(handle.get_result_async(), 25., idle=True)
    assert outcome.status == GoalStatus.STATUS_SUCCEEDED, (outcome, state[-1:])
    assert commanded and any(m.vx > .02 for m in motion)
    assert any(max(j.velocity) > .1 for j in joints)
    position = odom[-1].pose.pose.position
    # Independently compare motion even if the action reports success after TF loss.
    assert math.hypot(position.x - .55, position.y) <= .13 and not leakage, (position, state[-1:])
    assert all(f.faults == 0 for f in state)
    # Require live, advancing map transforms and actual co-sampled measurements.
    samples = {f.sample_us * 1000 for f in state}
    assert all(ns(s) % 1000 == 0 for s in scan)
    shared = samples & base_stamps & set(map(ns, odom)) & set(map(ns, scan)) & set(map(ns, joints))
    assert len(shared) >= 2 and len(map_stamps) >= 2
    print('PASS monotonic simulation clock, co-sampled scan/TF/odom/joints', len(shared))
    assert result(control.call_async(SetBool.Request(data=False))).success
    revoked = time.monotonic_ns() // 1000
    pump(lambda: confirmed('navigation', state, revoked), 2.)
    disabled_at = len(state) - 1
    print(f'PASS Nav2 NavigateToPose goal 0.55 m, odom {odom[-1].pose.pose.position.x:.3f} m, '
          f'{len(motion)} drive frames, revoked, no hardware-topic traffic', flush=True)
    shutdown_navigation()
    assert all(f.disabled and not f.arm_epoch for f in state[disabled_at:])
    # Include the entire revoke and lifecycle interval in diagnostic checks.
    observed = False
    for report in diag:
        observed |= bool(report.values)
        assert report.hardware_id == 'fishbot_simulation'
        if observed:
            assert report.values and report.level == DiagnosticStatus.OK, report
        else:
            assert report.level == DiagnosticStatus.STALE, report
    assert observed
finally:
    child.send_signal(signal.SIGINT)
    try:
        child.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(child.pid, signal.SIGTERM)
        child.wait(timeout=5)
    node.destroy_node()
    rclpy.shutdown()
    assert child.returncode in (0, 130, -signal.SIGINT), child.returncode
