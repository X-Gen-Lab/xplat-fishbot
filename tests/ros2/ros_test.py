"""Run the installed bridge and robot_state_publisher on a private, localhost-only DDS graph."""
import math
import os
import signal
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data as best
from geometry_msgs.msg import Twist
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from sensor_msgs.msg import Imu, Range
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage
from fishbot_interfaces.msg import Feedback, DriveCommand, Permit

assert os.environ['ROS_LOCALHOST_ONLY'] == '1' and 1 <= int(os.environ['ROS_DOMAIN_ID']) <= 101
rclpy.init()
node = rclpy.create_node('fishbot_qa')
status = node.create_publisher(Feedback, '/fishbot/status', best)
manual = node.create_publisher(Twist, '/teleop/cmd_vel', 1)
nav = node.create_publisher(Twist, '/nav/cmd_vel', 1)
motion, auth, odom, imu, sonar, tf = [], [], [], [], [], []
reports = []
for typ, topic, target in [(DriveCommand, '/fishbot/drive', motion), (Permit, '/fishbot/permit', auth),
                           (Odometry, '/odom', odom), (Imu, '/imu/data_raw', imu),
                           (Range, '/range', sonar), (TFMessage, '/tf', tf),
                           (DiagnosticArray, '/diagnostics', reports)]:
    node.create_subscription(typ, topic, target.append, best)
service = node.create_client(SetBool, '/fishbot/enable')
child = subprocess.Popen(['ros2', 'launch', 'fishbot_bringup', 'robot.launch.py'], start_new_session=True)
covariance = [.02, .001, 0., .001, .01, .002, 0., .002, .005]
frame = Feedback(session_id=9, state=1, idle_token=123, disabled=True, commissioned=False,
                 pose_cov=covariance, twist_cov=covariance,
                 odom_valid=True, pose=[1., 2., math.pi/2], range_m=.5)
zero = Twist()
move = Twist()
move.linear.x = .1


def pump(seconds, command=None, send=True):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        t = time.time_ns() // 1000
        frame.cycle += 1
        frame.imu_seq = frame.sonar_seq = frame.cycle
        frame.sample_us = frame.sonar_us = frame.imu_us = t
        if send:
            status.publish(frame)
        if command is not None:
            manual.publish(command)
        until = time.monotonic() + .015
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.002)


def access(yes):
    future = service.call_async(SetBool.Request(data=yes))
    rclpy.spin_until_future_complete(node, future, timeout_sec=1.)
    assert future.done()
    return future.result().success


try:
    assert service.wait_for_service(timeout_sec=9.)
    pump(.45, zero)
    assert odom and tf and imu and sonar
    assert odom[-1].child_frame_id == 'base_link' and odom[-1].pose.pose.position.x == 1
    assert odom[-1].pose.covariance[14] == 1.e6
    assert abs(odom[-1].twist.covariance[11] - .002) < 1.e-6
    assert imu[-1].orientation_covariance[0] == -1 and abs(sonar[-1].range - .5) < .001
    assert not access(True)
    assert reports and reports[-1].status[0].level == DiagnosticStatus.WARN
    print('PASS ROS installed launch, odometry, TF, IMU, Range and disabled default')
    frame.commissioned = True
    pump(.1, move)
    assert not access(True)
    pump(.1, zero)
    assert access(True)
    pump(.05)
    assert auth[-1].enable and auth[-1].idle_token == 123 and not motion
    frame.state, frame.arm_epoch, frame.request_id, frame.idle_token = 2, 2, auth[-1].request_id, 0
    pump(.07)
    assert not motion
    pump(.12, move)
    assert motion and motion[-1].arm_epoch == 2 and abs(motion[-1].vx - .1) < 1.e-5
    frame.state, frame.disabled = 3, False
    pump(.09, move)
    assert all(a.seq < b.seq and a.issued_us < b.issued_us for a,b in zip(motion, motion[1:]))
    nav.publish(move)
    pump(.35)
    assert not auth[-1].enable and not auth[-2].enable
    n = len(motion)
    pump(.08, move)
    assert len(motion) == n
    print('PASS ROS zero proof, matching acknowledgement, latest source, timeout, repeat revoke')
    frame.state, frame.arm_epoch, frame.disabled, frame.idle_token = 1, 0, True, 124
    pump(.1, zero)
    assert access(True)
    pump(.05)
    frame.state, frame.arm_epoch, frame.request_id, frame.idle_token = 2, 3, auth[-1].request_id, 0
    pump(.06)
    pump(.1, move)
    assert len(motion) > n and motion[-1].arm_epoch == 3
    frame.session_id = 10
    pump(.1, move)
    assert not auth[-1].enable
    frame.imu_status = frame.sonar_status = 1
    frame.odom_valid = False
    pump(.1)
    lengths = tuple(map(len, (imu, sonar, odom, motion)))
    pump(.2, move)
    assert lengths == tuple(map(len, (imu, sonar, odom, motion)))
    assert access(False)
    print('PASS ROS new session rejects stale motion, invalid sensors and odometry suppressed')
    frame.state, frame.faults = 5, 1
    frame.reason, frame.fault_write_mask = 10, 3
    frame.off_failed, frame.off_failures, frame.timing_faults = False, 7, 2
    pump(.25)
    assert reports[-1].status[0].level == DiagnosticStatus.ERROR
    assert not access(True)
    pump(.35, send=False)
    assert reports[-1].status[0].level == DiagnosticStatus.STALE
    assert ('faults', '1') in [(kv.key, kv.value) for kv in reports[-1].status[0].values]
    facts = {kv.key: kv.value for kv in reports[-1].status[0].values}
    assert facts['reason'] == '10' and facts['fault_write_mask'] == '3'
    assert facts['off_failed'] == 'False' and facts['off_failures'] == '7'
    assert facts['timing_faults'] == '2'
    pump(.25)
    again = reports[-1].status[0]
    assert again.level == DiagnosticStatus.ERROR and not access(True)
    restored = {kv.key: kv.value for kv in again.values}
    assert int(restored['cycle']) > int(facts['cycle'])
    assert all(restored[k] == facts[k] for k in ('reason', 'faults', 'off_failures', 'timing_faults'))
    print('PASS stale diagnostics recover with advancing fault evidence and disabled access')
    print('PASS diagnostic observation, fault and stale states with preserved fault count')
finally:
    child.send_signal(signal.SIGINT)
    try:
        child.wait(timeout=6)
    except subprocess.TimeoutExpired:
        os.killpg(child.pid, signal.SIGTERM)
        child.wait(timeout=3)
    assert child.returncode in (0, 130, -signal.SIGINT), child.returncode
    node.destroy_node()
    rclpy.shutdown()
