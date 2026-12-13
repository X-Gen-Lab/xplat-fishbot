"""Humble DDS peer for a zero-only Linux session, isolated from all drivers."""
import subprocess
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from fishbot_interfaces.msg import DriveCommand, Feedback, Permit

rclpy.init()
node = rclpy.create_node("fishbot_loopback_peer")
permit = node.create_publisher(Permit, "/fishbot/permit", 2)
drive = node.create_publisher(DriveCommand, "/fishbot/drive", qos_profile_sensor_data)
seen = {1001: 0, 1002: 0}


def receive(status):
    assert status.session_id in seen and status.disabled and not status.commissioned
    assert status.pose_cov[0] == .125 and status.cycle == 123 and status.range_m == 1.25
    assert abs(time.time_ns() // 1000 - status.sample_us) < 500000
    if not seen[status.session_id]:
        print("First feedback", status.session_id, "elapsed", time.monotonic() - start, flush=True)
    seq = seen[status.session_id] = seen[status.session_id] + 1
    now = time.time_ns() // 1000
    permit.publish(Permit(session_id=status.session_id, request_id=31, issued_us=now,
                          enable=bool(seq % 2)))
    drive.publish(DriveCommand(session_id=status.session_id, seq=42, issued_us=now,
                               ttl_ms=150))


node.create_subscription(Feedback, "/fishbot/status", receive, qos_profile_sensor_data)
# Create the DDS observer before the client starts its two timed sessions.
start = time.monotonic()
try:
    with open("client.log", "xb") as log, subprocess.Popen(
            ["timeout", "28", sys.argv[1]], stdout=log, stderr=subprocess.STDOUT) as client:
        deadline = start + 27
        while time.monotonic() < deadline and seen[1002] < 70:
            rclpy.spin_once(node, timeout_sec=.1)
    if client.returncode:
        raise RuntimeError(f"loopback client exited with {client.returncode}, received {seen}")
finally:
    node.destroy_node()
    rclpy.shutdown()
assert min(seen.values()) >= 70, seen
print("PASS Humble DDS via XRCE Agent, two synchronized sessions", seen)
