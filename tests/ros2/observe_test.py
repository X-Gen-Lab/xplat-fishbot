"""Isolated DDS fixture for UTC display, expiry, faults and zero control writers."""
import asyncio
import os
import signal
import subprocess
import sys
import time

import rclpy
from aiohttp import ClientSession
from fishbot_interfaces.msg import Feedback
from rclpy.qos import qos_profile_sensor_data as best

from integrations.ros.gateway import ObservationClock
from integrations.ros.fields import Sample


def clock_boundaries():
    clock = ObservationClock()
    us, utc = 500000, 1700000000000000
    for age, valid in ((-1, False), (0, True), (109999, True), (110000, False)):
        sample = Sample(sample_us=utc-age, imu_us=utc-1000, sonar_us=utc+1)
        assert clock.project(sample, us, utc, us) == valid
        if valid:
            assert sample.sample_us == us-age-40000
            assert sample.imu_us == us-41000 and sample.sonar_us == 0
    assert not clock.project(Sample(sample_us=utc), us, utc, us+1001)
    shifted = utc - 20001
    assert not clock.project(Sample(sample_us=shifted), us, shifted, us)
    assert clock.project(Sample(sample_us=shifted), us, shifted, us)
    print('PASS UTC upper age and uncertainty, future, sampling span and clock discontinuity')


async def run():
    domain = int(os.environ['ROS_DOMAIN_ID'])
    assert 1 <= domain <= 101 and os.environ['ROS_LOCALHOST_ONLY'] == '1'
    rclpy.init()
    node = rclpy.create_node('fishbot_observe_qa')
    topic = '/fishbot/status'
    before = time.monotonic()
    while time.monotonic() - before < .35:
        rclpy.spin_once(node, timeout_sec=.01)
    assert not node.count_publishers(topic) and not node.count_subscribers(topic)
    pub = node.create_publisher(Feedback, topic, best)
    port = 18800 + domain
    server = subprocess.Popen([sys.executable, '-B', 'integrations/mobile/server.py',
                               '--ros-observe', '--headless', '--port', str(port)],
                              start_new_session=True)
    # A synthetic reported commission must never enable an observer.
    f = Feedback(session_id=23, state=1, commissioned=True, disabled=True, idle_token=7,
                 odom_valid=True, sonar_status=1, imu_status=1)
    enabled = True

    async def producer():
        while True:
            if enabled:
                f.cycle += 1
                f.sample_us = time.time_ns() // 1000
                pub.publish(f)
            rclpy.spin_once(node, timeout_sec=0.)
            await asyncio.sleep(.02)

    async def until(test):
        end = time.monotonic() + 3
        while time.monotonic() < end:
            msg = await ws.receive_json(timeout=2.)
            assert msg['type'] != 'NAVIGATION'
            if test(msg):
                return msg
        raise AssertionError('missing observation')

    task = asyncio.create_task(producer())
    try:
        end = time.monotonic() + 10
        while not node.count_subscribers(topic):
            assert time.monotonic() < end and server.poll() is None
            await asyncio.sleep(.05)
        await asyncio.sleep(.25)
        async with ClientSession() as client:
            async with client.ws_connect(f'http://127.0.0.1:{port}/ws') as ws:
                await ws.send_json(dict(v=1, type='HELLO', id=1))
                hello = await until(lambda msg: msg.get('id') == 1)
                assert not hello['simulated']
                assert hello['mode'] == 'ros' and not hello['motion'] and not hello['navigation']
                idle = await until(lambda m: m.get('state') == 'IDLE' and m['fresh'])
                assert idle['commissioned'] and idle['disabled'] and idle['target'] is None
                assert idle['gyro'] is None and idle['range_m'] is None
                for request, op in enumerate(('CLAIM_CONTROL', 'STOP'), 2):
                    await ws.send_json(dict(v=1, type=op, session=hello['session'], id=request))
                    reply = await until(lambda m: m.get('id') == request)
                    assert reply['type'] == 'ERROR' and reply['code'] == 'OBSERVE_ONLY', reply
                enabled = False
                stale = await until(lambda m: m.get('state') == 'STALE')
                assert not stale['fresh'] and stale['pose'] is None
                f.session_id, f.state, f.faults, f.reason = 0, 5, 1, 11
                f.disabled, f.commissioned, f.odom_valid = False, False, False
                f.off_failed, f.off_failures, f.idle_token = True, 3, 0
                enabled = True
                fault = await until(lambda m: m.get('state') == 'FAULT')
                assert fault['fresh'] and not fault['disabled'] and fault['off_failures'] == 3
                assert fault['reason'] == 11 and fault['off_failed']
                for path in ('/fishbot/drive', '/fishbot/permit', '/cmd_vel', '/teleop/cmd_vel',
                             '/sim/fishbot/mobile/drive', '/sim/fishbot/mobile/permit',
                             '/sim/fishbot/mobile/navigation', '/sim/fishbot/mobile/heartbeat',
                             '/sim/fishbot/mobile/active'):
                    assert node.count_publishers(path) == 0, path
                print('PASS read-only UTC synthetic DDS feedback, stale recovery, pre-admission off fault')
    finally:
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
        server.send_signal(signal.SIGINT)
        server.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        assert server.returncode in (0, 130, -signal.SIGINT), server.returncode


if __name__ == '__main__':
    clock_boundaries()
    asyncio.run(run())
