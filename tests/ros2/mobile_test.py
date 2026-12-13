"""WebSocket → production C admission → Humble bridge → C virtual plant → Nav2."""
import asyncio
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import tempfile

from aiohttp import ClientSession
from ament_index_python.packages import get_package_share_directory
import rclpy
from fishbot_interfaces.msg import DriveCommand, Feedback, Permit
from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.qos import qos_profile_sensor_data as best
from std_srvs.srv import SetBool, Trigger

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts'))
from ros_processes import NAV_NODES, check_lifetimes, confirmed, observe


class Peer:
    def __init__(self, socket):
        self.ws = socket
        self.counter = 0
        self.session = self.lease = self.ticket = None
        self.state = {}
        self.nav = {}
        self.seen = set()
        self.map = None
        self.path = []
        self.progress = False

    async def receive(self):
        msg = await self.ws.receive_json(timeout=2.)
        assert msg['v'] == 1 and msg['type'] not in ('FAULT', 'ERROR'), msg
        if 'ticket' in msg:
            self.ticket = msg['ticket']
        if msg['type'] == 'TELEMETRY':
            self.state = msg
        if msg['type'] == 'NAVIGATION':
            self.nav = msg
            if msg['status'] not in self.seen:
                print('NAVIGATION', msg['status'], msg['pose'], flush=True)
            self.seen.add(msg['status'])
            if 'map' in msg:
                self.map = msg['map']
            if msg['path']:
                self.path = msg['path']
            if msg['remaining_m'] is not None and msg['remaining_m'] > 0:
                self.progress = True
        return msg

    async def send(self, op, **values):
        self.counter += 1
        if op != "TIME_SYNC":
            print("REQUEST", op, self.counter, values, time.monotonic_ns() // 1000, flush=True)
        message = dict(v=1, id=self.counter, type=op, **values)
        if self.session:
            message['session'] = self.session
        if op in ('ARM', 'DRIVE', 'NAV_GOAL') or (op == 'TIME_SYNC' and self.ticket):
            message['ticket'] = self.ticket
        if op in ('ARM', 'DRIVE', 'NAV_GOAL', 'NAV_CANCEL', 'RELEASE'):
            message['lease'] = self.lease
        await self.ws.send_json(message)
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline:
            response = await self.receive()
            if response.get('id') == self.counter:
                if op == 'HELLO':
                    self.session = response['session']
                    assert response['simulated']
                    assert response['mode'] == 'ros' and response['navigation'], response
                elif op == 'CLAIM_CONTROL':
                    self.lease = response['lease']
                    assert self.lease > 0
                else:
                    assert response['op'] == op
                return response
        raise AssertionError(('no ACK', op))

    async def wait(self, condition, seconds=3., renew=False):
        limit = time.monotonic() + seconds
        while not condition():
            if time.monotonic() >= limit:
                raise AssertionError((self.state, self.nav.get('status'), self.nav.get('pose')))
            if renew:
                await self.send('TIME_SYNC')
                await asyncio.sleep(.04)
            else:
                await self.receive()

    async def claim(self):
        # The simulator and adapter share CLOCK_MONOTONIC. Consume feedback
        # through the 150 ms handover window, including any quiet-time reset.
        after = time.monotonic_ns() // 1000 + 150_000
        await self.wait(lambda: self.state.get('fresh') and self.state['sample_us'] >= after
                        and self.state['state'] == 'IDLE' and self.state['disabled']
                        and self.state['stationary'] and not self.state['withdrawing']
                        and self.state['owner'] == 'NONE' and not self.state['mine'])
        await self.send('CLAIM_CONTROL')
        await self.wait(lambda: self.state.get('ready') and self.state.get('lease') == self.lease)
        await self.send('TIME_SYNC')


async def result(future, budget=4.):
    end = time.monotonic() + budget
    while not future.done():
        assert time.monotonic() < end, 'graph did not respond'
        await asyncio.sleep(.01)
    return future.result()


async def graph_ready(active):
    end = time.monotonic() + 35.
    while time.monotonic() < end:
        if active.service_is_ready() and (await result(active.call_async(Trigger.Request()), 25.)).success:
            return
        await asyncio.sleep(.1)
    raise AssertionError('Nav2 did not become active')


async def disabled(label, frames, event):
    # DDS observer delivery and websocket delivery are independent. Require
    # both to provide a post-event, advancing, disabled sample.
    limit = time.monotonic() + 2.
    while not confirmed(label, frames, event):
        assert time.monotonic() < limit, (event, frames[-1])
        await asyncio.sleep(.005)


async def shutdown(node, frames):
    stop = node.create_client(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
    readers = [node.create_client(GetState, f'/{name}/get_state') for name in NAV_NODES]
    end = time.monotonic() + 4.
    while not (stop.service_is_ready() and all(c.service_is_ready() for c in readers)):
        assert time.monotonic() < end
        await asyncio.sleep(.02)
    req = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
    assert (await result(stop.call_async(req))).success
    for client in readers:
        reply = await result(client.call_async(GetState.Request()))
        assert reply.current_state.id == State.PRIMARY_STATE_FINALIZED
    event = time.monotonic_ns() // 1000
    await disabled('mobile-finalized', frames, event)


async def exercise(peer, commands, frames, teleop, control, stale):
    await peer.send('HELLO')
    await peer.wait(lambda: peer.map and peer.nav.get('status') == 'IDLE' and peer.nav['pose'], 10.)
    grid = peer.map
    assert grid['width'] * grid['height'] == len(grid['data']) > 4096
    assert max(grid['data']) > 0 and 0 in grid['data']
    print('PASS mobile live occupancy grid', grid['width'], grid['height'], grid['origin'], flush=True)
    await peer.claim()
    await peer.send('NAV_GOAL', x=.77, y=0., yaw=0.)
    await peer.wait(lambda: peer.nav['status'] == 'ACTIVE' and peer.state['state'] == 'RUN'
                    and peer.path and any(c.vx > .02 for c in commands), 6., renew=True)
    assert peer.state['mine'] and peer.state['owner'] == 'ROS_NAVIGATION'
    first = frames[-1].arm_epoch
    assert first
    await peer.send('NAV_CANCEL')
    cancelled_at = time.monotonic_ns() // 1000
    await peer.wait(lambda: peer.nav['status'] == 'CANCELED' and not peer.state['mine']
                    and peer.state['disabled'] and peer.state['sample_us'] > cancelled_at)
    await disabled('mobile-cancel', frames, cancelled_at)
    print('PASS real action cancellation, epoch', first, flush=True)
    await peer.claim()
    for _ in range(4):
        teleop.publish(Twist())
        await asyncio.sleep(.012)
    raced = await result(control.call_async(SetBool.Request(data=True)))
    assert not raced.success and raced.message == 'simulation domain reserved', raced
    print('PASS ROS teleop excluded between claim and ARM', flush=True)
    await peer.send('TIME_SYNC')
    await peer.send('ARM')
    await peer.wait(lambda: peer.state.get('arm_epoch') and peer.state['state'] == 'ARMED')
    epoch = peer.state['arm_epoch']
    assert epoch != first
    sent = time.monotonic_ns() // 1000
    for seq in range(1, 21):
        old = Twist()
        old.linear.x = .1
        stale.publish(old)
        await peer.send('DRIVE', seq=seq, arm_epoch=epoch, vx=-.07, vy=0., wz=0.)
        if seq == 4:
            teleop.publish(Twist())
            raced = control.call_async(SetBool.Request(data=True))
        # Acquire the next ticket halfway through this input period. The
        # second 20 Hz stage must fit inside the original 150 ms lifetime.
        await asyncio.sleep(.025)
        await peer.send("TIME_SYNC")
        await asyncio.sleep(.023)
    assert not (await result(raced)).success
    drives = [c for c in commands if c.issued_us >= sent and c.arm_epoch == epoch]
    assert len(drives) >= 10 and all(c.vx < 0 and c.ttl_ms == 150 for c in drives)
    assert peer.state['state'] == 'RUN' and peer.state['last_seq'] > 0
    assert peer.state['twist'][0] < -.01 and min(peer.state['wheel']) < -.01
    await peer.send('RELEASE')
    event = time.monotonic_ns() // 1000
    await peer.wait(lambda: peer.state['disabled'] and not peer.state['mine']
                    and peer.state['sample_us'] > event)
    await disabled('mobile-manual', frames, event)
    print('PASS manual reverse, foreign teleop denied, stale planner ignored',
          len(drives), 'drives, epoch', epoch, flush=True)
    await peer.claim()
    peer.path = []
    await peer.send('NAV_GOAL', x=.77, y=0., yaw=0.)
    await peer.wait(lambda: peer.nav['status'] == 'ACTIVE' and peer.state['owner'] == 'ROS_NAVIGATION',
                    5., renew=True)
    # No client heartbeat. The planner still publishes. The gateway must
    # withdraw, cancel and not re-admit old planner output after reconnect.
    dropped = time.monotonic_ns() // 1000
    await peer.wait(lambda: peer.nav['status'] == 'CANCELED' and not peer.state['mine']
                    and peer.state['disabled'] and peer.state['sample_us'] > dropped)
    await disabled('mobile-expired', frames, dropped)
    stopped = next(f.sample_us for f in frames if f.sample_us > dropped and f.disabled and not f.arm_epoch)
    assert stopped - dropped < 450000, (dropped, stopped)
    print('PASS mobile navigation stream expired without an explicit cancel, disabled in',
          stopped - dropped, 'us', flush=True)
    await peer.claim()
    peer.path = []
    peer.progress = False
    await peer.send('NAV_GOAL', x=.55, y=0., yaw=0.)
    await peer.wait(lambda: peer.nav['status'] == 'ACTIVE', 4., renew=True)
    await peer.wait(lambda: peer.nav['status'] in ('SUCCEEDED', 'FAULT', 'ABORTED'), 28., renew=True)
    assert peer.nav['status'] == 'SUCCEEDED', (peer.nav['status'], peer.state)
    assert peer.path and peer.progress
    await peer.wait(lambda: peer.state['disabled'] and not peer.state['mine'])
    x, y, angle = peer.nav['pose']
    assert math.hypot(.55 - x, y) < .13
    assert all(not f.faults for f in frames)
    print('PASS mobile Nav2 goal x=0.55, observed pose', x, y, angle,
          'path points', len(peer.path), 'samples', len(frames), flush=True)


async def run_browser(port, graph):
    dest = Path(os.environ['FISHBOT_ROS_BROWSER'])
    assert dest.is_absolute() and not dest.exists(), dest
    env = dict(os.environ, FISHBOT_ROS_URL=f'http://127.0.0.1:{port}/',
               FISHBOT_WEB_EVIDENCE=str(dest))
    browser = await asyncio.create_subprocess_exec('node', 'tests/navigation.mjs',
                                                   cwd='clients/web', env=env)
    try:
        assert await asyncio.wait_for(browser.wait(), 140) == 0
    finally:
        if browser.returncode is None:
            browser.kill()
            await browser.wait()
    assert graph.poll() is None
    for name in ('nav-active.png', 'nav-canceled.png', 'nav-result.png', 'ros.jsonl'):
        assert (dest / name).stat().st_size > 0, name
    print('PASS browser navigation on a fresh installed graph', flush=True)


async def main(browser=False):
    domain = int(os.environ['ROS_DOMAIN_ID'])
    assert 1 <= domain <= 101 and os.environ['ROS_LOCALHOST_ONLY'] == '1'
    base = Path(get_package_share_directory('fishbot_bringup'))
    os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(base / 'config/virtual_dds.xml')
    rclpy.init()
    node = rclpy.create_node('fishbot_mobile_qa')
    frames, commands, leakage = [], [], []
    def feedback(f):
        if not frames or (f.state, f.arm_epoch, f.last_seq) != (
                frames[-1].state, frames[-1].arm_epoch, frames[-1].last_seq):
            print("FEEDBACK", f.sample_us, f.state, f.reason, f.arm_epoch, f.last_seq,
                  f.request_id, f.idle_token, f.disabled, flush=True)
        observe(frames, f)
    node.create_subscription(Feedback, '/sim/fishbot/status', feedback, best)
    def command(channel, c):
        print('DRIVE', channel, c.issued_us, c.seq, c.ttl_ms, c.arm_epoch, c.vx,
              'age', time.monotonic_ns() // 1000 - c.issued_us, flush=True)
        if channel == 'core':
            commands.append(c)
    node.create_subscription(DriveCommand, '/sim/fishbot/drive', lambda c: command('core', c), best)
    node.create_subscription(DriveCommand, '/sim/fishbot/mobile/drive', lambda c: command('mobile', c), best)
    for cls, name in ((Permit, 'permit'), (Feedback, 'status'), (DriveCommand, 'drive')):
        node.create_subscription(cls, '/fishbot/' + name, leakage.append, best)
    active = node.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
    control = node.create_client(SetBool, '/sim/fishbot/enable')
    teleop = node.create_publisher(Twist, '/teleop/cmd_vel', 1)
    stale = node.create_publisher(Twist, '/cmd_vel', 1)
    port = 18700 + domain
    output = tempfile.TemporaryFile()
    graph = subprocess.Popen(['ros2', 'launch', 'fishbot_bringup', 'robot.launch.py',
                              'mode:=simulation', 'stack:=navigation'], start_new_session=True,
                             stdout=output, stderr=subprocess.STDOUT)
    server = subprocess.Popen([sys.executable, '-B', 'integrations/mobile/server.py',
                               '--ros', '--port', str(port)] + ([] if browser else ['--headless']),
                              start_new_session=True)

    async def observe_graph():
        while True:
            for _ in range(3):
                rclpy.spin_once(node, timeout_sec=0.)
            await asyncio.sleep(.004)

    background = asyncio.create_task(observe_graph())
    running = False
    try:
        await graph_ready(active)
        running = True
        assert frames and graph.poll() is None and server.poll() is None
        if browser:
            await run_browser(port, graph)
        else:
            async with ClientSession() as client:
                async with client.ws_connect(f'http://127.0.0.1:{port}/ws') as ws:
                    await exercise(Peer(ws), commands, frames, teleop, control, stale)
    finally:
        server.send_signal(signal.SIGINT)
        try:
            server.wait(timeout=5)
            if running:
                await asyncio.sleep(.5)
                await shutdown(node, frames)
        finally:
            graph.send_signal(signal.SIGINT)
            try:
                graph.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(graph.pid, signal.SIGTERM)
                graph.wait(timeout=5)
            background.cancel()
            try:
                await background
            except asyncio.CancelledError:
                pass
            node.destroy_node()
            rclpy.shutdown()
            output.seek(0)
            text = output.read().decode(errors='replace')
            output.close()
            print(text, flush=True)
            assert graph.returncode in (0, 130, -signal.SIGINT) and not leakage
            starts = check_lifetimes(text)
            for name in NAV_NODES + ('bridge', 'diagnostics', 'simulator', 'lifecycle_manager',
                                     'virtual_slam', 'robot_state_publisher'):
                assert starts[name] == 1, starts
            assert '[ERROR]' not in text, 'launch reported an internal action or process failure'
            assert server.returncode in (0, 130, -signal.SIGINT), server.returncode


if __name__ == '__main__':
    if sys.argv[1:] == ['--browser']:
        asyncio.run(main(browser=True))
    else:
        subprocess.run([sys.executable, '-B', str(Path(__file__).with_name('observe_test.py'))],
                       check=True)
        asyncio.run(main())
        if os.getenv('FISHBOT_ROS_BROWSER'):
            subprocess.run([sys.executable, '-B', __file__, '--browser'], check=True)
        print('PASS mobile integration, physical topic isolation and finalized lifecycle')
