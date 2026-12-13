"""Replay real wire transactions against the independently scheduled C plant."""
import argparse
import asyncio
from contextlib import asynccontextmanager
import json
import os
from pathlib import Path
import secrets
import signal
import socket
import ssl
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

import aiohttp

if not __debug__:
    raise RuntimeError("assertions are required")

SAMPLES = []


class Peer:
    def __init__(self, ws):
        self.ws = ws
        self.id = self.session = self.seq = self.ticket = self.lease = self.epoch = 0
        self.last = {}

    async def expect(self, predicate, timeout=2):
        end = time.monotonic() + timeout
        while end > time.monotonic():
            msg = await self.ws.receive_json(timeout=max(.01, end-time.monotonic()))
            assert msg["v"] == 1 and (not self.session or self.session == msg["session"]), msg
            if "ticket" in msg:
                self.ticket = msg["ticket"]
            if msg["type"] in ("TELEMETRY", "FAULT"):
                assert msg["owner"] != "ROS_TELEOP", "phantom owner during release"
                self.last = msg
            if predicate(msg):
                return msg
        raise AssertionError(("missing feedback", self.last))

    async def request(self, kind, error=None, **kw):
        self.id += 1
        msg = dict(v=1, type=kind, id=self.id, **kw)
        if self.session:
            msg["session"] = self.session
        start = time.monotonic_ns()
        await self.ws.send_json(msg)
        reply = await self.expect(lambda m: m.get("id") == self.id)
        if kind == "DRIVE":
            SAMPLES.append((time.monotonic_ns() - start) / 1000)
        assert reply.get("code") == error, (kind, reply, error)
        if kind == "HELLO":
            self.session = reply["session"]
        if kind == "CLAIM_CONTROL" and not error:
            self.lease = reply["lease"]
        return reply

    async def arm(self):
        if not self.lease:
            await self.request("CLAIM_CONTROL")
        await self.expect(lambda m: m.get("ready"))
        await self.request("ARM", ticket=self.ticket, lease=self.lease)
        s = await self.expect(lambda m: m.get("state") == "ARMED")
        assert s["mine"] and s["arm_epoch"] and s["disabled"]
        self.epoch = s["arm_epoch"]

    async def drive(self, vx=.1, vy=0, wz=0, error=None):
        self.seq += 1
        return await self.request("DRIVE", error, seq=self.seq, arm_epoch=self.epoch,
                                  lease=self.lease, ticket=self.ticket, vx=vx, vy=vy, wz=wz)

    async def open(self):
        self.info = await self.request("HELLO")
        assert self.info["type"] == "DEVICE_INFO"
        return self


class Robot:
    def __init__(self, client, url, proc):
        self.client, self.url, self.proc = client, url, proc
        self.sockets = set()

    async def connect(self):
        self.sockets = {ws for ws in self.sockets if not ws.closed}
        ws = await self.client.ws_connect(self.url)
        self.sockets.add(ws)
        return await Peer(ws).open()

    def usage(self):
        proc = Path("/proc") / str(self.proc.pid)
        return dict(rss_kib=int((proc/"statm").read_text().split()[1]) *
                    os.sysconf("SC_PAGE_SIZE") // 1024,
                    descriptors=len(list((proc/"fd").iterdir())),
                    threads=len(list((proc/"task").iterdir())))


@asynccontextmanager
async def robot(*args, trust=None):
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    proc = await asyncio.create_subprocess_exec(
        sys.executable, "-B", "integrations/mobile/server.py",
        "--headless", "--port", str(port), *args, stdout=asyncio.subprocess.DEVNULL)
    try:
        connector = aiohttp.TCPConnector(ssl=trust) if trust else None
        async with aiohttp.ClientSession(connector=connector) as client:
            scheme = "https" if trust else "http"
            url = f"{scheme}://127.0.0.1:{port}/ws"
            for _ in range(100):
                if proc.returncode is not None:
                    raise AssertionError("server exited")
                try:
                    async with client.get(url) as reply:
                        assert reply.status == 400
                        break
                except aiohttp.ClientConnectorError:
                    await asyncio.sleep(.05)
            else:
                raise AssertionError("server not ready")
            server = Robot(client, url, proc)
            try:
                yield server
            finally:
                await asyncio.gather(*(ws.close() for ws in server.sockets))
    finally:
        if proc.returncode is None:
            proc.send_signal(signal.SIGINT)
        assert await asyncio.wait_for(proc.wait(), 6) == 0


def parked(m):
    return (m.get("disabled") and m.get("stationary") and m.get("state") == "IDLE"
            and not m.get("mine") and m.get("owner") == "NONE")


async def motion(flags, velocity, component, sign):
    async with robot(*flags) as r:
        p = await r.connect()
        await p.arm()
        for _ in range(13):
            await p.drive(*velocity)
            await asyncio.sleep(.05)
        # Wait for the 14th command's matching sample inside its 150 ms window.
        await p.request("TIME_SYNC")
        await p.drive(*velocity)
        state = await p.expect(lambda m: m.get("state") == "RUN" and m.get("last_seq") == p.seq
                               and m.get("arm_epoch") == p.epoch and m["mine"])
        assert not state["disabled"] and state["write_mask"] == 15
        assert state["twist"][component] * sign > .01 and state["pose"][component] * sign > .002
        assert state["battery_v"] is None
        assert state["target"] and any(state["counts"]) and any(state["duty"])
        await p.request("RELEASE", lease=p.lease)
        stopped = await p.expect(parked)
        assert not any(stopped["target"]) and not any(stopped["duty"])
        await p.drive(error="LEASE")
        print("PASS motion", velocity, json.dumps(state), flush=True)


async def duty_limit():
    """Run the real codec, service, mailbox, controller and feedback in SIL."""
    async with robot() as r:
        p = await r.connect()
        assert p.info["max_duty_pct"] == 100
        await p.request("CLAIM_CONTROL")
        await p.expect(lambda m: m.get("ready"))
        await p.request("ARM", "RANGE", ticket=p.ticket, lease=p.lease, duty_pct=101)
        await p.request("TIME_SYNC")
        await p.request("ARM", ticket=p.ticket, lease=p.lease, duty_pct=5)
        armed = await p.expect(lambda m: m.get("state") == "ARMED")
        assert armed["disabled"] and armed["duty_limit_pct"] == 5
        p.epoch = armed["arm_epoch"]
        for _ in range(10):
            await p.drive(vx=.18)
            await asyncio.sleep(.045)
        await p.request("TIME_SYNC")
        await p.drive(vx=.18)
        out = await p.expect(lambda m: m.get("state") == "RUN" and m["last_seq"] == p.seq)
        assert out["duty_limit_pct"] == 5 and out["write_mask"] == 15
        assert all(0 < abs(x) <= .05 for x in out["duty"])
        assert any(abs(x) == .05 for x in out["duty"])
        await p.request("RELEASE", lease=p.lease)
        stopped = await p.expect(parked)
        assert "duty_limit_pct" not in stopped and not any(stopped["duty"])
        print("PASS ARM rejected 101, accepted 5, four PI outputs", out["duty"], "released")
    for pct in (16, 50, 100):
        async with robot() as r:
            p = await r.connect()
            await p.request("CLAIM_CONTROL")
            await p.expect(lambda m: m.get("ready"))
            await p.request("ARM", ticket=p.ticket, lease=p.lease, duty_pct=pct)
            state = await p.expect(lambda m: m.get("state") == "ARMED")
            assert state["duty_limit_pct"] == pct and state["disabled"]
            p.epoch = state["arm_epoch"]
            for _ in range(6):
                await p.drive(vx=.1)
                await asyncio.sleep(.045)
            assert p.last["state"] == "RUN" and p.last["duty_limit_pct"] == pct
            assert all(0 < abs(x) <= pct / 100 for x in p.last["duty"])
            await p.request("RELEASE", lease=p.lease)
            await p.expect(parked)
            print("PASS ARM", pct, "percent, feedback, user velocity and release")


async def transitions(p, count):
    """Time complete request to matching C feedback, including transport."""
    samples = []
    for _ in range(count):
        await p.arm()
        sent = time.monotonic_ns()
        await p.drive()
        run = await p.expect(lambda m: m.get("state") == "RUN" and m.get("last_seq") == p.seq
                             and m.get("arm_epoch") == p.epoch and m["write_mask"] == 15)
        confirmed = time.monotonic_ns()
        await p.request("RELEASE", lease=p.lease)
        await p.expect(lambda m: m.get("state") == "STOP" and m["disabled"]
                       and m["cycle"] > run["cycle"])
        stopped = time.monotonic_ns()
        samples.append([(confirmed - sent) / 1000, (stopped - confirmed) / 1000])
        p.lease = 0
        await p.expect(parked)
    print("PASS RUN and disabled feedback us", json.dumps(samples), flush=True)


async def competition():
    async with robot() as r:
        a, b = await asyncio.gather(r.connect(), r.connect())
        for p in (a, b):
            await p.ws.send_json(dict(v=1, id=2, session=p.session, type="CLAIM_CONTROL"))
            p.id = 2
        replies = await asyncio.gather(*(p.expect(lambda m: m.get("id") == 2) for p in (a, b)))
        assert sorted(m["type"] for m in replies) == ["ACK", "ERROR"]
        if replies[0]["type"] == "ERROR":
            a, b = b, a
            replies.reverse()
        assert replies[1]["code"] == "BUSY"
        a.lease = replies[0]["lease"]
        await a.arm()
        await a.drive()
        await a.expect(lambda m: m.get("state") == "RUN")
        await b.request("RELEASE", "LEASE", lease=a.lease)
        await b.request("STOP")
        await a.expect(parked)
        await a.drive(error="LEASE")
        await b.arm()
        await b.drive()
        moving = await b.expect(lambda m: m.get("state") == "RUN")
        await b.ws.close()
        await a.expect(lambda m: m.get("state") == "STOP" and m["disabled"]
                       and m["cycle"] > moving["cycle"])
        await a.expect(parked)
        c = await r.connect()
        assert c.session != b.session
        await c.ws.send_json(dict(v=1, id=42, type="CLAIM_CONTROL", session=b.session))
        await c.expect(lambda m: m.get("code") == "SESSION")
        await c.arm()
        await c.drive()
        await c.expect(lambda m: m.get("state") == "RUN")
        await c.expect(lambda m: m.get("state") == "STOP" and m["disabled"], .4)
        await c.expect(parked)
        print("PASS concurrent claims, foreign release, STOP, disconnect and timeout")


async def tls_contract():
    with TemporaryDirectory() as directory:
        cert, private, key = (Path(directory)/p for p in ("cert.pem", "server.key", "pair"))
        key.write_text(secrets.token_hex(16))
        subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "1",
                        "-subj", "/CN=FishBot Test", "-addext", "subjectAltName=IP:127.0.0.1",
                        "-keyout", private, "-out", cert], check=True, stderr=subprocess.PIPE)
        trust = ssl.create_default_context(cafile=str(cert))
        async with robot("--cert", str(cert), "--tls-key", str(private), "--key-file", str(key),
                         trust=trust) as r:
            async with aiohttp.ClientSession() as unknown:
                try:
                    await unknown.ws_connect(r.url)
                    raise AssertionError("untrusted connection")
                except aiohttp.ClientConnectorCertificateError:
                    pass
            for origin in ("http://localhost", "https://example.org"):
                try:
                    await r.client.ws_connect(r.url, origin=origin)
                    raise AssertionError("accepted foreign origin")
                except aiohttp.WSServerHandshakeError as denied:
                    assert denied.status == 403
            ws = await r.client.ws_connect(r.url, origin=r.url.removesuffix("/ws"))
            r.sockets.add(ws)
            peer = await Peer(ws).open()
            await peer.request("CLAIM_CONTROL", "AUTH")
            await peer.request("AUTH", key=key.read_text())
            await peer.arm()
            await peer.request("STOP")
            await peer.expect(parked)
    print("PASS WSS trust, origin and pairing on loopback")


async def rejection():
    async with robot() as r:
        for size in (511, 512, 513):
            async with r.client.ws_connect(r.url) as ws:
                await ws.send_str(json.dumps(dict(v=1, id=1, type="HELLO")).ljust(size))
                msg = await ws.receive(timeout=1)
                if size == 513:
                    assert msg.type == aiohttp.WSMsgType.CLOSE and msg.data == 1009, msg
                else:
                    assert msg.json()["type"] == "DEVICE_INFO"
        print("PASS WebSocket 511/512 accepted and 513 refused")
    async with robot("--differential") as r:
        a = await r.connect()
        await a.request("CLAIM_CONTROL")
        await a.expect(lambda m: m.get("ready"))
        old = a.ticket
        await asyncio.sleep(.17)
        await a.request("ARM", "EXPIRED", ticket=old, lease=a.lease)
        await a.request("TIME_SYNC")
        await a.request("ARM", ticket=a.ticket, lease=a.lease)
        a.epoch = (await a.expect(lambda m: m.get("state") == "ARMED"))["arm_epoch"]
        await a.drive(vy=.02, error="LIMIT")
        await a.expect(parked)
        b = await r.connect()
        await b.arm()
        await b.drive()
        b.seq -= 1
        await b.drive(error="SEQUENCE")
        await b.expect(parked)
        await b.request("NAV_GOAL", "LEASE", lease=b.lease, ticket=b.ticket, x=0, y=0, yaw=0)
        print("PASS aged ticket, kinematics, duplicate drive and stale lease")
    async with robot("--observe") as r:
        a = await r.connect()
        assert not a.info["motion"] and not a.info["commissioned"]
        await a.request("CLAIM_CONTROL", "OBSERVE_ONLY")
        await a.expect(parked)
        assert a.info["simulated"] and a.last["counts"] is not None
        assert all(a.last[k] is None for k in ("pose", "twist", "target", "wheel"))
        assert not any(a.last["duty"])
        print("PASS observe only and zero output")
    with TemporaryDirectory() as td:
        path = Path(td)/"test"
        path.write_text(secrets.token_hex(16))
        async with robot("--key-file", str(path)) as r:
            a = await r.connect()
            await a.request("CLAIM_CONTROL", "AUTH")
            await a.request("AUTH", "AUTH", key="invalid")
            await a.request("AUTH", key=path.read_text())
            await a.arm()
            await a.request("STOP")
            await a.expect(parked)
            print("PASS pairing required and authenticated arm")
    async with robot("--fault", "sensors") as r:
        a = await r.connect()
        await a.expect(parked)
        assert a.last["gyro"] is None and a.last["range_m"] is None
        print("PASS missing sensors reported as null")


async def fault(name, reason):
    async with robot("--fault", name) as r:
        a = await r.connect()
        await a.arm()
        await a.drive()
        if name == "stall":
            # Keep the 150 ms command valid through the 300 ms stall window.
            # Finish sending before fault revocation can race the last DRIVE.
            start = time.monotonic()
            for step in range(1, 6):
                await asyncio.sleep(max(0, start + step * .05 - time.monotonic()))
                await a.request("TIME_SYNC")
                await a.drive()
        if name == "off":
            await a.expect(lambda m: m.get("state") == "RUN")
            await asyncio.sleep(.04)
            await a.request("STOP")
        state = a.last if a.last.get("state") == "FAULT" else await a.expect(
            lambda m: m.get("state") == "FAULT")
        assert state["reason"] == reason and state["faults"], state
        if name == "stall":
            assert state["failed_wheel"] == 1 and state["disabled"] and not state["mine"], state
            await a.drive(error="LEASE")
        if name == "off":
            assert not state["disabled"] and state["off_failed"] and state["off_failures"]
        next_state = await a.expect(lambda m: m.get("state") == "FAULT")
        assert next_state["reason"] == reason and not next_state["mine"]
        print("PASS fault", name, json.dumps(next_state), flush=True)


async def stability(count, duration):
    async with robot() as r:
        seen = set()
        for i in range(count):
            a = await r.connect()
            if i == 0:
                old = a.session
            assert a.session not in seen
            seen.add(a.session)
            if i == 1:
                await a.ws.send_json(dict(v=1, session=old, id=2, type="CLAIM_CONTROL"))
                await a.expect(lambda m: m.get("code") == "SESSION")
            await a.ws.close()
            if i % 100 == 99:
                print("reconnect", i+1, r.usage(), flush=True)
        a, b, c, d = await asyncio.gather(*(r.connect() for _ in range(4)))
        try:
            await r.connect()
            raise AssertionError("fifth peer was admitted")
        except aiohttp.WSServerHandshakeError as e:
            assert e.status == 503
        for p in (b, c, d):
            await p.ws.close()
        await a.expect(parked)
        initial = r.usage()
        start, report = time.monotonic(), 0
        while time.monotonic() - start < duration:
            await a.request("TIME_SYNC")
            await a.expect(parked)
            if time.monotonic() - start >= report:
                print("elapsed_s", round(time.monotonic()-start, 3), r.usage(), flush=True)
                report += 60
                if duration >= 60:
                    await transitions(a, 1)
        final = r.usage()
        assert final["descriptors"] <= initial["descriptors"] and final["threads"] == initial["threads"]
        assert final["rss_kib"] <= initial["rss_kib"] + 4096
        print("PASS connections", count, "elapsed_s", round(time.monotonic()-start, 3), final)


async def main(opts):
    if not opts.only_stability:
        await duty_limit()
        for flags, v, axis, sign in [
            (["--differential"], (.1, 0, .18), 0, 1), ([], (-.1, 0, 0), 0, -1),
            ([], (0, 0, .35), 2, 1), ([], (0, .08, 0), 1, 1),
            (["--load", ".2", "--jitter", "300"], (.07, -.06, .1), 1, -1)]:
            await motion(flags, v, axis, sign)
        async with robot() as r:
            await transitions(await r.connect(), 20)
        await competition()
        await rejection()
        await tls_contract()
        for name, code in [("feedback", 7), ("write", 10), ("off", 11), ("timing", 6), ("stall", 8)]:
            await fault(name, code)
        SAMPLES.sort()
        print("DRIVE roundtrip us", len(SAMPLES),
              {p: SAMPLES[(len(SAMPLES) * p - 1)//100] for p in (50, 95, 99, 100)})
    await stability(opts.reconnect, opts.seconds)
    print("PASS Mobile v1 production loop")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--reconnect", type=int, default=1000)
    parser.add_argument("--seconds", type=float, default=2)
    parser.add_argument("--only-stability", action="store_true")
    options = parser.parse_args()
    if options.reconnect < 1 or options.seconds < 0:
        parser.error("positive connection count and nonnegative duration required")
    asyncio.run(main(options))
