"""Linux transport, loopback unless explicitly bound to a private TLS address. All protocol and motion decisions stay in C."""
import argparse
import asyncio
import ctypes as ct
from ipaddress import IPv4Address, IPv4Network
import json
import ssl
from pathlib import Path
import time

from aiohttp import web, WSMsgType

ROOT = Path(__file__).resolve().parents[2]
FAULTS = ("none", "feedback", "write", "off", "timing", "stall", "sensors")


def micros():
    return time.monotonic_ns() // 1000


class Service:
    def __init__(self, args):
        self.lib = lib = ct.CDLL(str(ROOT / "build/mobile-host/libfishbot.so"))
        lib.fb_host_start.argtypes = [ct.c_uint, ct.c_char_p, ct.c_uint, ct.c_double,
                                      ct.c_uint, ct.c_uint]
        lib.fb_host_start.restype = ct.c_int
        lib.fb_host_stop.argtypes = []
        lib.fb_host_stop.restype = None
        lib.fb_mobile_frame.argtypes = [ct.c_uint, ct.c_char_p, ct.c_size_t,
                                        ct.c_uint64, ct.c_char_p]
        lib.fb_mobile_poll.argtypes = [ct.c_uint, ct.c_uint64, ct.c_char_p]
        lib.fb_mobile_frame.restype = lib.fb_mobile_poll.restype = ct.c_size_t
        lib.fb_mobile_close.argtypes = [ct.c_uint]
        lib.fb_mobile_close.restype = None
        self.key = args.key_file.read_bytes().rstrip(b"\r\n") if args.key_file else None
        if self.key is not None and (not 16 <= len(self.key) <= 64 or any(
                b < 32 or b > 126 or b in (34, 92) for b in self.key)):
            raise ValueError("pairing key must be 16–64 visible ASCII characters")
        flags = (args.observe | (args.differential << 1) | (args.ros << 2) |
                 (args.lan << 3) | (args.ros_observe << 4))
        if lib.fb_host_start(flags, self.key, args.seed, args.load, args.jitter,
                             FAULTS.index(args.fault)):
            raise RuntimeError("C control worker failed to start")
        self.peers = {}
        self.lan = args.lan
        hosts = [args.bind] if self.lan else [args.bind, "localhost"]
        self.addresses = {f"{host}:{args.port}" for host in hosts}
        if args.port == (443 if args.cert else 80):
            self.addresses.update(hosts)
        self.page = None if args.headless else (ROOT / "clients/web/dist/index.html").read_bytes()
        self.gateway = None
        if args.ros:
            from integrations.ros.gateway import Gateway
            self.gateway = Gateway(lib, observe=True) if args.ros_observe else Gateway(lib)

    async def index(self, request):
        if request.host not in self.addresses or self.page is None:
            raise web.HTTPNotFound()
        return web.Response(body=self.page, content_type="text/html", charset="utf-8",
                            headers={"Cache-Control": "no-store", "X-Frame-Options": "DENY",
                                     "Referrer-Policy": "no-referrer",
                                     "X-Content-Type-Options": "nosniff"})

    async def socket(self, request):
        origin = request.headers.get("Origin")
        if (request.host not in self.addresses or (self.lan and not origin) or
                (origin and origin != f"{request.scheme}://{request.host}")):
            raise web.HTTPForbidden()
        slot = next((i for i in range(4) if i not in self.peers), None)
        if slot is None:
            raise web.HTTPServiceUnavailable()
        # aiohttp rejects sizes >= max_msg_size. The C limit is inclusive.
        ws = web.WebSocketResponse(max_msg_size=513, heartbeat=4, timeout=.25,
                                   compress=False, writer_limit=4096)
        self.peers[slot] = None
        try:
            await ws.prepare(request)
            transport = request.transport
            self.peers[slot] = (ws, transport)
            out = ct.create_string_buffer(2048)
            since = micros()
            count = 0
            async for msg in ws:
                now = micros()
                if now - since >= 1000000:
                    since, count = now, 0
                count += 1
                if (msg.type != WSMsgType.TEXT or count > 100 or
                        transport.get_write_buffer_size() > 8192):
                    break
                frame = msg.data.encode()
                n = self.lib.fb_mobile_frame(slot, frame, len(frame), now, out)
                if not n:
                    break
                await asyncio.wait_for(ws.send_str(out.raw[:n].decode()), timeout=.05)
        except (ConnectionError, asyncio.TimeoutError):
            pass
        finally:
            self.lib.fb_mobile_close(slot)
            self.peers.pop(slot, None)
            if ws.prepared:
                await ws.close()
        return ws

    async def run(self):
        out = ct.create_string_buffer(2048)
        next_map = 0
        while True:
            if self.gateway:
                self.gateway.tick()
            navigation = None
            if self.gateway and self.peers and micros() >= next_map:
                message = self.gateway.telemetry()
                if message is not None:
                    navigation = json.dumps(message, allow_nan=False, separators=(",", ":"))
                next_map = micros() + 100000
            # Never buffer old telemetry. A slow peer loses its stream.
            for slot, peer in list(self.peers.items()):
                if not peer or self.peers.get(slot) is not peer:
                    continue
                ws, transport = peer
                n = self.lib.fb_mobile_poll(slot, micros(), out)
                if ws.closed or transport.get_write_buffer_size() > 4096:
                    continue
                try:
                    if n:
                        await asyncio.wait_for(ws.send_str(out.raw[:n].decode()), .02)
                    if (navigation and len(navigation) <= 524288 and
                            not transport.get_write_buffer_size()):
                        await asyncio.wait_for(ws.send_str(navigation), .02)
                except (ConnectionError, asyncio.TimeoutError):
                    if self.peers.get(slot) is peer:
                        self.lib.fb_mobile_close(slot)
                        transport.close()
            await asyncio.sleep(.01)

    async def lifetime(self, app):
        await asyncio.sleep(.15)
        task = asyncio.create_task(self.run())
        try:
            yield
        finally:
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
            finally:
                self.lib.fb_host_stop()
                if self.gateway:
                    self.gateway.close()

    async def shutdown(self, app):
        for slot, peer in list(self.peers.items()):
            if peer and self.peers.get(slot) is peer:
                self.lib.fb_mobile_close(slot)
                await peer[0].close(code=1001)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--bind", default="127.0.0.1", help="explicit RFC 1918 IPv4 requires TLS and pairing")
    parser.add_argument("--cert", type=Path, help="trusted PEM server chain")
    parser.add_argument("--tls-key", type=Path, help="corresponding PEM key outside the product")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--load", type=float, default=0)
    parser.add_argument("--jitter", type=int, default=0, help="sample jitter, microseconds")
    parser.add_argument("--fault", choices=FAULTS, default="none")
    parser.add_argument("--observe", action="store_true")
    parser.add_argument("--differential", action="store_true")
    ros = parser.add_mutually_exclusive_group()
    ros.add_argument("--ros", action="store_true", help="use the local DDS simulation")
    ros.add_argument("--ros-observe", action="store_true", help="read-only physical ROS feedback")
    parser.add_argument("--headless", action="store_true", help="protocol only, without assets")
    parser.add_argument("--key-file", type=Path)
    args = parser.parse_args()
    if args.ros_observe:
        args.ros = args.observe = True
    if not (1 <= args.port <= 65535 and 0 < args.seed < 2**32 and
            0 <= args.load <= .65 and 0 <= args.jitter <= 1000):
        parser.error("outside port, seed or SIL envelope")
    if args.ros and (args.fault != "none" or args.load or args.jitter):
        parser.error("local SIL options cannot configure the external ROS graph")
    args.lan = args.bind != "127.0.0.1"
    if args.lan:
        try:
            address = IPv4Address(args.bind)
        except ValueError:
            parser.error("choose a private IPv4 interface")
        if not any(address in IPv4Network(net) for net in
                   ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")):
            parser.error("wildcard and public interfaces are prohibited")
    if bool(args.cert) != bool(args.tls_key) or (args.cert or args.lan) and not (
            args.key_file and args.cert and args.tls_key):
        parser.error("TLS/LAN requires --cert, --tls-key and --key-file")
    tls = None
    if args.cert:
        tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        tls.minimum_version = ssl.TLSVersion.TLSv1_2
        tls.load_cert_chain(args.cert, args.tls_key)
    service = Service(args)
    app = web.Application(client_max_size=512)
    app.router.add_get("/", service.index)
    app.router.add_get("/ws", service.socket)
    app.cleanup_ctx.append(service.lifetime)
    app.on_shutdown.append(service.shutdown)
    web.run_app(app, host=args.bind, ssl_context=tls, port=args.port, access_log=None,
                shutdown_timeout=1, handler_cancellation=True, backlog=8)


if __name__ == "__main__":
    main()
