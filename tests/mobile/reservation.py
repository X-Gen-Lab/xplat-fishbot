"""Two independent Linux service instances read asynchronous synthetic DDS samples."""
import ctypes as ct
import json
import os
from pathlib import Path
import shutil
import socket
import tempfile
import time

from integrations.ros.fields import Sample


def now():
    return time.monotonic_ns() // 1000


class Reader:
    def __init__(self, path):
        self.lib = lib = ct.CDLL(str(path))
        lib.fb_host_start.argtypes = [ct.c_uint, ct.c_char_p, ct.c_uint, ct.c_double, ct.c_uint, ct.c_uint]
        lib.fb_external_feedback.argtypes = [ct.POINTER(Sample), ct.c_size_t]
        lib.fb_external_feedback.restype = ct.c_bool
        lib.fb_mobile_frame.argtypes = [ct.c_uint, ct.c_char_p, ct.c_size_t, ct.c_uint64, ct.c_char_p]
        lib.fb_mobile_frame.restype = ct.c_size_t
        lib.fb_external_open.argtypes = [ct.c_bool]
        lib.fb_external_open.restype = lib.fb_host_stop.restype = None
        assert lib.fb_host_start(4, None, 42, 0, 0, 0) == 0
        lib.fb_external_open(False)
        self.counter = 0
        self.session = self.request("HELLO")["session"]

    def request(self, op, **fields):
        self.counter += 1
        if op != "HELLO":
            fields["session"] = self.session
        data = json.dumps(dict(v=1, type=op, id=self.counter, **fields)).encode()
        out = ct.create_string_buffer(2048)
        assert self.lib.fb_mobile_frame(0, data, len(data), now(), out)
        return json.loads(out.value)

    def feed(self, cycle, token, stamp):
        msg = Sample(sample_us=stamp, session_id=123, cycle=cycle, state=1 if token else 4,
                     idle_token=token, odom_valid=True, disabled=True, commissioned=True)
        assert self.lib.fb_external_feedback(ct.byref(msg), ct.sizeof(msg))


def verify():
    # Private to the test child. Do not interfere with an occupied domain.
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as probe:
        for domain in range(101, 0, -1):
            try:
                probe.bind(f"\0fishbot.sim.v1.{domain}")
            except OSError:
                continue
            os.environ["ROS_DOMAIN_ID"] = str(domain)
            break
        else:
            raise AssertionError("no isolated simulation domain")
    with tempfile.TemporaryDirectory() as temp:
        a, b = [Reader(shutil.copyfile("build/mobile-host/libfishbot.so", Path(temp)/name))
                for name in ("one.so", "two.so")]
        try:
            start = now() - 125000
            for i in range(7):
                for peer in (a, b):
                    peer.feed(i+1, 42, start + i*20000)
            first = a.request("CLAIM_CONTROL")["lease"]
            assert b.request("CLAIM_CONTROL")["code"] == "BUSY"
            for peer in (a, b):
                peer.feed(8, 43, now())
            assert a.request("RELEASE", lease=first)["type"] == "ACK"
            for cycle in range(9, 19):
                time.sleep(.02)
                for peer in (a, b):
                    peer.feed(cycle, 43, now())
            assert b.request("CLAIM_CONTROL")["code"] == "BUSY"
            # The old token must not donate its quiet time to the first new one.
            for peer in (a, b):
                peer.feed(19, 44, now())
            assert b.request("CLAIM_CONTROL")["code"] == "BUSY"
            a.feed(20, 0, now())
            assert b.request("CLAIM_CONTROL")["code"] == "BUSY"
            for cycle in range(21, 33):
                time.sleep(.02)
                for peer in (a, b):
                    peer.feed(cycle, 45, now())
            assert b.request("CLAIM_CONTROL")["type"] == "ACK"
            assert a.request("CLAIM_CONTROL")["code"] == "BUSY"
        finally:
            a.lib.fb_host_stop()
            b.lib.fb_host_stop()
    print("PASS two gateway instances, rotating idle token, STOP exclusion and quiet recovery")


if __name__ == "__main__":
    verify()
