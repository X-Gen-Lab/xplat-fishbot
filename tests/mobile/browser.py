"""Keep browsers isolated from any already-running robot or test process."""
from contextlib import ExitStack
import http.client
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time


def stop(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
    if proc.wait(6):
        raise RuntimeError("WebSocket worker failed")


def start(stack, args):
    with socket.socket() as reserved:
        reserved.bind(("127.0.0.1", 0))
        port = reserved.getsockname()[1]
    proc = subprocess.Popen([sys.executable, "-B", "integrations/mobile/server.py",
                             "--port", str(port), *args], stdout=subprocess.DEVNULL)
    stack.callback(stop, proc)
    for _ in range(100):
        if proc.poll() is not None:
            raise RuntimeError("server startup failed")
        conn = http.client.HTTPConnection("127.0.0.1", port, timeout=1)
        try:
            conn.request("GET", "/")
            reply = conn.getresponse()
            if reply.status != 200 or reply.read() != Path("clients/web/dist/index.html").read_bytes():
                raise ValueError("wrong web assets")
            return f"http://127.0.0.1:{port}/"
        except ConnectionRefusedError:
            time.sleep(.05)
        finally:
            conn.close()
    raise RuntimeError("timed out starting WebSocket worker")


if __name__ == "__main__":
    out = Path(sys.argv[1]).absolute()
    out.mkdir(parents=True, exist_ok=False)
    env = dict(os.environ, FISHBOT_WEB_EVIDENCE=str(out))
    with ExitStack() as stack:
        for name, args in (("", []), ("OBSERVE_", ["--observe"]), ("FAULT_", ["--fault", "write"]),
                           ("SENSORS_", ["--fault", "sensors"]), ("DIFF_", ["--differential"])):
            env[f"FISHBOT_{name}URL"] = start(stack, args)
        subprocess.run(["npm", "run", "e2e"], cwd="clients/web", env=env, check=True)
    print("PASS mobile browser matrix")
