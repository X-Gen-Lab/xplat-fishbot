"""Check launch child lifetime records in the live run and its receipt."""
from collections import Counter
from pathlib import Path
import re
import sys
import time

from layout import require

NAV_NODES = ("controller_server", "smoother_server", "planner_server",
             "behavior_server", "bt_navigator", "waypoint_follower", "velocity_smoother")


def fresh_after(after, sampled, received):
    """Single-host simulated timestamps in monotonic microseconds."""
    return 0 < after < sampled <= received and received - sampled < 200000


def observe(frames, frame):
    """Reject future samples, restarts and replays in a single virtual graph."""
    require(frame.session_id and frame.commissioned and 0 < frame.sample_us <= time.monotonic_ns() // 1000,
            "invalid virtual sample")
    if frames:
        old = frames[-1]
        require(old.session_id == frame.session_id and old.sample_us < frame.sample_us and
                0 < (frame.cycle - old.cycle) % 2**32 < 2**31, "feedback did not advance")
    frames.append(frame)


def confirmed(label, frames, after):
    """Wait for post-event evidence, independently of callback order."""
    f = frames[-1]
    session = frames[0].session_id
    require(session and f.session_id == session and f.commissioned and not f.faults,
            "unexpected feedback session or fault")
    if f.sample_us <= after or not f.disabled or f.arm_epoch:
        return False
    received = time.monotonic_ns() // 1000
    require(f.state in (1, 4) and fresh_after(after, f.sample_us, received),
            "invalid disabled feedback")
    print("PASS disabled", label, session, after, f.sample_us, received, flush=True)
    return True


def check_confirmations(text):
    """Require the four ordered observations made by the virtual graphs."""
    rows = [s.split() for s in text.splitlines() if s.startswith("PASS disabled ")]
    labels = ("expiry", "pivot", "navigation", "finalized")
    require(len(rows) == len(labels), "missing disabled feedback")
    sessions = []
    last = 0
    for row, label in zip(rows, labels):
        require(len(row) == 7 and row[2] == label, "unexpected feedback record")
        session, after, sampled, received = map(int, row[3:])
        require(0 < session < 2**64 and last < after and fresh_after(after, sampled, received),
                "invalid feedback window")
        sessions.append(session)
        last = received
    require(len(set(sessions[:3])) == 3 and sessions[2] == sessions[3],
            "wrong feedback session")


def check_lifetimes(text):
    require("process has died" not in text and "Traceback (most recent call last)" not in text,
            "failed ROS child")
    starts = Counter()
    active = set()
    for node, suffix, event, pid in re.findall(
            r"\[([\w-]+)-(\d+)\]: process (started with pid \[|has finished cleanly \[pid )(\d+)\]", text):
        key = (node, suffix, pid)
        if event.startswith("started"):
            require(key not in active, f"duplicate ROS start: {key}")
            starts[node] += 1
            active.add(key)
        else:
            require(key in active, f"unmatched ROS exit: {key}")
            active.remove(key)
    require(not active, f"missing clean ROS exit: {sorted(active)}")
    return starts


def check_processes(text):
    starts = check_lifetimes(text)
    check_confirmations(text)
    finalized = [line for line in text.splitlines() if line.startswith("PASS Nav2 finalized")]
    require(finalized == ["PASS Nav2 finalized " + " ".join(NAV_NODES)],
            "missing or incomplete Nav2 shutdown")
    for name in NAV_NODES + ("lifecycle_manager",):
        require(starts[name] == 1, f"unexpected {name} run count: {starts[name]}")
    # Two standalone simulations and one navigation graph. Diagnostics and
    # the physical-topic bridge test each run in their own launch as well.
    for node, count in {"simulator": 3, "virtual_slam": 1, "bridge": 4, "diagnostics": 5}.items():
        require(starts[node] == count, f"unexpected {node} run count: {starts[node]}")


if __name__ == "__main__":
    check_processes("\n".join(Path(path).read_text(errors="replace") for path in sys.argv[1:]))
