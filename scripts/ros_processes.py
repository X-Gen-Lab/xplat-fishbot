"""Check launch child lifetime records in the live run and its receipt."""
from collections import Counter
from pathlib import Path
import re
import sys

from layout import require

NAV_NODES = ("controller_server", "smoother_server", "planner_server",
             "behavior_server", "bt_navigator", "waypoint_follower", "velocity_smoother")


def check_processes(text):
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
