"""Validate both live Agent observations and archived sessions."""
from pathlib import Path
import re
import sys

from layout import require

AGENT_PASS = "PASS micro-ROS Agent and client"


def check_agent(log):
    """Require both matching peer observations and full client lifetimes."""
    lines = log.splitlines()
    samples = [line for line in lines if line.startswith("PASS Humble DDS via XRCE Agent")]
    pattern = r"PASS Humble DDS via XRCE Agent, two synchronized sessions \{1001: (\d+), 1002: (\d+)\}"
    counts = re.fullmatch(pattern, samples[0]) if len(samples) == 1 else None
    require(counts and min(map(int, counts.groups())) >= 70, "incomplete Agent feedback")
    times = [line.split() for line in lines if line.startswith("First feedback ")]
    require(len(times) == 2 and all(len(t) == 5 and t[2:4] == [str(i), "elapsed"]
                                  for i, t in enumerate(times, 1001)) and
            0 <= float(times[0][4]) < float(times[1][4]) < 27, "invalid Agent observations")
    client = lines[lines.index(samples[0]) + 1:]
    require(len(client) == 10, "incomplete Agent client log")
    last = 0
    for number in (1, 2):
        begin = 5 * (number - 1)
        states = client[begin:begin + 3]
        require(states == ["session state 2", "session state 3", "session state 7"],
                "unexpected Agent link state")
        totals = re.fullmatch(r"session (\d+) enable=(\d+) zero=(\d+) stop=(\d+) disconnects=(\d+)",
                              client[begin + 3])
        window = re.fullmatch(r"admission_us=(\d+) disconnect_us=(\d+)", client[begin + 4])
        require(totals and window, "invalid Agent session")
        session, enable, zero, stop, disconnects = map(int, totals.groups())
        admitted, disconnected = map(int, window.groups())
        require(session == disconnects == number and min(enable, zero, stop) > 0 and
                last < admitted and disconnected - admitted >= 4300000, "incomplete Agent session")
        last = disconnected


if __name__ == "__main__":
    check_agent(Path(sys.argv[1]).read_text() + Path(sys.argv[2]).read_text())
    print(AGENT_PASS)
