"""Schedule inputs and verify traces. Dynamics, control and estimation live in C."""
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import statistics
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from layout import inspect_tree, require

EVENTS = ("none stall load slip sensors disconnect stale miss multiple write "
          "cancel encoder reconnect rearm duplicate slow emergency silence brake").split()
AT = 180


def build(out):
    graph = inspect_tree()
    sources, includes = [], []
    for name in ("motion", "control", "sensing"):
        spec = graph["chassis." + name]
        path = ROOT / "components" / name
        sources.extend(path / item for item in spec["sources"])
        includes.extend("-I" + str(path / item) for item in spec["include_dirs"])
    runner = out / "simulator"
    common = ["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic",
              "-O2", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
              "-no-pie", *includes, "-Isrc/app", "-Isimulation", *sources, "simulation/plant.c"]
    for main, binary in (("simulation/runner.c", runner), ("tests/control/loaded_test.c", out / "loaded")):
        subprocess.run([*common, main, "-lm", "-o", binary], cwd=ROOT, check=True)
    subprocess.run([out / "loaded"], cwd=ROOT, check=True)
    return runner


def schedule(cfg, case):
    seed, steps = cfg["seed"], cfg["steps"]
    yield f'{seed} {int(case.get("x", False))} {steps} {case.get("jitter_us", 0)} {case.get("latency_ticks", 0)}'
    for n in range(steps):
        vx, vy, wz = case.get("cmd", [.10, 0, 0])
        profile = case.get("profile")
        if profile == "ramp":
            vx *= min(1, n / 180)
        elif profile == "sine":
            vy = .025 * math.sin(.02 * n)
            wz = .06 * math.cos(.03 * n)
        elif profile == "stop" and n >= AT:
            vx = 0.
        elif profile == "reverse" and n >= AT:
            vx = -vx
        event = case.get("event", "none")
        duration = 100 if event in {"brake", "load", "slip", "sensors", "stall", "silence"} else 1
        active = event if AT <= n < AT + duration else "none"
        if event == "disconnect":
            if n == 270:
                active = "reconnect"
            if n == 350:
                active = "rearm"
        yield f"{vx} {vy} {wz} {EVENTS.index(active)}"


def verify_schedule(case, rows, check):
    """Observe actual port inputs and MCU acceptance, independent of event IDs."""
    delay = case.get("latency_ticks", 0)
    event = case.get("event")
    for n, r in enumerate(rows):
        active = event if n == AT or (AT < n < AT + 100 and event in
                 {"brake", "load", "slip", "sensors", "stall", "silence"}) else None
        combined = active == "multiple"
        session = 1 if event != "disconnect" or n < AT else int(n >= 270) * 2
        expect = dict(session=session, enable=n == 12 or (n == 350 and session == 2),
                      mecanum=case.get("x", False), jitter=case.get("jitter_us", 0),
                      load={"brake": .65, "load": .35}.get(active, 0),
                      slip=.4 if active == "slip" else 0, stalled=active == "stall",
                      missed=active == "miss", emergency=active == "emergency",
                      invalid=4 if active == "encoder" else 0,
                      fail_write=3 if combined or active == "write" else 0,
                      cancel_after=2 if active == "cancel" else 0,
                      off_failure=combined, off_failed=combined,
                      off_failures=event == "multiple" and n >= AT,
                      cost=2700 if active == "slow" else 15)
        if active in {"multiple", "sensors"}:
            check(r["imu"] == 2 and r["sonar"] == 3 and not r["fused"] and
                  r["imu_seq"] == rows[n-1]["imu_seq"] and
                  r["sonar_seq"] == rows[n-1]["sonar_seq"], f"sensor loss {n}")
        elif n:
            check(not r["imu"] and r["imu_seq"] == rows[n-1]["imu_seq"] + 1,
                  f"IMU recovery {n}")
        if event in {"multiple", "sensors"} and n == AT + (1 if event == "multiple" else 100):
            check(any(q["sonar_seq"] > rows[n-1]["sonar_seq"] and q["sonar"] == 0
                      for q in rows[n:n+11]), f"sonar recovery {n}")
        drive = (n >= 14 + delay and n % 4 == 2 and active != "silence"
                 or active in {"duplicate", "stale"})
        sent = n - delay
        if drive:
            x, y, w = case.get("cmd", (.1, 0, 0))
            profile = case.get("profile")
            if profile == "ramp":
                x *= min(1, sent / 180)
            if profile == "sine":
                y, w = .025 * math.sin(sent * .02), .06 * math.cos(sent * .03)
            if sent >= AT and profile in {"reverse", "stop"}:
                x = -x if profile == "reverse" else 0
            seq = rows[n-1]["accepted"] if active == "duplicate" else sent + 1
            expect.update(req_x=x, req_y=y, req_w=w, seq=seq, age=delay * 10000,
                          deadline=1000000 + sent * 10000 + (0 if active == "stale" else 150000))
            if r["state"] == 3:
                check(r["accepted"] == seq, f"unaccepted drive {n}")
        expect["drive"] = drive
        for key, value in expect.items():
            check(r[key] == value, f"step {n} {key}: {r[key]} != {value}")
    if event in {"multiple", "write"}:
        check(all(r["first_mask"] == 3 for r in rows[AT:]), "lost commit progress")
    if event in {"miss", "slow"}:
        check(all(r["timing_faults"] >= 1 for r in rows[AT:]), "lost timing fault")


def evaluate(name, case, rows):
    def check(ok, message):
        require(ok, f"{name}: {message}")

    def state(row):
        return int(row["state"])

    verify_schedule(case, rows, check)
    check(all(state(r) in (1, 2) and r["disabled"] for r in rows[:14]),
          "unsafe boot or handshake")
    check(all(a["clock_us"] <= b["us"] <= b["clock_us"] for a, b in zip(rows, rows[1:])),
          "time regression")
    check(all(not r["fused"] or r["odom_valid"] for r in rows), "invalid fused status")
    check(state(rows[AT-1]) == 3, "did not reach RUN")
    check(all(r["var_yaw"] > 0 and math.isfinite(r["var_yaw"]) for r in rows[1:]),
          "missing uncertainty")
    if "latch" in case:
        t = next((i for i, r in enumerate(rows) if state(r) == 5), -1)
        check(AT <= t <= AT + (30 if name == "stall" else 0), "late or absent fault")
        check(all(r["reason"] == case["latch"] and state(r) == 5 and r["faults"] == 1
                  for r in rows[t:]), "first fault or latch lost")
        check(all(r["disabled"] for r in rows[t+1:]), "failed to retry off")
        if name in ("combined_fault", "partial_write"):
            check(rows[t]["mask"] == 3 and rows[t]["disabled"] == (name == "partial_write"),
                  "unexpected partial commit")
        else:
            check(rows[t]["disabled"], "not disabled at fault")
        if name == "slow_commit":
            check(rows[t]["mask"] == 15 and rows[t]["elapsed_us"] >= 10000,
                  "missing deadline after fourth write")
        if name == "overrun":
            check(rows[t]["mask"] == 0, "output issued after missed release")
    elif "stop" in case:
        t = next((i for i, r in enumerate(rows) if state(r) == 4), -1)
        check(AT <= t <= AT + (15 if name == "silence" else 0), "missed stop")
        check(rows[t]["reason"] == case["stop"] and rows[t]["disabled"], "wrong stop")
        until = 350 if name == "disconnect" else len(rows)
        check(all(r["disabled"] and state(r) in (1, 4) for r in rows[t:until]),
              "implicit restart or spurious fault")
        if name == "disconnect":
            check(state(rows[350]) == 2 and state(rows[-1]) == 3, "explicit rearm failed")
        if name == "withdraw":
            check(rows[t]["mask"] == 3, "did not interrupt third write")
    else:
        check(all(state(r) == 3 for r in rows[30:]), "unexpected loss of permission")
        if name == "sensor_loss":
            check(all(not r["fused"] and r["imu"] and r["sonar"] for r in rows[AT:AT+100])
                  and rows[AT+101]["fused"], "missing gyro fallback or recovery")
        if name == "stop":
            check(all(r["t0"] == r["u0"] == 0 for r in rows[AT+60:]), "stop incomplete")
        if name == "reverse":
            check(rows[-1]["vx"] < -.08, "no reversal")
        if name == "saturation":
            check(any(abs(r["d0"]) >= .14999 for r in rows), "saturation not exercised")
        if name == "turn":
            check(rows[-1]["yaw"] > 1.5 and
                  max(math.hypot(r["x"], r["y"]) for r in rows) < .015,
                  "expected rotation in place")
        if name == "strafe":
            check(rows[-1]["y"] > .35 and abs(rows[-1]["x"]) < .02, "no strafe")
        if name in {"straight", "curve", "ramp", "combined", "load", "delay", "retarget"}:
            check(rows[-1]["x"] > .15, "insufficient motion")
        if name == "straight":
            check(abs(rows[-1]["y"]) < .015 and abs(rows[-1]["yaw"]) < .02,
                  "uncommanded lateral motion")
        if name == "curve":
            check(rows[-1]["y"] > .15 and 1 < rows[-1]["yaw"] < 2,
                  "expected positive arc")
        if name == "combined":
            check(rows[-1]["y"] > .16 and rows[-1]["yaw"] > .6 and
                  rows[-1]["t0"] < 0 < rows[-1]["t1"], "expected mixed wheel signs")
        if name == "ramp":
            check(0 < rows[60]["t0"] < .04 < rows[130]["t0"] < .08 and
                  rows[220]["t0"] == .1, "expected rising target")
        if name == "retarget":
            for key in ("body_vy", "body_wz"):
                check(min(r[key] for r in rows) < -.01 and max(r[key] for r in rows) > .01,
                      "expected lateral and angular reversals")
        if name == "low_speed":
            check(.02 < rows[-1]["x"] < .07 and rows[-1]["t0"] == .012 and
                  {r["w0"] for r in rows[200:]} == {.0103133, .0206266}, "encoder quantization")
        if name == "load":
            before = statistics.mean(r["body_vx"] for r in rows[AT-30:AT])
            loaded = statistics.mean(r["body_vx"] for r in rows[AT:AT+30])
            check(loaded < before * .94 and rows[-1]["body_vx"] > .09,
                  "missing load response or recovery")
        if name == "delay":
            check(next(n for n, r in enumerate(rows) if state(r) == 3) == 22 and
                  any(b["us"] - a["us"] != 10000 for a, b in zip(rows, rows[1:])),
                  "missing transport delay or sample jitter")

    active = [r for r in rows if state(r) == 3]
    errors = [abs(r[f"t{i}"] - r[f"w{i}"]) for r in active for i in range(4)]
    estimate = max(math.hypot(r["x"] - r["est_x"], r["y"] - r["est_y"]) for r in rows)
    yaw = max(abs(math.remainder(r["yaw"] - r["est_yaw"], 2*math.pi)) for r in rows)
    if "latch" not in case and name != "slip":
        check(estimate < .035 and yaw < .08, "pose error")
    if name == "slip":
        check(estimate > .005, "slip did not separate truth and odometry")
    timeline = [[n, int(r["state"]), int(r["reason"]), int(r["disabled"])]
                for n, r in enumerate(rows) if not n or any(
                    rows[n-1][k] != r[k] for k in ("state", "reason", "disabled", "imu"))]
    result = dict(wheel_mae_mps=statistics.mean(errors), peak_position_error_m=estimate,
                  peak_yaw_error_rad=yaw, timeline=timeline)
    if name == "straight":
        averages = [statistics.mean(r["body_vx"] for r in rows[i-9:i+1])
                    for i in range(9, len(rows))]
        settled = (10 + max(i for i, v in enumerate(averages) if abs(v - .10) > .01) - 14) * .01
        overshoot = max(0, max(averages) - .1)
        encoder = statistics.mean(abs(r["vx"] - .1) for r in rows[314:])
        steady = statistics.mean(abs(r["body_vx"] - .1) for r in rows[314:])
        check(max(encoder, steady) <= .0103133 and settled <= 2.8 and overshoot <= .0103133,
              f"step metrics {steady}, {settled}, {overshoot}")
        result.update(encoder_mae_mps=encoder, settling_s=settled, overshoot_mps=overshoot, steady_mae_mps=steady)
    return result


def main(out):
    runner = build(out)
    config = (ROOT / "simulation/scenarios.json").read_bytes()
    (out / "scenarios.json").write_bytes(config)
    cfg = json.loads(config)
    results, samples, traces = {}, [], {}
    start = time.monotonic()
    for name, case in cfg["cases"].items():
        inputs = ("\n".join(schedule(cfg, case)) + "\n").encode()
        (out / f"{name}.in").write_bytes(inputs)
        run = subprocess.run([runner], input=inputs, capture_output=True)
        if run.returncode:
            raise RuntimeError(name + ": " + run.stderr.decode()[-2500:])
        samples.extend(map(int, run.stderr.splitlines()))
        trace = out / f"{name}.csv"
        trace.write_bytes(run.stdout)
        rows = [{k: float(v) for k, v in row.items()}
                for row in csv.DictReader(io.StringIO(run.stdout.decode()))]
        require(len(rows) == cfg["steps"], "short trace")
        replay = subprocess.run([runner], input=inputs, capture_output=True, check=True)
        require(replay.stdout == run.stdout, "non-deterministic replay: " + name)
        traces[name] = rows
        results[name] = evaluate(name, case, rows)
        results[name]["sha256"] = hashlib.sha256(run.stdout).hexdigest()
        print("PASS SIL", name, results[name]["timeline"])
    elapsed = time.monotonic() - start
    rejected = 0
    for name, case in cfg["cases"].items():
        for other, trace in traces.items():
            if name != other:
                try:
                    evaluate(name, case, trace)
                except ValueError:
                    rejected += 1
                else:
                    raise ValueError(f"{name}: accepted unrelated {other} trace")
    print("PASS SIL mismatched straight trace rejected by all other scenarios")
    print("PASS SIL rejected ordered mismatches", rejected)
    samples.sort()
    timings = {f"p{p}_ns": samples[math.ceil(len(samples)*p/100)-1] for p in [50,95,99,100]}
    timings.update(steps=len(samples), deadline_misses=sum(t >= 10000000 for t in samples),
                   elapsed_s=elapsed, simulated_seconds_per_second=len(samples)*.01/elapsed)
    print("Host ASan/UBSan step + plant", timings)
    (out / "report.json").write_text(json.dumps(dict(
        host=timings, results=results), indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve())
