"""Disposable artifact invalidation and CI scope checks without a board or SDK."""
import json
import os
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from types import SimpleNamespace
from unittest.mock import patch
from ci_impact import select, changes, verify
from firmware import RECORD, development_stage, digest, files, identity
from image_check import check_mobile_timers, qemu_cycle
from layout import require
from package import BROWSER_SCENARIOS, check_browser
from ros_processes import confirmed, fresh_after, observe


def test_cache(root):
    def stage(text, message="v1", **overrides):
        draft = root / "new"
        draft.mkdir()
        code = draft / "motion.c"
        code.write_text(text)
        os.utime(code, (1, 1))
        (draft / "resolved.json").write_text(json.dumps(
            {"inputs": {"project/motion.c": digest(code)}, "arch": "esp32s3"}))
        (draft / "Feedback.msg").write_text(message)
        return development_stage(draft, root, {"tool": "gcc", **overrides})

    work, reused = stage("a")
    require(not reused, "first build must be fresh")
    obj = work / "motion.o"
    obj.write_bytes(b"old")
    (work / RECORD).write_text(json.dumps({"tree": identity(files(work))}))
    other, reused = stage("b")
    require(other == work and reused and (other / "motion.c").read_text() == "b",
            "changed source not staged")
    require((work / "motion.c").stat().st_mtime_ns > 1_000_000_000, "old timestamp reused")
    require(not (work / RECORD).exists(), "unfinished build still marked reusable")
    (work / RECORD).write_text(json.dumps({"tree": identity(files(work))}))
    obj.write_bytes(b"bad")
    # Each reuse consumes a fresh export, with no edits to the product checkout.
    (root / "new").rename(root / "previous")
    try:
        stage("b")
    except ValueError as exc:
        require("partial or modified" in str(exc), str(exc))
    else:
        raise AssertionError("corrupted object reused")
    (root / "new").rename(root / "damaged")
    require(not stage("b", "v2")[1], "stale messages reused")
    require(not stage("b", tool="clang")[1], "stale compiler reused")


def test_impact():
    all_checks = {"host", "platform", "local", "microros", "sil", "ros", "agent", "web", "mobile", "hybrid"}
    for path in ("src/main.c", "project.json", "simulation/model.h", "config/product.json",
                 "components/motion/motion.c", ".github/workflows/ci.yml", "unclassified"):
        require(select(["docs/architecture.md", path]) == all_checks, path)
    require(select([]) == all_checks, "unknown diff must fail closed")
    require(not select(["README.md", "docs/build.md"]), "docs scheduled SDK build")
    require(select(["ros2/src/fishbot_bringup/bridge.py"]) == {"ros"}, "bridge change")
    require({"microros", "agent", "platform", "ros", "host"} <=
            select(["ros2/src/fishbot_interfaces/msg/Feedback.msg"]), "message change")
    require({"sil", "ros"} <= select(["simulation/plant.c"]), "SIL impact")


def reject(fn, *args):
    try:
        fn(*args)
    except ValueError:
        return
    raise AssertionError(f"expected rejection: {fn.__name__}")


def test_virtual_supply():
    rows = [f"fishbot: n={n} state=1 reason=0 disabled=1 commissioned=0 "
            "local_manual=0 active_mask=1 input_mv=0 supply_ready=0" for n in [1, 101, 201]]
    warning = "W (223) supply: ADC unavailable"
    log = "\n".join([warning, *rows])
    require(qemu_cycle(log) == 201, "valid virtual boot")
    reject(qemu_cycle, "\n".join(rows))
    reject(qemu_cycle, warning + "\n" + log)
    reject(qemu_cycle, "W (222) supply: ADC release failed\n" + log)
    reject(qemu_cycle, log.replace("active_mask=1", "active_mask=15", 1))
    for original, wrong in (("input_mv=0", "input_mv=11700"), ("supply_ready=0", "supply_ready=1"),
                            ("local_manual=0", "local_manual=1"), ("supply_ready=0", "")):
        reject(qemu_cycle, log.replace(original, wrong, 1))
    print("PASS virtual startup requires missing supply and inactive manual mode")


def test_browser_receipt():
    require(len(set(BROWSER_SCENARIOS)) == 18, "expected 18 distinct scenarios")
    cases = [f"PASS {name}" for name in BROWSER_SCENARIOS]
    summary = ["PASS 18 browser scenarios", "PASS mobile browser matrix"]
    check_browser("\n".join(["npm run e2e", *cases, *summary]))
    old = [line for line in cases if "62% ceiling" not in line]
    require(len(old) == 16, "expected two speed checks")
    reject(check_browser, "\n".join([*old, "PASS 16 browser scenarios", summary[-1]]))
    reject(check_browser, "\n".join([*cases, "PASS 16 browser scenarios", summary[-1]]))
    reject(check_browser, "\n".join([*cases, *summary, *summary]))
    reject(check_browser, "\n".join([*cases, summary[0]]))
    for i in range(len(cases)):
        others = cases[:i] + cases[i+1:]
        reject(check_browser, "\n".join([*others, *summary]))
        reject(check_browser, "\n".join([*others, others[0], *summary]))
    print("PASS browser receipt, missing or duplicate scenarios and stale totals")


def test_mobile_timers():
    settings = {"CONFIG_ESP_TIMER_TASK_AFFINITY=0x1", "CONFIG_ESP_TIMER_TASK_AFFINITY_CPU1=y",
                "CONFIG_ESP_TIMER_ISR_AFFINITY_CPU1=y", "CONFIG_ESP_WIFI_TASK_PINNED_TO_CORE_0=y"}
    check_mobile_timers(settings)
    for item in settings:
        reject(check_mobile_timers, settings - {item})
    reject(check_mobile_timers, {item.replace("CPU1", "CPU0").replace("0x1", "0x0")
                                 for item in settings})
    print("PASS Mobile and Hybrid timer isolation, missing or CPU0 settings rejected")


def test_feedback():
    require(fresh_after(10, 11, 11) and fresh_after(10, 11, 200010), "valid age rejected")
    for times in ((10, 10, 11), (10, 9, 11), (10, 12, 11), (10, 11, 200011)):
        require(not fresh_after(*times), "invalid source time accepted")
    first = SimpleNamespace(session_id=1, sample_us=10, cycle=2**32 - 1, commissioned=True)
    current = SimpleNamespace(session_id=1, sample_us=11, cycle=0, state=4,
                              faults=0, disabled=True, arm_epoch=0, commissioned=True)
    frames = []
    with patch("ros_processes.time.monotonic_ns", return_value=12000):
        observe(frames, first)
        observe(frames, current)
        reject(observe, frames, current)
        for change in (dict(cycle=1, sample_us=11), dict(cycle=1, sample_us=13),
                       dict(cycle=1, sample_us=12, session_id=2), dict(cycle=2**31, sample_us=12)):
            reject(observe, frames, SimpleNamespace(**{**vars(current), **change}))
        with patch("builtins.print"):
            require(confirmed("test", frames, 10), "valid stop rejected")
        require(not confirmed("test", frames, 11), "sample at event accepted")
        with patch.object(current, 'commissioned', False):
            reject(confirmed, 'test', frames, 10)
        for key in ("faults", "session_id", "state"):
            with patch.object(current, key, 3):
                reject(confirmed, "test", frames, 10)
        for key in ("disabled", "arm_epoch"):
            with patch.object(current, key, int(key == "arm_epoch")):
                require(not confirmed("test", frames, 10), "active feedback accepted")
    with patch("ros_processes.time.monotonic_ns", return_value=200011000):
        reject(confirmed, "test", frames, 10)
    print("PASS virtual feedback session, cycle wrap, source age and disabled bounds")


def test_matrix():
    full = {"host", "platform", "local", "microros", "sil", "ros", "agent", "web", "mobile", "hybrid"}
    interface = {"host", "platform", "microros", "agent", "ros"}
    matrix = [
        (full, ["components/panel/include/fishbot/panel.h", "config/product.schema.json",
                "src/app/profile.h", "boards/fishbot_4wd_v2/target.json", "tests/control/control_test.c",
                "dependencies/xplat.lock.json", "dependencies/idf-python.lock", "scripts/profile.py",
                "scripts/restore.py", "scripts/ci_setup.sh", "scripts/build.sh", "scripts/prepare.py",
                "scripts/qualification.py", "scripts/package.py", "integrations/microros/main/CMakeLists.txt",
                ".github/workflows/ci.yml", "future/README.md", "new-file"]),
        (interface, ["ros2/src/fishbot_interfaces/msg/README.md", "dependencies/repos.lock.json",
                     "ros2/src/fishbot_interfaces/msg/DriveCommand.msg"]),
        ({"ros"}, ["ros2/src/fishbot_bringup/simulator.cpp", "tests/ros2/virtual_test.py"]),
        ({"host", "agent"}, ["tests/microros/agent_peer.py"]),
        ({"host", "ros", "sil"}, ["simulation/scenarios.json", "simulation/plant.c"])]
    for required, names in matrix:
        for name in names:
            require(required <= select([name]), name)
            for pair in ([name, "docs/build.md"], ["docs/build.md", name]):
                require(required <= select(pair), str(pair))
    require(interface | {"sil"} <= select([matrix[1][1][0], "simulation/run.py"]), "joint change")
    with patch.dict(os.environ, {"GITHUB_REF": "refs/heads/codex/qualification/test",
                                 "GITHUB_EVENT_NAME": "push", "BASE": "HEAD"}):
        require(select(changes()) == full and not changes(), "candidate must be full")
    for event, base in (("push", ""), ("pull_request", "0"*40), ("merge_group", "HEAD"),
                        ("push", "deadbeef"*5), ("workflow_dispatch", "HEAD")):
        with patch.dict(os.environ, {"GITHUB_EVENT_NAME": event, "BASE": base, "GITHUB_REF": ""}):
            require(select(changes()) == full, event)
    jobs = {k: {"result": "success"} for k in ("fast","host","platform","firmware","sil","ros","agent","web")}
    flags = {k: "1" for k in jobs if k not in ("firmware", "fast")}
    scope = jobs["fast"]["outputs"] = dict(flags, firmware='["hybrid","local","microros","mobile"]')
    verify(jobs, True)
    require(select(["clients/web/src/app.ts"]) == {"hybrid", "mobile", "web", "ros"}, "web impact")
    require({"hybrid", "mobile", "microros"} <=
            select(["integrations/microros/main/network.c"]), "network impact")
    with patch.dict(scope, firmware='["local","microros"]'):
        reject(verify, jobs, True)
    for name, job in jobs.items():
        reject(verify, {k: v for k, v in jobs.items() if k != name}, True)
        for status in ("cancelled", "failure", "skipped"):
            with patch.dict(job, result=status):
                reject(verify, jobs, True)
    for name in list(scope):
        with patch.dict(scope):
            del scope[name]
            reject(verify, jobs, False)
            scope[name] = "null"
            reject(verify, jobs, False)
    scope["agent"] = "0"
    jobs["agent"]["result"] = "skipped"
    verify(jobs, False)
    reject(verify, jobs, True)
    print("PASS CI dependency matrix, unknown diff, incomplete scope and gate failures")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        test_cache(Path(tmp))
    test_impact()
    test_matrix()
    test_mobile_timers()
    test_browser_receipt()
    test_virtual_supply()
    test_feedback()
    print("PASS source refresh, cache integrity, tool/message invalidation and CI impact")
