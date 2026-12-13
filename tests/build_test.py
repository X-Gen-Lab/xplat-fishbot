"""Disposable artifact invalidation and CI scope checks without a board or SDK."""
import json
import os
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from unittest.mock import patch
from ci_impact import select, changes, verify
from firmware import RECORD, development_stage, digest, files, identity
from layout import require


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
    all_checks = {"host", "platform", "local", "microros", "sil", "ros", "agent"}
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


def test_matrix():
    full = {"host", "platform", "local", "microros", "sil", "ros", "agent"}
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
    jobs = {k: {"result": "success"} for k in ("fast","host","platform","firmware","sil","ros","agent")}
    flags = {k: "1" for k in jobs if k not in ("firmware", "fast")}
    scope = jobs["fast"]["outputs"] = dict(flags, firmware='["local","microros"]')
    verify(jobs, True)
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
    print("PASS source refresh, cache integrity, tool/message invalidation and CI impact")
