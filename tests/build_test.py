"""Disposable artifact invalidation and CI scope checks without a board or SDK."""
import json
import os
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from ci_impact import select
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


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        test_cache(Path(tmp))
    test_impact()
    print("PASS source refresh, cache integrity, tool/message invalidation and CI impact")
