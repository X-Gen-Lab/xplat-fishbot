"""Two clean Git checkouts. Compare actual deliverables before producing internal evidence."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from uuid import uuid4

from firmware import RECORD, digest, output, run, source
from layout import ROOT, json_file, require
from package import MODES, ROS_CHECK, MOBILE_ROS


def check(cwd, log, *cmd, env=None):
    print("+", cwd, *cmd, flush=True)
    with log.open("x") as fp:
        status = subprocess.run(cmd, cwd=cwd, env=env, stdout=fp, stderr=subprocess.STDOUT)
    tail = log.read_text(errors="replace").splitlines()
    print("\n".join(tail[-30 if status.returncode else -2:]), flush=True)
    status.check_returncode()
    return dict(id=uuid4().hex, checkout=cwd.name, command=list(map(str, cmd)),
                exit=status.returncode, sha256=digest(log))


def qualify(out, selected):
    current = source()
    require(current["clean"], "qualification requires a clean Git checkout")
    commit = current["commit"]
    require(not out.is_relative_to(ROOT) and not out.exists(), "use a fresh external directory")
    evidence = out / "receipt"
    evidence.mkdir(parents=True)
    roots = out / "a", out / "b"
    for root in roots:
        run("git", "init", "-q", root)
        run("git", "-C", root, "fetch", "-q", "--depth=1", "--no-tags", ROOT, commit)
        run("git", "-C", root, "checkout", "-q", "--detach", "FETCH_HEAD")
        require(output("git", "-C", root, "rev-parse", "HEAD") == commit, "checkout drift")
    first = roots[0]
    steps = {}

    def execute(cwd, log, *cmd, env=None):
        steps[log.stem] = check(cwd, log, *cmd, env=env)

    if not selected:
        execute(first, evidence / "style.log", shutil.which("python3"), "-B", "scripts/style.py",
              "--nexus", os.environ["NEXUS"])
        execute(first, evidence / "host.log", "bash", "scripts/build.sh", "host")
        execute(first, evidence / "sil.log", "bash", "scripts/build.sh", "sil", out / "traces")
    if selected in (None, "mobile", "hybrid"):
        for folder in roots:
            execute(folder, evidence / f"web-{folder.name}.log", "bash", "scripts/web.sh", "build")
        require(json_file(first / "clients/web/package.json")["version"] ==
                json_file(first / "src/component.json")["version"], "Web/app version mismatch")
        require((first / "clients/web/dist/SHA256SUMS").read_bytes() ==
                (roots[1] / "clients/web/dist/SHA256SUMS").read_bytes(), "different Web builds")
    if not selected:
        execute(first, evidence / "integration.log", "bash", "scripts/mobile.sh", "--test")
        execute(first, evidence / "browser.log", "bash", "scripts/web.sh", "browser", out / "browser")
    images = {}
    for mode in [selected] if selected else MODES:
        records = []
        for root in roots:
            tag = f"{mode}-{root.name}"
            execute(root, out / f"{tag}.log", "bash", "scripts/build.sh", mode)
            base = root / "build" / mode
            record = json_file(base / RECORD)
            require(record["source"] == current and not record["incremental"], "unbound build")
            target = base / ("current" if mode == "local" else "build")
            for name, value in record["image"]["hashes"].items():
                require(digest(target / name) == value, f"hash mismatch: {name}")
            execution = dict(steps[tag], record=digest(base / RECORD))
            (evidence / f"{tag}.json").write_text(
                json.dumps(dict(record, execution=execution), indent=2) + "\n")
            execute(root, evidence / f"{tag}-qemu.log", "bash", "scripts/qemu.sh", target)
            records.append({k: v for k, v in record.items() if k != "seconds"})
        require(records[0] == records[1], f"{mode}: cold build mismatch, compare {evidence}")
        images[mode] = records[0]["image"]["hashes"]
        print("PASS cold comparison", mode, images[mode])
    if not selected:
        env = {"PATH": "/usr/bin:/bin", "HOME": os.environ["HOME"], "LANG": "C.UTF-8"}
        execute(first, evidence / "ros.log", "bash", "-ec",
              ROS_CHECK,
              "ros", os.environ.get("FISHBOT_ROS_ENV", ""), out / "ros", env=env)
        web_env = dict(env, PATH=str(Path(shutil.which("node")).parent) + ":" + env["PATH"])
        for key in ("FONTCONFIG_FILE", "PLAYWRIGHT_BROWSERS_PATH"):
            if key in os.environ:
                web_env[key] = os.environ[key]
        execute(first, evidence / "gateway.log", "bash", "-ec",
                MOBILE_ROS, "ros", os.environ.get("FISHBOT_ROS_ENV", ""), out / "ros", env=web_env)
        execute(first, evidence / "agent.log", "bash", "scripts/agent_check.sh", out / "agent",
              Path(os.environ["FISHBOT_AGENT_PREFIX"]).resolve(), Path(os.environ["CACHE"]).resolve())
        for key, name, path in (("ros", "ros-packages.tsv", out / "ros/ros-packages.tsv"),
                                ("sil", "sil-report.json", out / "traces/report.json")):
            steps[key]["outputs"] = {name: digest(path)}
            shutil.copyfile(path, evidence / name)
    require(source() == current and all(not output("git", "-C", p, "status", "--porcelain")
                                        for p in roots), "qualification input drift")
    summary = {"commit": commit, "images": images, "steps": steps,
               "evidence": {p.name: digest(p) for p in sorted(evidence.iterdir())}}
    (evidence / "checks.json").write_text(json.dumps(summary, indent=2) + "\n")
    if not selected:
        # Record the producer's original index separately from the import.
        tag = digest(evidence / "checks.json")
        (out / "receipt.sha256").write_text(f"{tag}  receipt/checks.json\n")
        print("Original receipt SHA256", tag, flush=True)
        check(first, out / "receipt-test.log", sys.executable, "-B", "tests/receipt_test.py", evidence)
        check(first, out / "package.log", sys.executable, "-B", "scripts/package.py",
              out / "candidate", "--evidence", evidence)
    print("PASS", commit, "software checks", evidence)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--mode", choices=MODES, help="CI firmware and QEMU subset only")
    args = parser.parse_args()
    qualify(args.out.resolve(), args.mode)
