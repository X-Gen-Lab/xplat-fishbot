"""Select software gates from both ends of a diff. Unknown changes require all jobs."""
import json
import os
import subprocess
import sys


MODES = ["hybrid", "local", "microros", "mobile"]


def select(paths):
    all_checks = {"host", "platform", "sil", "ros", "agent", "web", *MODES}
    jobs = set()
    if not paths:
        return all_checks
    for path in paths:
        if path in {"README.md", "AGENTS.md"} or (
                path.startswith("docs/") and path.endswith(".md")):
            continue
        if path.startswith("clients/web/"):
            jobs.update({"web", "mobile", "hybrid", "ros"})
        elif path.startswith(("ros2/src/fishbot_bringup/", "tests/ros2/")) or path == "scripts/ros_check.sh":
            jobs.add("ros")
        elif path.startswith("tests/microros/") or path in {"scripts/agent_build.sh", "scripts/agent_check.sh"}:
            jobs.update({"host", "agent"})
        elif path.startswith("ros2/src/fishbot_interfaces/") or path in {
                "integrations/microros/main/network.c", "integrations/microros/main/session.c",
                "dependencies/repos.lock.json"}:
            jobs.update({"host", "platform", "microros", "hybrid", "agent", "ros", "web"})
            if path.endswith("network.c"):
                jobs.add("mobile")
        elif path.startswith("simulation/") and path != "simulation/model.h":
            jobs.update({"sil", "ros", "host", "web"})
        else:
            return all_checks
    return jobs


def candidate():
    return (os.environ.get("GITHUB_EVENT_NAME") == "workflow_dispatch" or
            os.environ.get("GITHUB_REF", "").casefold().startswith("refs/heads/codex/qualification/"))


def changes():
    if candidate() or os.environ.get("GITHUB_EVENT_NAME") not in {"push", "pull_request"}:
        return []
    base = os.environ.get("BASE")
    if not base or set(base) == {"0"} or subprocess.call(
            ["git", "cat-file", "-e", f"{base}^{{commit}}"], stderr=subprocess.DEVNULL):
        return []
    diff = subprocess.check_output(["git", "diff", "-z", "--name-only", "--no-renames",
                                    base, "HEAD"])
    return [os.fsdecode(p) for p in diff.split(b"\0") if p]


def verify(jobs, full):
    flags = {"host", "platform", "ros", "agent", "sil", "web"}
    if set(jobs) != flags | {"fast", "firmware"}:
        raise ValueError("missing or unknown job")
    scope = jobs["fast"]["outputs"]
    if set(scope) != flags | {"firmware"} or any(scope[k] not in ("0", "1") for k in flags):
        raise ValueError("incomplete or invalid selection")
    modes = json.loads(scope["firmware"])
    if modes not in ([], ["hybrid", "microros"], ["hybrid", "mobile"], ["hybrid", "microros", "mobile"], MODES):
        raise ValueError("invalid firmware matrix")
    if full and (any(scope[k] != "1" for k in flags) or modes != MODES):
        raise ValueError("incomplete candidate gates")
    required = {"fast"} | {k for k in flags if scope[k] == "1"}
    if modes:
        required.add("firmware")
    for name, job in jobs.items():
        if job["result"] != ("success" if name in required else "skipped"):
            raise ValueError(f"{name}: unexpected gate result {job['result']}")
    return scope


if __name__ == "__main__":
    if sys.argv[1:] == ["--verify"]:
        jobs = json.loads(os.environ["RESULTS"])
        scope = verify(jobs, candidate())
        print("Revision", os.environ["GITHUB_SHA"], "gates", scope)
        for name, job in jobs.items():
            print("-", name, job["result"])
        sys.exit(0)
    jobs = select(changes())
    with open(os.environ["GITHUB_OUTPUT"], "a") as fp:
        for key in ("host", "platform", "ros", "agent", "sil", "web"):
            print(f"{key}={int(key in jobs)}", file=fp)
        print("firmware=" + json.dumps(sorted(jobs.intersection(MODES))), file=fp)
    print("Required jobs:", sorted(jobs))
