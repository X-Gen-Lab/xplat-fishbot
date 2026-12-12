"""Select software gates from both ends of a diff. Unknown changes require all jobs."""
import json
import os
import subprocess


def select(paths):
    all_checks = {"host", "platform", "local", "microros", "sil", "ros", "agent"}
    jobs = set()
    if not paths:
        return all_checks
    for path in paths:
        if path.endswith(".md") or path.startswith("docs/"):
            continue
        if path.startswith(("ros2/src/fishbot_bringup/", "tests/ros2/", "scripts/ros_check.sh")):
            jobs.add("ros")
        elif path.startswith(("tests/microros/", "scripts/agent_")):
            jobs.update({"host", "agent"})
        elif path.startswith(("ros2/src/fishbot_interfaces/", "integrations/microros/main/network",
                              "integrations/microros/main/session", "dependencies/repos.lock.json")):
            jobs.update({"host", "platform", "microros", "agent", "ros"})
        elif path.startswith("simulation/") and path != "simulation/model.h":
            jobs.update({"sil", "ros", "host"})
        else:
            return all_checks
    return jobs


def changes():
    if os.environ["GITHUB_EVENT_NAME"] == "workflow_dispatch":
        return []
    base = os.environ.get("BASE")
    if not base or set(base) == {"0"} or subprocess.call(
            ["git", "cat-file", "-e", f"{base}^{{commit}}"], stderr=subprocess.DEVNULL):
        return []
    diff = subprocess.check_output(["git", "diff", "-z", "--name-only", "--no-renames",
                                    base, "HEAD"])
    return [os.fsdecode(p) for p in diff.split(b"\0") if p]


if __name__ == "__main__":
    jobs = select(changes())
    with open(os.environ["GITHUB_OUTPUT"], "a") as fp:
        for key in ("host", "platform", "ros", "agent", "sil"):
            print(f"{key}={int(key in jobs)}", file=fp)
        print("firmware=" + json.dumps(sorted(jobs & {"local", "microros"})), file=fp)
    print("Required jobs:", sorted(jobs))
