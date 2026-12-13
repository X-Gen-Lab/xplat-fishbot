"""Use real completed observations. Re-index contradictory files and require rejection."""
import json
import re
from pathlib import Path
import shutil
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from firmware import BUILD, RECORD, digest, source
from layout import json_file
from package import MODES, validate

original = Path(sys.argv[1])
records = {mode: json_file(BUILD / mode / RECORD) for mode in MODES}
current = source()
validate(original, current, records)
cases = ("omit-web", "gateway-args", "wrong-mobile-build", "missing", "edited", "mode", "commit", "repeated", "failed-log", "skipped", "exit", "id",
         "sil-substitute", "ros-substitute", "sil-empty", "ros-empty", "child-error", "slam-exit",
         "sim-exit", "sim-pid", "echo", "backup", "host-args", "ros-args", "agent-args", "sil-root",
         "style-args", "driver", "peer-count", "client-hold", "client-stop", "client-sync",
         "client-sync2", "client-disconnect", "guest-armed", "guest-overrun", "guest-last", "reindexed", "no-reference",
         "pose", "settling", "slip", "navigation", "startup", "nav-finalized",
         "stale-feedback", "pre-final", "other-session")
for case in cases:
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp) / "receipt"
        shutil.copytree(original, folder)
        reference = folder.parent / "receipt.sha256"
        shutil.copyfile(original.parent / reference.name, reference)
        index = folder / "checks.json"
        data = json_file(index)
        path = folder / "local-b.json"
        if case == "omit-web":
            del data["steps"]["web-b"]
        elif case == "gateway-args":
            data["steps"]["gateway"]["command"][2] = "echo"
        elif case == "wrong-mobile-build":
            data["steps"]["hybrid-b"]["command"][-1] = "mobile"
        elif case == "no-reference":
            validate(folder, current, records)
            reference.unlink()
        elif case == "reindexed":
            data["steps"]["host"]["id"] = "0" * 32
        elif case in {"pose", "settling", "slip"}:
            path = folder / "sil-report.json"
            report = json_file(path)
            scene, field, value = {"pose": ("straight", "peak_yaw_error_rad", .31),
                                   "settling": ("straight", "settling_s", 9.0),
                                   "slip": ("slip", "peak_position_error_m", 0)}[case]
            report["results"][scene][field] = value
            path.write_text(json.dumps(report))
            log = folder / "sil.log"
            log.write_text(log.read_text().replace(data["evidence"][path.name], digest(path)))
            data["steps"]["sil"]["outputs"][path.name] = data["evidence"][path.name] = digest(path)
            data["steps"]["sil"]["sha256"] = data["evidence"][log.name] = digest(log)
        elif case in {"stale-feedback", "pre-final", "other-session"}:
            path = folder / "ros.log"
            text = path.read_text()
            row = next(line for line in text.splitlines() if line.startswith("PASS disabled finalized "))
            parts = row.split()
            if case == "stale-feedback":
                parts[6] = str(int(parts[5]) + 200000)
            elif case == "pre-final":
                parts[5] = parts[4]
            else:
                parts[3] = str(int(parts[3]) + 1)
            path.write_text(text.replace(row, " ".join(parts)))
            data["steps"]["ros"]["sha256"] = data["evidence"][path.name] = digest(path)
        elif case in {"navigation", "startup", "nav-finalized"}:
            path = folder / "ros.log"
            if case == "navigation":
                path.write_text(re.sub(r"goal 0\.55 m, odom [\d.-]+ m,", "goal 0.55 m, odom 0.038 m,",
                                       path.read_text()))
            elif case == "nav-finalized":
                path.write_text(path.read_text().replace("PASS Nav2 finalized ", "incomplete shutdown "))
            else:
                path.write_text(path.read_text().replace("PASS navigation starts", "missing startup"))
            data["steps"]["ros"]["sha256"] = data["evidence"][path.name] = digest(path)
        elif case.startswith(("peer-", "client-", "guest-")):
            key = "local-a-qemu" if case.startswith("guest-") else "agent"
            path = folder / (key + ".log")
            pattern, sub = {
                "peer-count": (r"1001: \d+", "1001: 7"),
                "client-hold": (r"disconnect_us=\d+", "disconnect_us=1"),
                "client-stop": (r"stop=\d+", "stop=0"),
                "client-sync": ("session state 7", "session state 5"),
                "client-sync2": (r"session state 7(?=\nsession 2 )", "session state 5"),
                "client-disconnect": ("disconnects=2", "disconnects=0"),
                "guest-armed": ("state=1 reason=0 disabled=1", "state=2 reason=0 disabled=0"),
                "guest-overrun": ("overrun=0", "overrun=1"),
                "guest-last": (r"last cycle \d+", "last cycle 1"),
            }[case]
            updated, count = re.subn(pattern, sub, path.read_text(errors="replace"), count=1)
            assert count == 1
            path.write_text(updated)
            data["steps"][key]["sha256"] = data["evidence"][path.name] = digest(path)
        elif case == "missing":
            del data["evidence"]["agent.log"]
        elif case == "edited":
            (folder / "agent.log").write_text("changed")
        elif case == "skipped":
            del data["steps"]["ros"]
        elif case == "exit":
            data["steps"]["sil"]["exit"] = 1
        elif case == "driver":
            data["steps"]["style"]["command"][0] = "/test/unrelated/python3"
        elif case == "echo":
            data["steps"]["local-b-qemu"]["command"][0] = "echo"
        elif case == "backup":
            data["steps"]["microros-a-qemu"]["command"][1] += ".bak"
        elif case == "sil-root":
            data["steps"]["sil"]["command"][-1] = "/unrelated/traces"
        elif case.endswith("-args"):
            data["steps"][case.split("-")[0]]["command"].append("--help")
        elif case == "id":
            data["steps"]["ros"]["id"] = data["steps"]["host"]["id"]
        else:
            if case.startswith(("sil-", "ros-")):
                key = case.split("-")[0]
                path = folder / ("sil-report.json" if key == "sil" else "ros-packages.tsv")
                if key == "sil":
                    report = json_file(path)
                    report["results"]["straight"] = {}
                    path.write_text(json.dumps(report))
                else:
                    path.write_text("\n".join(row.split("\t")[0] for row in path.read_text().splitlines()))
                if case.endswith("-empty"):
                    log = folder / (key + ".log")
                    log.write_text(log.read_text().replace(data["evidence"][path.name], digest(path)))
                    data["steps"][key]["outputs"][path.name] = digest(path)
                    data["steps"][key]["sha256"] = data["evidence"][log.name] = digest(log)
            elif case == "child-error":
                path = folder / "ros.log"
                path.write_text("[ERROR] [bridge]: process has died [exit code 1]\n" + path.read_text())
                data["steps"]["ros"]["sha256"] = digest(path)
            elif case in {"slam-exit", "sim-exit", "sim-pid"}:
                path = folder / "ros.log"
                text = path.read_text()
                node = "virtual_slam-" if case == "slam-exit" else "simulator-"
                line = next(row for row in text.splitlines() if node in row and "finished cleanly" in row)
                replacement = line.split("[pid ")[0] + "[pid 0]" if case == "sim-pid" else ""
                path.write_text(text.replace(line, replacement, 1))
                data["steps"]["ros"]["sha256"] = digest(path)
            elif case == "failed-log":
                path = folder / "ros.log"
                path.write_text("FAILED: ROS\n")
                data["steps"]["ros"]["sha256"] = digest(path)
            elif case == "mode":
                shutil.copyfile(folder / "microros-b.json", path)
            elif case == "commit":
                record = json_file(path)
                record["source"]["commit"] = "0" * 40
                path.write_text(json.dumps(record))
            else:
                shutil.copyfile(folder / "local-a.json", path)
            data["evidence"][path.name] = digest(path)
        if case != "no-reference":
            index.write_text(json.dumps(data))
        try:
            validate(folder, current, records)
        except ValueError as error:
            if case in ("no-reference", "reindexed"):
                assert "original qualification" in str(error)
            else:
                assert "original qualification" not in str(error)
            print("PASS rejected", case, error)
        else:
            raise AssertionError(case)
print(f"PASS original receipt, {len(cases)} contradictory imports rejected")
