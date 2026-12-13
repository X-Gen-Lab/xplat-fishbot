"""Use real completed observations. Re-index contradictory files and require rejection."""
import json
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
for case in ("missing", "edited", "mode", "commit", "repeated", "failed-log", "skipped", "exit", "id",
             "sil-substitute", "ros-substitute", "sil-empty", "ros-empty", "child-error", "slam-exit",
             "sim-exit", "sim-pid", "echo", "backup", "host-args", "ros-args", "agent-args", "sil-root", "style-args", "driver"):
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp) / "receipt"
        shutil.copytree(original, folder)
        index = folder / "checks.json"
        data = json_file(index)
        path = folder / "local-b.json"
        if case == "missing":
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
        index.write_text(json.dumps(data))
        try:
            validate(folder, current, records)
        except ValueError as error:
            print("PASS rejected", case, error)
        else:
            raise AssertionError(case)
print("PASS original receipt, 25 contradictory imports rejected")
