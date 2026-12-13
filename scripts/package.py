"""Produce internal software candidates only. No signing, publishing or flashing."""
import argparse
from datetime import datetime, timezone
from hashlib import sha256
import math
import re
import json
from pathlib import Path, PurePosixPath
import shutil
import subprocess
import sys
import tempfile

from agent_result import AGENT_PASS, check_agent
from firmware import BUILD, RECORD, digest, output, run, source
from image_check import qemu_cycle, verify
from layout import BOARD, ROOT, json_file, require
from ros_processes import check_processes
from sil_metrics import check_metrics

MODES = ("local", "microros", "mobile", "hybrid")


def sbom(commit):
    """SPDX source-level material list. SDK archives are also traced by the maps."""
    remote = "https://github.com/X-Gen-Lab/xplat-fishbot"
    platform = json_file(ROOT / "dependencies/xplat.lock.json")
    sdk = json_file(ROOT / BOARD / "target.json")["config"]
    items = [("xplat-fishbot", remote, commit),
             ("xplat", platform["url"], platform["revision"]),
             ("esp-idf", "https://github.com/espressif/esp-idf", sdk["sdk_commit"])]
    for url, revision in sorted(json_file(ROOT / "dependencies/repos.lock.json").values()):
        items.append((url.rsplit("/", 1)[-1], url, revision))
    url, revision = json_file(ROOT / "dependencies/mdns.lock.json")["mdns"]
    items.append(("espressif/mdns", url, revision))
    packages = [{"SPDXID": f"SPDXRef-pkg-{i}", "name": name, "versionInfo": rev,
                 "downloadLocation": f"git+{url}.git@{rev}", "filesAnalyzed": False,
                 "copyrightText": "NOASSERTION", "licenseDeclared": "NOASSERTION",
                 "licenseConcluded": "NOASSERTION"}
                for i, (name, url, rev) in enumerate(items)]
    packages[-1]["licenseDeclared"] = "Apache-2.0"
    dependencies = [tuple(line.split()[0].split("==")) for line in
                    (ROOT / "dependencies/mobile-host.lock").read_text().splitlines()]
    tools = json_file(ROOT / "clients/web/package-lock.json")["packages"]
    dependencies += [(p.removeprefix("node_modules/"), t["version"]) for p, t in tools.items() if p]
    for name, version in dependencies:
        packages.append({"SPDXID": f"SPDXRef-pkg-{len(packages)}", "name": name,
                         "versionInfo": version, "filesAnalyzed": False,
                         "downloadLocation": "NOASSERTION", "copyrightText": "NOASSERTION",
                         "licenseDeclared": "NOASSERTION", "licenseConcluded": "NOASSERTION"})
    relations = [{"spdxElementId": "SPDXRef-pkg-0", "relationshipType": "DEPENDS_ON",
                  "relatedSpdxElement": p["SPDXID"]} for p in packages[1:]]
    timestamp = int(output("git", "show", "-s", "--format=%ct", commit))
    created = datetime.fromtimestamp(timestamp, timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    return {"spdxVersion": "SPDX-2.3", "dataLicense": "CC0-1.0", "SPDXID": "SPDXRef-DOCUMENT",
            "name": "FishBot source inputs", "documentNamespace": f"{remote}/sbom/{commit}",
            "creationInfo": {"creators": ["Tool: fishbot-package"], "created": created},
            "documentDescribes": ["SPDXRef-pkg-0"], "packages": packages,
            "relationships": relations}


def checked_record(mode, current):
    record = json_file(BUILD / mode / RECORD)
    require(record["mode"] == mode and not record["incremental"] and
            record["source"] == current and current["clean"], "not a clean cold build of HEAD")
    require(record["image"] == verify(mode), f"{mode}: image, configuration or input drift")
    return record


ROS_CHECK = 'if [[ -n "$1" ]]; then source "$1"; fi; exec bash scripts/ros_check.sh "$2"'


MOBILE_ROS = ('if [[ -n "$1" ]]; then source "$1"; fi; source /opt/ros/humble/setup.bash; '
              'source "$2/install/setup.bash"; export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=86; '
              'export FISHBOT_ROS_BROWSER="$2/browser"; exec bash scripts/mobile.sh --test-ros')


def check_commands(steps, driver):
    """Verify the whole argv for each checkout, including shared output roots."""
    for key, step in steps.items():
        cmd = step["command"]
        require(isinstance(cmd, list) and all(isinstance(arg, str) for arg in cmd),
                f"invalid arguments: {key}")
    sil = steps["sil"]["command"]
    require(len(sil) == 4 and PurePosixPath(sil[3]).is_absolute(), "invalid trace directory")
    root = PurePosixPath(sil[3]).parent
    style, ros, agent = (steps[key]["command"] for key in ("style", "ros", "agent"))
    require(len(style) == 5 and style[0] == driver
            and style[1:4] == ["-B", "scripts/style.py", "--nexus"] and style[4], "wrong style command")
    require(len(ros) == 6 and ros[:4] == ["bash", "-ec", ROS_CHECK, "ros"] and
            ros[5] == str(root / "ros"), "wrong ROS command")
    require(len(agent) == 5 and agent[:3] == ["bash", "scripts/agent_check.sh", str(root / "agent")]
            and all(PurePosixPath(s).is_absolute() for s in agent[3:]), "wrong agent command")
    require(steps["host"]["command"] == ["bash", "scripts/build.sh", "host"] and
            sil == ["bash", "scripts/build.sh", "sil", str(root / "traces")], "wrong software gate")
    for slot in "ab":
        require(steps[f"web-{slot}"]["command"] == ["bash", "scripts/web.sh", "build"],
                "wrong web assembly")
    require(steps["integration"]["command"] == ["bash", "scripts/mobile.sh", "--test"]
            and steps["browser"]["command"] ==
            ["bash", "scripts/web.sh", "browser", str(root / "browser")]
            and steps["gateway"]["command"] ==
            ["bash", "-ec", MOBILE_ROS, "ros", ros[4], ros[5]], "wrong mobile execution")
    for mode in MODES:
        for slot in "ab":
            key = f"{mode}-{slot}"
            target = root / slot / "build" / mode / ("current" if mode == "local" else "build")
            require(steps[key]["command"] == ["bash", "scripts/build.sh", mode] and
                    steps[key + "-qemu"]["command"] == ["bash", "scripts/qemu.sh", str(target)],
                    f"wrong build or QEMU command: {key}")


def check_sil(path, cases, log):
    report = json_file(path)
    host, results = report["host"], report["results"]
    require(set(results) == set(cases["cases"]) and
            host["steps"] == cases["steps"] * len(cases["cases"]) and
            0 <= host["deadline_misses"] <= host["steps"] and
            0 < host["p50_ns"] <= host["p95_ns"] <= host["p99_ns"] <= host["p100_ns"] and
            host["elapsed_s"] > 0 and host["simulated_seconds_per_second"] > 0 and
            f"Host ASan/UBSan step + plant {host}" in log, "incomplete SIL observations")
    for name, result in results.items():
        metrics = {"wheel_mae_mps", "peak_position_error_m", "peak_yaw_error_rad"}
        if name == "straight":
            metrics.update(("encoder_mae_mps", "settling_s", "overshoot_mps", "steady_mae_mps"))
        require(isinstance(result, dict) and set(result) == metrics | {"timeline", "sha256"} and
                all(type(result[k]) in (int, float) and math.isfinite(result[k]) and result[k] >= 0
                    for k in metrics) and re.fullmatch("[a-f0-9]{64}", result["sha256"]) and
                result["timeline"] and f"PASS SIL {name} {result['timeline']}" in log,
                f"invalid SIL observation: {name}")
        check_metrics(name, cases["cases"][name], result)


def check_ros(path, log):
    rows = path.read_text().splitlines()
    require(rows and rows[0] == "name\tversion\tpackage_xml_sha256", "invalid ROS manifest")
    versions = {}
    for row in rows[1:]:
        fields = row.split("\t")
        require(len(fields) == 3 and fields[0] and fields[0] not in versions and
                fields[1].strip() and fields[1] != "None" and re.fullmatch("[a-f0-9]{64}", fields[2]),
                "invalid or duplicate ROS package")
        versions[fields[0]] = fields[1]
    lines = set(log.splitlines())
    for name in ("fishbot_interfaces", "fishbot_bringup", "slam_toolbox", "nav2_bringup",
                 "rclpy", "rclcpp", "rosidl_default_generators", "rmw_fastrtps_cpp", "robot_state_publisher"):
        require(name in versions and f"{name} {versions[name]}" in lines, f"wrong ROS runtime: {name}")


# Independent checklist for the full run in tests/mobile/browser.py.
BROWSER_SCENARIOS = (
    "chromium portrait, landscape, small screen",
    "chromium custom speed and 62% ceiling confirmed by C worker",
    "Chromium real touch move, pointer isolation, release to idle",
    "Chromium reverse, touchCancel",
    "chromium mecanum lateral, blur revocation",
    "chromium independent rotation, software stop",
    "chromium monitor, local capability, diagnostics and reconnect",
    "desktop, dual client isolation, pagehide",
    "observe-only control interlock",
    "latched fault feedback",
    "invalid virtual sensors",
    "virtual differential arc",
    "webkit portrait, landscape, small screen",
    "webkit custom speed and 62% ceiling confirmed by C worker",
    "WebKit touch release and continuous pointer",
    "webkit mecanum lateral, blur revocation",
    "webkit independent rotation, software stop",
    "webkit monitor, local capability, diagnostics and reconnect",
)


def check_browser(text):
    passed = [line[5:] for line in text.splitlines() if line.startswith("PASS ")]
    require(passed[-2:] == [f"{len(BROWSER_SCENARIOS)} browser scenarios", "mobile browser matrix"]
            and sorted(passed[:-2]) == sorted(BROWSER_SCENARIOS), "partial browser matrix")


def validate(evidence, current, records):
    """Check internal consistency of a local run. This is not a signature."""
    index = evidence / "checks.json"
    require(index.is_file() and not index.is_symlink(), "missing original index")
    original = digest(index)
    receipt = json_file(index)
    hashes, steps = receipt["evidence"], receipt["steps"]
    require(receipt["commit"] == current["commit"] and
            receipt["images"] == {k: r["image"]["hashes"] for k, r in records.items()},
            "qualification evidence mismatches the candidate")
    cases = json_file(ROOT / "simulation/scenarios.json")
    pairs = len(cases["cases"]) * (len(cases["cases"]) - 1)
    logs = {"style": "PASS style 14.0.6/0.29.2",
            "host": "PASS FishBot software checks",
            "sil": f"PASS SIL rejected ordered mismatches {pairs}",
            "ros": "PASS Humble bridge, diagnostics, simulation and navigation",
            "web-a": "PASS locked Web build", "web-b": "PASS locked Web build",
            "integration": "PASS Mobile v1 production loop", "browser": "PASS mobile browser matrix",
            "gateway": "PASS mobile integration, physical topic isolation and finalized lifecycle",
            "agent": AGENT_PASS}
    required = {"ros-packages.tsv", "sil-report.json"}
    for mode in MODES:
        for slot in "ab":
            key = f"{mode}-{slot}"
            required.add(key + ".json")
            logs[key + "-qemu"] = "PASS ESP32-S3 QEMU boot, offline disabled"
    required.update(k + ".log" for k in logs)
    require(set(hashes) == required and set(steps) == set(logs) |
            {f"{m}-{s}" for m in MODES for s in "ab"}, "incomplete qualification evidence")
    for name in required:
        path = evidence / name
        require(path.is_file() and not path.is_symlink() and digest(path) == hashes[name],
                f"evidence drift: {name}")
    check_commands(steps, records["local"]["driver_python"]["path"])
    identities = set()
    for key, step in steps.items():
        slot = key.split("-")[1] if "-" in key else "a"
        require(re.fullmatch("[0-9a-f]{32}", step["id"]) and step["id"] not in identities
                and step["checkout"] == slot and type(step["exit"]) is int and step["exit"] == 0
                and re.fullmatch("[0-9a-f]{64}", step["sha256"]), f"invalid execution: {key}")
        identities.add(step["id"])
        if key in logs:
            marker = logs[key]
            text = (evidence / (key + ".log")).read_text(errors="replace")
            require(step["sha256"] == hashes[key + ".log"] and marker in text,
                    f"unconfirmed result: {key}")
            if key in ("host", "agent", "ros", "web-a", "web-b", "gateway", "browser", "integration"):
                require(text.rstrip().endswith(marker), f"incomplete result: {key}")
            require(not re.search(r"(?m)^(?:Traceback \(most recent call last\):|AssertionError\b|FAIL(?:ED)?\b)",
                                  text), f"failed execution: {key}")
            if key in ("web-a", "web-b"):
                for file, signature in records["mobile"]["web"].items():
                    require(signature + "  " + file in text, "different web bundle")
            if key == "integration":
                require("PASS two gateway instances" in text and
                        "PASS WebSocket 511/512 accepted and 513 refused" in text and
                        "PASS RUN and disabled feedback us" in text and
                        "PASS connections 1000 " in text and "PASS concurrent claims" in text and
                        text.count("PASS motion ") == 5 and text.count("PASS fault ") == 5,
                        "missing mobile motion, reconnect or fault results")
            if key == "browser":
                check_browser(text)
            if key == "gateway":
                require("PASS ROS teleop excluded between claim and ARM" in text and
                        "PASS mobile live occupancy grid" in text and
                        "PASS read-only UTC synthetic DDS feedback" in text and
                        "PASS goal and Nav2 terminal feedback" in text and
                        "PASS mobile Nav2 goal x=0.55," in text and
                        "PASS mobile navigation stream expired" in text and
                        "PASS real action cancellation" in text and
                        "PASS manual reverse, foreign teleop denied" in text,
                        "missing navigation handover or stop")
            if key == "agent":
                require(text.rstrip().splitlines()[-1] == AGENT_PASS, "invalid Agent verdict")
                check_agent(text.rstrip().removesuffix(AGENT_PASS))
            if key in ("sil", "ros"):
                name = "sil-report.json" if key == "sil" else "ros-packages.tsv"
                require(step.get("outputs") == {name: hashes[name]} and
                        f"PASS {name} {hashes[name]}" in text.splitlines(), f"unbound output: {name}")
            if key == "ros":
                check_ros(evidence / name, text)
                check_processes(text)
                goal = re.findall(r"(?m)^PASS Nav2 NavigateToPose goal 0\.55 m, odom ([\d.-]+) m, "
                                  r"(\d+) drive frames, revoked, no hardware-topic traffic$", text)
                shared = re.findall(r"(?m)^PASS monotonic simulation clock, co-sampled scan/TF/odom/joints (\d+)$",
                                    text)
                require("PASS navigation starts with both writers, keeps stepping after disconnect" in text and
                        "PASS DDS signed pivot" in text and len(goal) == len(shared) == 1 and
                        .420 <= float(goal[0][0]) <= .680 and int(goal[0][1]) > 0 and int(shared[0]) >= 2,
                        "missing or inconsistent DDS or navigation result")
            if key == "sil":
                check_sil(evidence / name, cases, text)
                require("PASS shaft speed 0.012" in text and "PASS sustained load 18" in text and
                        "PASS loaded reversals" in text and
                        text.rstrip().endswith(f"PASS {name} {hashes[name]}"), "missing low-speed regression")
            if key.endswith("-qemu"):
                mode = key.split("-")[0]
                flash = records[mode]["image"]["flash"]
                boot = f"PASS verified virtual flash {mode} {flash['sha256']} {flash['segments'][-1]['sha256']}"
                last = qemu_cycle(text)
                require(boot in text.splitlines() and
                        text.rstrip().splitlines()[-1] == f"{marker}, last cycle {last}",
                        f"wrong QEMU input: {key}")
            continue
        mode = key.split("-")[0]
        r = json_file(evidence / (key + ".json"))
        run_record = r.pop("execution")
        actual = sha256((json.dumps(r, indent=2, sort_keys=True) + "\n").encode()).hexdigest()
        require(run_record == dict(step, record=actual)
                and r["source"] == current and r["mode"] == mode and not r["incremental"]
                and r["image"]["mode"] == mode and r["seconds"] > 0 and
                {k: v for k, v in r.items() if k != "seconds"} ==
                {k: v for k, v in records[mode].items() if k != "seconds"},
                f"wrong checkout, build or mode: {key}")
    reference = evidence.parent / "receipt.sha256"
    require(reference.is_file() and not reference.is_symlink() and
            reference.read_text() == f"{original}  receipt/checks.json\n" and digest(index) == original,
            "receipt differs from the original qualification")
    return hashes


def bundle(dest, evidence=None):
    dest = dest.absolute()
    require(not dest.resolve().is_relative_to(ROOT) and not dest.exists() and
            not dest.is_symlink(), "use a new directory outside the checkout")
    current = source()
    require(current["clean"], "candidate packaging requires a clean Git checkout")
    commit = current["commit"]
    version = json_file(ROOT / "src/component.json")["version"]
    run(sys.executable, "-B", "scripts/check_reference.py")
    records = {mode: checked_record(mode, current) for mode in MODES}
    require(all(r["version"] == version for r in records.values()), "version drift")
    for key in ("sdk", "tools", "python", "driver_python", "xplat", "submodules", "products"):
        require(all(record[key] == records["local"][key] for record in records.values()),
                f"inconsistent {key}")
    require(len({r["image"]["plan_sha256"] for r in records.values()}) == 1,
            "different XPlat compositions")
    require(records["mobile"]["web"] == records["hybrid"]["web"] and
            records["mobile"]["mdns"] == records["hybrid"]["mdns"] and
            records["microros"]["repos"] == records["hybrid"]["repos"], "dependency drift")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        root = Path(tmp) / "candidate"
        root.mkdir()
        run("git", "archive", "--format=tar.gz", "--prefix=fishbot/",
            "--output", root / "source.tar.gz", commit)
        # Never package untracked settings or ignored files alongside the reviewed inputs.
        paths = subprocess.check_output(["git", "ls-tree", "-r", "-z", "--name-only",
                                         commit, "--", "dependencies", "config", "notices"])
        for name in paths.decode().split("\0"):
            if name:
                dest_file = root / name
                dest_file.parent.mkdir(parents=True, exist_ok=True)
                dest_file.write_bytes(subprocess.check_output(["git", "show", f"{commit}:{name}"]))
        for mode, record in records.items():
            source_dir = BUILD / mode
            out = source_dir / ("current" if mode == "local" else "build")
            target = root / mode
            target.mkdir()
            for name, tag in record["image"]["hashes"].items():
                shutil.copyfile(out / name, target / name)
                require(digest(target / name) == tag, f"copy drift: {name}")
            for obj in record["image"]["flash"]["segments"][:2]:
                dest_image = target / obj["file"]
                dest_image.parent.mkdir(exist_ok=True)
                shutil.copyfile(out / obj["file"], dest_image)
                require(digest(dest_image) == obj["sha256"], "boot image drift")
            shutil.copyfile(source_dir / RECORD, target / RECORD)
        (root / "web").mkdir()
        for name, tag in records["mobile"]["web"].items():
            shutil.copyfile(ROOT / "clients/web/dist" / name, root / "web" / name)
            require(digest(root / "web" / name) == tag, "unbound web bundle")
        (root / "sbom.spdx.json").write_text(json.dumps(sbom(commit), indent=2) + "\n")
        if evidence:
            tag_before = digest(evidence / "checks.json")
            hashes = validate(evidence, current, records)
            (root / "evidence").mkdir()
            for name, tag in hashes.items():
                copied = root / "evidence" / name
                shutil.copyfile(evidence / name, copied)
                require(digest(copied) == tag, f"copy drift: {name}")
            shutil.copyfile(evidence / "checks.json", root / "checks.json")
            require(digest(root / "checks.json") == tag_before and
                    json_file(root / "checks.json")["evidence"] == hashes, "receipt changed")
        (root / "RELEASE.md").write_text(
            f"# FishBot {version} 内部软件验证候选\n\n"
            f"源码提交 `{commit}`。本包用于离线验证，禁止用于实车驱动。\n\n"
            "本车独立 Mobile 固件在专用配置和授权下可产生驱动输出，即使 `commissioned=false`。"
            "独立审核、QA、远端 CI 与发行授权必须另行确认。"
            "板级 M2 起转、轮位、超声、IMU、真实网络和负载均未签收。"
            "配置、程序与 ROS 2 同源，完整重建说明见源码包的 README.md 和 docs/build.md。"
            "SPDX 列出直接锁定源码，实际链接库详见四个 MAP，许可范围见 notices。\n\n"
            + ("同提交隔离复验见 checks.json。\n" if evidence else
               "本次只核对冷构建和工件，未附完整测试或资格结论。\n"))
        paths = sorted(p for p in root.rglob("*") if p.is_file())
        sums = "".join(f"{digest(p)}  {p.relative_to(root).as_posix()}\n" for p in paths)
        (root / "SHA256SUMS").write_text(sums)
        run("sha256sum", "--check", "SHA256SUMS", cwd=root)
        require(source() == current, "candidate changed during packaging")
        root.rename(dest)
    print("INTERNAL ONLY", commit, "SHA256SUMS", digest(dest / "SHA256SUMS"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--evidence", type=Path)
    args = parser.parse_args()
    bundle(args.out, args.evidence)
