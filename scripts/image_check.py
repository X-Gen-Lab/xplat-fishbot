"""Check the actual translation units, effective configuration and linked images."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import re
import sys

from brownout import verify_path
from flash import flash_record
from layout import ROOT, json_file, require


def qemu_cycle(text):
    """Use the same guest observations at execution and receipt import."""
    if not __debug__:
        raise RuntimeError("QEMU checks require Python assertions")
    rows = re.findall(r"fishbot: n=(\d+) state=(\d+) reason=(\d+) disabled=(\d+) commissioned=(\d+)", text)
    require(len(rows) >= 3 and int(rows[-1][0]) > 150, f"insufficient QEMU observations: {rows}")
    require(all(row[1:] == ("1", "0", "1", "0") for row in rows), "unexpected QEMU state")
    require(all(int(b[0]) > int(a[0]) for a, b in zip(rows, rows[1:])), "stalled QEMU clock")
    require(not re.search(r"overrun=[1-9]|timing: first=|Guru Meditation|abort\(\)", text),
            "QEMU fault or overrun")
    return int(rows[-1][0])


def sha(path):
    return sha256(path.read_bytes()).hexdigest()


def compare_stage(base, plan, ros):
    out = base / "build"
    desc = json_file(out / "project_description.json")
    require(desc["target"] == plan["build"]["config"]["board"] and
            desc["project_version"] == plan["packages"]["fishbot.app"]["version"],
            "wrong target or version")
    settings = set((base / "sdkconfig").read_text().splitlines())
    require("CONFIG_APP_REPRODUCIBLE_BUILD=y" in settings, "reproducible IDF image required")
    for defaults in ["platform.defaults", "idf.defaults"] + (["defaults"] if ros else []):
        for line in (base / defaults).read_text().splitlines():
            if line.startswith("CONFIG_"):
                key, _, value = line.partition("=")
                require((f"# {key} is not set" if value == "n" else line) in settings,
                        f"effective config differs: {key}")

    main = base / "main"
    for field in ("sources", "headers"):
        for src in plan["packages"]["fishbot.app"][field]:
            path = src.removeprefix("project/src/")
            require(sha(main / path) == sha(ROOT / "src" / path), f"app drift: {src}")
    for path, content in plan["generated"].items():
        require((main / Path(path).name).read_text() == content, f"binding drift: {path}")
    components = base / "components"
    for name, digest in json_file(components / "xplat-components.json")["files"].items():
        require(sha(components / name) == digest, f"component drift: {name}")
        if "/tree/project/" in name:
            require(digest == sha(ROOT / name.split("/tree/project/")[1]), name)
    if ros:
        for p in (ROOT / "integrations/microros/main").iterdir():
            if p.suffix in {".c", ".h"}:
                require(sha(main / p.name) == sha(p), f"integration drift: {p}")
        for p in (ROOT / "ros2/src/fishbot_interfaces/msg").glob("*.msg"):
            for folder in [base / "extra_ros_packages",
                           components / "micro_ros_espidf_component/micro_ros_src/src/extra_packages"]:
                require(sha(folder / "fishbot_interfaces/msg" / p.name) == sha(p),
                        f"message drift: {p}")


def verify(mode, base=None, locked=None):
    require(mode in {"local", "microros"}, "unknown product")
    ros = mode == "microros"
    locked = not ros if locked is None else locked
    base = base or ROOT / "build" / mode
    out = base / ("current" if locked else "build")
    plan = json_file(out / "composition.json" if locked else base / "resolved.json")
    for path, tag in plan["inputs"].items():
        if path.startswith("project/"):
            require(sha(ROOT / path.removeprefix("project/")) == tag, f"source drift: {path}")
    wanted = [Path(x).name for x in plan["sources"]]
    if ros:
        wanted += ["network.c", "session.c"]
    if not locked:
        compare_stage(base, plan, ros)
        entries = json_file(out / "compile_commands.json")
        inputs = []
        for e in entries:
            path = Path(e["file"])
            if path.is_relative_to(base / "main") or (
                    path.is_relative_to(base / "components") and
                    path.relative_to(base / "components").parts[0].startswith("xp_")):
                require(path.resolve().is_relative_to(base), f"unstaged input: {path}")
                if (base / "main") in path.parents:
                    require(("-DFISHBOT_ROS=1" in e["command"]) == ros,
                            f"wrong assembly: {path.name}")
                inputs.append(path.name)
        require(Counter(inputs) == Counter(wanted), "compiled source mismatch")
    require(len(set(wanted)) == len(wanted), "ambiguous compilation units")
    stem, link = ("app", "link.map") if locked else ("fishbot_v3", "fishbot_v3.map")
    text = (out / link).read_text(encoding="utf-8")
    actual = re.findall(r"^esp-idf/(?:main|xp_\w+)/lib\w+\.a\((\w+\.c)\.obj\)", text, re.M)
    require(Counter(wanted) == Counter(actual), f"linked units: {actual} != {wanted}")
    require(("libmicroros.a(" in text) == ros, "wrong transport linkage")
    paths = [stem + ".bin", stem + ".elf", link]
    hashes = {name: sha(out / name) for name in paths}
    if locked:
        published = json_file(out / "manifest.json")["files"]
        require(all(sha(out / name) == h for name, h in published.items()) and
                hashes.items() <= published.items(), "bad native manifest")
    size = (out / paths[0]).stat().st_size
    require(0 < size <= 0x177000, f"application partition overflow: {size}")
    result = dict(mode=mode, inputs=sorted(actual), bytes=size, hashes=hashes,
                  config_sha256=sha((out if locked else base) / "sdkconfig"),
                  plan_sha256=sha(out / "composition.json" if locked else base / "resolved.json"))
    result["brownout"] = verify_path(out / paths[1], text, (out if locked else base) / "sdkconfig")
    result["flash"] = flash_record(out, locked, plan["packages"]["fishbot.app"]["version"])
    if ros:
        result["microros_sha256"] = sha(base / "components/micro_ros_espidf_component/libmicroros.a")
    print(json.dumps(result, sort_keys=True))
    print("PASS", mode, len(actual), "linked units and firmware hashes")
    return result


if __name__ == "__main__":
    if sys.argv[1] == "--qemu":
        cycle = qemu_cycle(Path(sys.argv[2]).read_text(errors="replace"))
        print("PASS ESP32-S3 QEMU boot, offline disabled, last cycle", cycle)
    else:
        verify(sys.argv[1])
