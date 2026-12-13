"""Check the actual translation units, effective configuration and linked images."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import re
import sys

from brownout import verify_path
from mobile_assets import MOBILE_HEADERS, MOBILE_SOURCES, mdns_tree, web_image
from flash import flash_record
from layout import ROOT, json_file, require


def qemu_cycle(text):
    """Use the same guest observations at execution and receipt import."""
    if not __debug__:
        raise RuntimeError("QEMU checks require Python assertions")
    rows = re.findall(r"fishbot: n=(\d+) state=(\d+) reason=(\d+) disabled=(\d+) commissioned=(\d+)", text)
    require(len(rows) >= 3 and int(rows[-1][0]) > 150, f"insufficient QEMU observations: {rows}")
    require(all(row[1:] == ("1", "0", "1", "0") for row in rows), "unexpected QEMU state")
    # Default-zero snapshots alone do not show that the sensor task ran.
    warnings = re.findall(r"(?m)^W \(\d+\) supply: ADC unavailable\r?$", text)
    require(len(warnings) == 1 and "supply: ADC release failed" not in text,
            "expected a single clean ADC fallback in QEMU")
    lines = [line for line in text.splitlines() if "fishbot: n=" in line]
    require(len(lines) == len(rows) and
            all(re.search(r"\blocal_manual=0 active_mask=1 input_mv=0 supply_ready=0\b", line)
                for line in lines), "unexpected virtual drive mask, manual mode or supply")
    require(all(int(b[0]) > int(a[0]) for a, b in zip(rows, rows[1:])), "stalled QEMU clock")
    require(not re.search(r"overrun=[1-9]|timing: first=|Guru Meditation|abort\(\)", text),
            "QEMU fault or overrun")
    return int(rows[-1][0])


def sha(path):
    return sha256(path.read_bytes()).hexdigest()


def check_mobile_timers(settings):
    """Verify the generated timer placement even if a defaults layer is dropped."""
    for option in ("ESP_TIMER_TASK_AFFINITY=0x1", "ESP_TIMER_TASK_AFFINITY_CPU1=y",
                   "ESP_TIMER_ISR_AFFINITY_CPU1=y", "ESP_WIFI_TASK_PINNED_TO_CORE_0=y"):
        require("CONFIG_" + option in settings, f"wrong Mobile timer or Wi-Fi core: {option}")


def compare_stage(base, plan, ros, mobile):
    out = base / "build"
    desc = json_file(out / "project_description.json")
    require(desc["target"] == plan["build"]["config"]["board"] and
            desc["project_version"] == plan["packages"]["fishbot.app"]["version"],
            "wrong target or version")
    settings = set((base / "sdkconfig").read_text().splitlines())
    require("CONFIG_APP_REPRODUCIBLE_BUILD=y" in settings, "reproducible IDF image required")
    layers = ["platform.defaults", "idf.defaults"] + (["defaults"] if ros else [])
    if mobile:
        check_mobile_timers(settings)
        layers.append("esp.defaults")
    elif ros:
        layers.append("ros.defaults")
    for defaults in layers:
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
    if mobile:
        for name in MOBILE_SOURCES + MOBILE_HEADERS:
            require(sha(main / name) == sha(ROOT / "integrations/mobile" / name), f"mobile drift: {name}")
        require(sha(base / "esp.defaults") == sha(ROOT / "integrations/mobile/esp.defaults"),
                "mobile configuration drift")
        require((main / "console.gz").read_bytes() == web_image()[0], "wrong staged Web UI")
    if ros or mobile:
        for p in (ROOT / "integrations/microros/main").iterdir():
            if p.name == "session.c" and not ros:
                continue
            if p.suffix in {".c", ".h"}:
                require(sha(main / p.name) == sha(p), f"integration drift: {p}")
    if ros:
        for p in (ROOT / "ros2/src/fishbot_interfaces/msg").glob("*.msg"):
            for folder in [base / "extra_ros_packages",
                           components / "micro_ros_espidf_component/micro_ros_src/src/extra_packages"]:
                require(sha(folder / "fishbot_interfaces/msg" / p.name) == sha(p),
                        f"message drift: {p}")


def verify(mode, base=None, locked=None):
    require(mode in {"local", "microros", "mobile", "hybrid"}, "unknown product")
    ros = mode in ("microros", "hybrid")
    mobile = mode in ("mobile", "hybrid")
    locked = mode == "local" if locked is None else locked
    base = base or ROOT / "build" / mode
    out = base / ("current" if locked else "build")
    plan = json_file(out / "composition.json" if locked else base / "resolved.json")
    for path, tag in plan["inputs"].items():
        if path.startswith("project/"):
            require(sha(ROOT / path.removeprefix("project/")) == tag, f"source drift: {path}")
    wanted = [Path(x).name for x in plan["sources"]]
    if ros or mobile:
        wanted.append("network.c")
    if ros:
        wanted.append("session.c")
    if mobile:
        wanted.extend(MOBILE_SOURCES)
    if not locked:
        compare_stage(base, plan, ros, mobile)
        entries = json_file(out / "compile_commands.json")
        inputs = []
        for e in entries:
            path = Path(e["file"])
            if path.is_relative_to(base / "main") or (
                    path.is_relative_to(base / "components") and
                    path.relative_to(base / "components").parts[0].startswith("xp_")):
                require(path.resolve().is_relative_to(base), f"unstaged input: {path}")
                if (base / "main") in path.parents:
                    require(("-DFISHBOT_ROS=1" in e["command"]) == ros and
                            ("-DFISHBOT_MOBILE=1" in e["command"]) == mobile,
                            f"wrong assembly: {path.name}")
                inputs.append(path.name)
        require(Counter(inputs) == Counter(wanted), "compiled source mismatch")
    require(len(set(wanted)) == len(wanted), "ambiguous compilation units")
    stem, link = ("app", "link.map") if locked else ("fishbot_v4", "fishbot_v4.map")
    text = (out / link).read_text(encoding="utf-8")
    actual = re.findall(r"^esp-idf/(?:main|xp_\w+)/lib\w+\.a\((\w+\.c)\.obj\)", text, re.M)
    require(Counter(wanted) == Counter(actual), f"linked units: {actual} != {wanted}")
    require(("libmicroros.a(" in text) == ros, "wrong transport linkage")
    paths = [stem + ".bin", stem + ".elf", link]
    hashes = {name: sha(out / name) for name in paths}
    if mobile:
        require("libesp_https_server.a(" in text and "libmdns.a(" in text, "missing HTTPS or mDNS")
        payload, _ = web_image()
        require((out / paths[0]).read_bytes().count(payload) == 1 and
                (out / paths[1]).read_bytes().count(payload) == 1, "missing or duplicate Web UI")
    if locked:
        published = json_file(out / "manifest.json")["files"]
        require(all(sha(out / name) == h for name, h in published.items()) and
                hashes.items() <= published.items(), "bad native manifest")
    size = (out / paths[0]).stat().st_size
    require(0 < size <= 0x177000, f"application partition overflow: {size}")
    result = dict(mode=mode, inputs=sorted(actual), bytes=size, hashes=hashes,
                  config_sha256=sha((out if locked else base) / "sdkconfig"),
                  plan_sha256=sha(out / "composition.json" if locked else base / "resolved.json"))
    if mobile:
        tree = mdns_tree(base / "components/mdns")
        require((base / "mdns.sha256").read_text() == tree + "\n", "mDNS input drift")
        result["mdns_tree"] = tree
        result["web_bytes"] = len(payload)
        result["web_sha256"] = sha(base / "main/console.gz")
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
