"""XPlat v0.6.0 resolve -> checked pin table -> native ESP-IDF stage."""
import argparse
import hashlib
from layout import BOARD, EXPORT, child, inspect_tree, json_file, require
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from mobile_assets import MOBILE_HEADERS, MOBILE_SOURCES, web_image
from check_board import ROOT, resolve, signals_of, verify


def pin_table(plan):
    verify(plan)
    s = signals_of(plan)
    rows = []
    for i in range(1, 5):
        row = [s[f"m{i}-{key}"] for key in ("in1", "in2", "p3", "p4")]
        rows.append("    {" + ", ".join(map(str, row)) + "}")
    return ("/* Generated from resolved board routes. See scripts/prepare.py. */\n"
            "#ifndef FISHBOT_PINS_H\n#define FISHBOT_PINS_H\n"
            "static const int motor_pins[4][4] = {\n" + ",\n".join(rows) + "\n};\n"
            f"enum {{ TRIG_PIN = {s['sonar.trig']}, ECHO_PIN = {s['sonar.echo']}, "
            f"SUPPLY_PIN = {s['supply.sense']} }};\n#endif\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("xplat", type=Path)
    parser.add_argument("--write-pins", action="store_true")
    parser.add_argument("--stage", type=Path)
    parser.add_argument("--mode", choices=("local", "microros", "mobile", "hybrid"),
                        default="microros", help="select the exported product assembly")
    args = parser.parse_args()
    inspect_tree()
    repo = args.xplat.resolve()
    rev = subprocess.check_output(["git", "-C", repo, "rev-parse", "HEAD"], text=True).strip()
    if rev != json_file(ROOT / "dependencies/xplat.lock.json")["revision"]:
        raise ValueError("XPlat checkout must be v0.6.0")
    require(not subprocess.check_output(["git", "-C", repo, "status",
            "--porcelain", "--untracked-files=normal"]), "dirty XPlat checkout")
    cli = repo / "xplat.py"
    with tempfile.TemporaryDirectory() as tmp:
        plan = resolve(cli, ROOT, Path(tmp) / "resolved.json")
        header = ROOT / "ports/esp_idf/private/board_pins.h"
        pins = pin_table(plan)
        if args.write_pins:
            header.write_text(pins, encoding="utf-8")
        if header.read_text(encoding="utf-8") != pins:
            raise ValueError("board_pins.h differs from resolved IR")
        if not args.stage:
            return
        stage = args.stage.absolute()
        require(not stage.exists() and stage.resolve() == stage, "stage must be new")
        export = Path(tmp) / "export"
        subprocess.run([sys.executable, cli, "idf", "export", "--module", "fishbot.board",
                        "--project", ROOT / "project.json", "--out-dir", export], check=True)
        check_export(plan, export)
        with tempfile.TemporaryDirectory(dir=stage.parent) as staging:
            job = Path(staging) / "product"
            assemble(plan, job, repo, args.mode in ("microros", "hybrid"),
                     args.mode in ("mobile", "hybrid"))
            shutil.copytree(export, job / "components")
            shutil.copy2(Path(tmp) / "resolved.json", job / "resolved.json")
            job.rename(stage)


def check_export(plan, export):
    info = json_file(export / "xplat-components.json")
    require(sorted(info["components"]) == sorted(EXPORT), "unexpected export closure")
    files = {p.relative_to(export).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
             for p in export.rglob("*") if p.is_file() and p != export / "xplat-components.json"}
    require(info["files"] == files, "unexpected export contents")
    expected = {src for key in EXPORT for field in ("sources", "headers")
                for src in plan["packages"][key][field] if src.startswith("project/")}
    paths = [name.split("/tree/")[1] for name in files if "/tree/project/" in name]
    require(sorted(paths) == sorted(expected), "missing or duplicate component source")
    for name in files:
        if "/tree/project/" in name:
            require((export / name).read_bytes() ==
                    child(ROOT, name.split("/tree/project/")[1]).read_bytes(),
                    f"export drift: {name}")


def assemble(plan, stage, repo, ros, mobile=False):
    spec = plan["packages"][plan["application"]]
    template = ROOT / "integrations/microros"
    main = stage / "main"
    main.mkdir(parents=True)
    templates = ["CMakeLists.txt"]
    if ros:
        templates.extend(["defaults", "app-colcon.meta"])
        if not mobile:
            templates.append("ros.defaults")
    for name in templates:
        shutil.copyfile(child(template, name), stage / name)
    for file in (template / "main").iterdir():
        if file.name == "CMakeLists.txt" or (ros and file.suffix in {".c", ".h"}):
            shutil.copyfile(child(template / "main", file.name), main / file.name)
    if mobile:
        service = ROOT / "integrations/mobile"
        if not ros:
            for name in ("network.c", "network.h"):
                shutil.copyfile(child(template / "main", name), main / name)
        for name in MOBILE_SOURCES + MOBILE_HEADERS:
            shutil.copyfile(child(service, name), main / name)
        shutil.copyfile(child(service, "esp.defaults"), stage / "esp.defaults")
        (main / "console.gz").write_bytes(web_image()[0])
    for path, content in plan["generated"].items():
        require(path in {"generated/xp_devices.c", "generated/xp_devices.h"}, path)
        dest = main / Path(path).name
        require(not dest.exists(), f"reserved path: {dest}")
        dest.write_text(content, encoding="utf-8")
    require(set(plan["generated"]) == {"generated/xp_devices.c", "generated/xp_devices.h"},
            "device bindings missing")
    for path in spec["sources"] + spec["headers"]:
        require(path.startswith("project/src/"), path)
        name = path.removeprefix("project/src/")
        src = child(ROOT / "src", name)
        dest = main / name
        require(not dest.exists(), f"stage collision: {dest}")
        dest.parent.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(src, dest)
    cmake = main / "app_sources.cmake"
    app = plan["esp_idf"]["components"]["main"]
    require(app["include_dirs"] == ["project/src/app"] and
            app["priv_include_dirs"] == ["generated"], "unexpected include roots")
    sources = [x.removeprefix("project/src/").removeprefix("generated/")
               for x in app["sources"]]
    cmake.write_text(
        f"set(FISHBOT_ROS {int(ros)})\n"
        f"set(FISHBOT_MOBILE {int(mobile)})\n"
        f"set(FISHBOT_MOBILE_SOURCES {' '.join(MOBILE_SOURCES) if mobile else ''})\n"
        f"set(FISHBOT_APP_SOURCES {' '.join(sources)})\n"
        f"set(FISHBOT_APP_INCLUDES app)\n"
        f"set(FISHBOT_APP_REQUIRES {' '.join(app['requires'] + app['priv_requires'])})\n")
    config = plan["build"]["files"]
    require(config["board_defaults"] == f"project/{BOARD}/idf.defaults" and
            config["kconfig"].startswith("platform/"), "unexpected Kconfig source")
    shutil.copyfile(child(repo, config["kconfig"].removeprefix("platform/")),
                    stage / "platform.defaults")
    shutil.copyfile(ROOT / BOARD / "idf.defaults", stage / "idf.defaults")
    if not ros:
        return
    package = ROOT / "ros2/src/fishbot_interfaces"
    require({p.name for p in (package / "msg").iterdir()} ==
            {"Permit.msg", "DriveCommand.msg", "Feedback.msg"}, "unexpected ROS contract")
    for name in ["package.xml", "CMakeLists.txt", "msg/Permit.msg",
                 "msg/DriveCommand.msg", "msg/Feedback.msg"]:
        dest = stage / "extra_ros_packages/fishbot_interfaces" / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(child(package, name), dest)


if __name__ == "__main__":
    main()
