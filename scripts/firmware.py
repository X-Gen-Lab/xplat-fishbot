"""Offline ESP32-S3 assemblies. The development targets use disposable Ninja trees."""
import argparse
from hashlib import sha256
import importlib.metadata as metadata
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
from time import monotonic

from image_check import verify
from mobile_assets import web_image
from layout import BOARD, ROOT, json_file, require

BUILD = ROOT / "build"
RECORD = "fishbot-build.json"


def run(*cmd, **kwargs):
    subprocess.run(cmd, check=True, **kwargs)


def output(*cmd):
    return subprocess.check_output(cmd, text=True).strip()


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def identity(data):
    return sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()


def files(root):
    """Content, names and symlink destinations. Never follow a cached symlink."""
    result = {}
    for p in root.rglob("*"):
        name = p.relative_to(root).as_posix()
        if name == RECORD:
            continue
        if p.is_symlink():
            result[name] = "link:" + os.readlink(p)
        elif p.is_file():
            result[name] = digest(p)
    return result


def source():
    """An archive can be built but has no release identity."""
    if not (ROOT / ".git").exists():
        return {"commit": None, "clean": False}
    return {"commit": output("git", "rev-parse", "HEAD"),
            "clean": not output("git", "status", "--porcelain", "--untracked-files=normal")}


def driver_python():
    """Record the actual host interpreter and loaded validation stack."""
    import jsonschema
    from profile import Draft7Validator
    Draft7Validator.check_schema(json_file(ROOT / "config/product.schema.json"))
    exe = Path(sys.executable)
    packages = sorted((d.metadata["Name"], d.version) for d in metadata.distributions()
                      if d.metadata["Name"])
    modules = {name: digest(Path(module.__file__)) for name, module in list(sys.modules.items())
               if getattr(module, "__file__", None)
               and Path(module.__file__).is_file()
               and any(p in Path(module.__file__).parts for p in ("dist-packages", "site-packages"))}
    return {"path": str(exe), "sha256": digest(exe), "version": sys.version,
            "jsonschema": {"version": metadata.version("jsonschema"),
                           "file": str(Path(jsonschema.__file__).resolve())},
            "packages": packages, "modules_sha256": identity(modules)}


def inputs(mode, platform, py):
    sdk = Path(os.environ["IDF_PATH"]).resolve()
    config = json_file(ROOT / BOARD / "target.json")["config"]
    require(output("git", "-C", sdk, "rev-parse", "HEAD") == config["sdk_commit"],
            "ESP-IDF revision mismatch")
    require(not output("git", "-C", sdk, "status", "--porcelain", "--ignore-submodules=none"),
            "dirty ESP-IDF checkout")
    sdk_modules = output("git", "-C", sdk, "submodule", "status", "--recursive")
    require(not any(s.startswith(("-", "+", "U")) for s in sdk_modules.splitlines()),
            "ESP-IDF submodules incomplete or inconsistent")
    tools = {}
    for name in ("xtensa-esp32s3-elf-gcc", "xtensa-esp32s3-elf-g++", "xtensa-esp-elf-ld",
                 "xtensa-esp32s3-elf-objdump",
                 "/usr/bin/cmake", "/usr/bin/ninja", "git", str(py)):
        exe = Path(shutil.which(name) or name)
        tools[name] = {"path": str(exe), "sha256": digest(exe),
                       "version": output(exe, "--version").splitlines()[0]}
    compiler = tools["xtensa-esp32s3-elf-gcc"]
    tool = next(t for t in json_file(sdk / "tools/tools.json")["tools"]
                if t["name"] == "xtensa-esp-elf")
    expected, = [v["name"] for v in tool["versions"] if v["status"] == "recommended"]
    require(expected in compiler["version"] and expected in tools["xtensa-esp32s3-elf-g++"]["version"],
            "unexpected Xtensa toolchain")
    python = output(py, "-I", "-B", "-c",
                    "import importlib.metadata as m,json;print(json.dumps(sorted("
                    "(d.metadata['Name'],d.version) for d in m.distributions())))")
    state = {"sdk": config, "sdk_path": str(sdk), "submodules": sdk_modules.splitlines(),
             "tools": tools, "python": json.loads(python), "driver_python": driver_python(),
             "xplat": output("git", "-C", platform, "rev-parse", "HEAD"),
             "products": {p: digest(ROOT / p) for p in (
                 "config/product.json", "config/product.schema.json",
                 "dependencies/idf-python.lock", "dependencies/xplat.lock.json")},
             "version": json_file(ROOT / "src/component.json")["version"],
             "scripts": {name: digest(ROOT / "scripts" / name) for name in
                         ("build.sh", "firmware.py", "prepare.py", "restore.py", "image_check.py",
                          "brownout.py", "profile.py", "layout.py", "check_reference.py",
                          "flash.py", "qemu.sh", "mobile_assets.py")},
             "mode": mode}
    if mode in ("mobile", "hybrid"):
        state["mdns"] = digest(ROOT / "dependencies/mdns.lock.json")
        state["web"] = web_image()[1]
    if mode in ("microros", "hybrid"):
        state["repos"] = digest(ROOT / "dependencies/repos.lock.json")
        state["colcon"] = output("dpkg-query", "-W", "python3-colcon-*").splitlines()
    return state


def development_stage(draft, build, state):
    """Refresh only files that changed. Changes to build rules get a separate tree."""
    staged = files(draft)
    rules = {k: v if not k.endswith((".c", ".h", "xplat-components.json")) else None
             for k, v in staged.items()}
    # The IR includes per-file SHA256, even for editable translation units.
    # Keep the graph, names and all non-C hashes as configuration inputs.
    plan = json_file(draft / "resolved.json")
    plan["inputs"] = {name: tag for name, tag in plan["inputs"].items()
                      if not name.endswith((".c", ".h"))}
    rules["resolved.json"] = identity(plan)
    key = identity([state, rules])
    work = build / key
    require(not work.is_symlink(), "symlinked workspace")
    if not work.exists():
        draft.rename(work)
        return work, False
    receipt = work / RECORD
    require(receipt.is_file() and not receipt.is_symlink() and
            identity(files(work)) == json_file(receipt)["tree"],
            f"partial or modified development tree, move it aside: {work}")
    receipt.unlink()
    for name, tag in staged.items():
        dest = work / name
        require(dest.resolve() == dest and dest.is_file(), f"invalid stage entry: {name}")
        if digest(dest) != tag:
            # Write with a new timestamp even if the source was backdated.
            shutil.copyfile(draft / name, dest)
    return work, True


def native(work, platform, py):
    """Keep the platform's locked verification and native image manifest for Local."""
    env = dict(os.environ, XPLAT_NATIVE_PYTHON=str(py))
    cli = [sys.executable, platform / "xplat.py"]
    args = ["--project", "project.json", "--out-dir", work]
    run(*cli, "configure", *args, env=env)
    run(*cli, "build", *args, "--locked", env=env)
    run(*cli, "verify", "--out-dir", work, env=env)


def exported(work, args, py, reused, state):
    """Compile a checked XPlat export with IDF and optional offline ROS dependencies."""
    env = {k: os.environ[k] for k in
           ("HOME", "IDF_PATH", "IDF_TOOLS_PATH", "IDF_PYTHON_ENV_PATH",
            "ESP_ROM_ELF_DIR", "LD_LIBRARY_PATH") if k in os.environ}
    xtensa = Path(state["tools"]["xtensa-esp32s3-elf-gcc"]["path"]).parent
    env.update(PATH=f"{xtensa}:/usr/bin:/bin", GIT_ALLOW_PROTOCOL="", IDF_COMPONENT_MANAGER="0",
               PIP_NO_INDEX="1", PYTHONDONTWRITEBYTECODE="1", PYTHONNOUSERSITE="1",
               SOURCE_DATE_EPOCH="315532800", CMAKE_BUILD_PARALLEL_LEVEL="6")
    component = work / "components/micro_ros_espidf_component"
    ros = args.mode in ("microros", "hybrid")
    mobile = args.mode in ("mobile", "hybrid")
    if not reused:
        if ros:
            run(sys.executable, "scripts/restore.py", args.cache, "--stage", work)
            run("colcon", "build", "--merge-install", "--cmake-args", "-DBUILD_TESTING=OFF",
                "-DCMAKE_C_COMPILER=gcc", "-DCMAKE_CXX_COMPILER=gcc",
                cwd=component / "micro_ros_dev", env=env)
        if mobile:
            run(sys.executable, "scripts/restore.py", args.cache, "--mdns", "--stage", work)
        defaults = "platform.defaults;idf.defaults" + (";defaults" if ros else "")
        if mobile:
            defaults += ";esp.defaults"
        elif ros:
            defaults += ";ros.defaults"
        run("cmake", "-GNinja", "-S", ".", "-B", "build", f"-DPYTHON={py}",
            "-DIDF_TARGET=" + state["sdk"]["board"], "-DPROJECT_VER=" + state["version"],
            "-DSDKCONFIG_DEFAULTS=" + defaults, cwd=work, env=env)
    if ros:
        require((component / "libmicroros.a").stat().st_size > 0 and
                (component / "include/fishbot_interfaces/fishbot_interfaces/msg/feedback.h")
                .stat().st_size > 0, "missing micro-ROS library or generated messages")
    run("cmake", "--build", "build", "--parallel", "8", cwd=work, env=env)


def build(args):
    start = monotonic()
    mode, dev = args.mode, args.incremental
    work = BUILD / (("dev-" if dev else "") + mode)
    platform = args.xplat.resolve()
    py = Path(os.environ["IDF_PYTHON_ENV_PATH"]).absolute() / "bin/python"
    require(not BUILD.is_symlink() and not work.is_symlink(), "symlinked build directory")
    require(dev or not work.exists(), f"use a fresh output directory: {work}")
    BUILD.mkdir(exist_ok=True)
    before = source()
    state = inputs(mode, platform, py)
    run(sys.executable, "scripts/check_reference.py")
    prepare = [sys.executable, "scripts/prepare.py", platform]
    locked = mode == "local" and not dev
    if locked:
        run(*prepare)
        native(work, platform, py)
    else:
        prepare.extend(["--mode", mode])
        reused = False
        if dev:
            work.mkdir(exist_ok=True)
            with TemporaryDirectory(dir=BUILD) as temp:
                draft = Path(temp) / "product"
                run(*prepare, "--stage", draft)
                work, reused = development_stage(draft, work, state)
        else:
            run(*prepare, "--stage", work)
        exported(work, args, py, reused, state)
    result = verify(mode, work, locked)
    require(before == source() and state == inputs(mode, platform, py),
            "build inputs changed during execution")
    record = dict(state, source=before, incremental=dev, image=result,
                  tree=identity(files(work)) if dev else None, seconds=round(monotonic() - start, 3))
    (work / RECORD).write_text(json.dumps(record, indent=2, sort_keys=True) + "\n")
    print(f"PASS {mode} {record['seconds']} s: {work}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("local", "microros", "mobile", "hybrid"))
    parser.add_argument("xplat", type=Path)
    parser.add_argument("--cache", type=Path)
    parser.add_argument("--incremental", action="store_true")
    build(parser.parse_args())
