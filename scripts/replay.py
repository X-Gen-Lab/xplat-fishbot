"""回放板级约束、主机控制算法和原生组件导出。无烧录或设备访问。"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
from check_board import FROZEN, ROOT, require, run_board


def run(*args):
    print("+", " ".join(str(a) for a in args), flush=True)
    subprocess.run(args, check=True)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def fingerprint():
    paths = []
    for name in FROZEN:
        p = ROOT / name
        paths.extend(x for x in (p.rglob("*") if p.is_dir() else [p]) if x.is_file())
    files = "".join(f"{digest(x)}  {x.relative_to(ROOT).as_posix()}\n" for x in sorted(paths))
    return hashlib.sha256(files.encode()).hexdigest()


def check_export(cmd, work, target):
    for project, module, text in [
        (ROOT / "project.host.json", "chassis.motion", "export needs an ESP-IDF project"),
        (ROOT / "project.json", "fishbot.app", "unknown library: fishbot.app"),
    ]:
        out = work / ("bad-" + module)
        job = subprocess.run([*cmd, "idf", "export", "--project", project, "--module", module,
                              "--out-dir", out], capture_output=True, text=True)
        require(job.returncode != 0 and text in job.stderr and not out.exists(), job.stderr)
        print("PASS 拒绝", job.stderr.strip(), flush=True)

    run(*cmd, "idf", "export", "--project", ROOT / "project.json", "--module", "chassis.motion",
        "--out-dir", target)
    manifest = json.loads((target / "xplat-components.json").read_text(encoding="utf-8"))
    require(manifest["components"] == ["chassis.motion"], "导出模块集合不符")
    package = target / "xp_chassis_motion"
    exported = package / "tree/project/components/motion"
    expected = [exported / "motion.c", exported / "include/fishbot/motion.h", package / "CMakeLists.txt",
                package / "idf_component.yml"]
    require(manifest["files"] == {p.relative_to(target).as_posix(): digest(p) for p in expected},
            "导出清单或摘要错误")
    require({p for p in target.rglob("*") if p.is_file()} ==
            set(expected) | {target / "xplat-components.json"}, "导出目录文件集合不符")
    for name in ("motion.c", "include/fishbot/motion.h"):
        require((exported / name).read_bytes() == (ROOT / "components/motion" / name).read_bytes(), name)
    print("PASS 仅导出 chassis.motion，4 个清单条目的 SHA-256 及 C/H 原文匹配", flush=True)
    return exported


def host_domains(cmd, work):
    """Exercise the domain manifests selected by project.json on the host."""
    project = json.loads((ROOT / "project.json").read_bytes())
    refs = [p for p in project["manifests"] if p.startswith("components/")]
    selected = {json.loads((ROOT / p).read_bytes())["id"] for p in refs}
    require(selected == {"chassis.control", "chassis.motion", "chassis.sensing",
                         "fishbot.panel"}, "host domain coverage drift")
    app = json.loads((ROOT / "tests/motion/component.json").read_bytes())
    host = json.loads((ROOT / "project.host.json").read_bytes())
    folder = work / "consumer"
    shutil.copytree(ROOT / "components", folder / "components")
    for ref in host["target_manifests"]:
        (folder / ref).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / ref, folder / ref)
    for name, deps in (("control", ["chassis.control", "chassis.sensing"]),
                       ("panel", ["fishbot.panel", "chassis.control", "chassis.sensing"])):
        test = f"{name}_test.c"
        shutil.copyfile(ROOT / "tests" / name / test, folder / test)
        app.update(id="test." + name, sources=[test], dependencies=deps)
        (folder / "component.json").write_text(json.dumps(app))
        host.update(application=app["id"], manifests=refs + ["component.json"],
                    name="fishbot-" + name + "-check")
        (folder / "project.json").write_text(json.dumps(host))
        out = work / ("domain-" + name)
        args = ["--project", folder / "project.json", "--out-dir", out]
        run(*cmd, "configure", *args)
        run(*cmd, "test", *args, "--locked")
        run(*cmd, "verify", "--out-dir", out, "--require-test")
        plan = json.loads((out / "current/composition.json").read_bytes())
        required = selected - ({"fishbot.panel"} if name == "control" else set())
        require(set(plan["packages"]) == required | {app["id"]}, "host closure mismatch")
        print("PASS host domain closure", sorted(required))


def main(repo, dest):
    cli = repo / "xplat.py"
    require(cli.is_file(), "第一个参数须指向 XPlat 仓库")
    cmd = [sys.executable, "-B", cli]
    print("装配摘要", fingerprint(), flush=True)
    run("git", "-C", repo, "rev-parse", "HEAD")
    run(sys.executable, "--version")
    run("gcc", "-dumpfullversion")
    run("g++", "-dumpfullversion")
    run("ld", "--version")
    run_board(cli)
    with tempfile.TemporaryDirectory() as directory:
        work = Path(directory)
        export = check_export(cmd, work, dest or work / "components")
        warnings = ["-O2", "-pedantic", "-Wall", "-Wextra", "-Werror"]
        opts = ["gcc", "-std=c99", *warnings, "-I", export / "include", export / "motion.c"]
        run(*opts, ROOT / "tests/motion/test_motion.c", "-lm", "-o", work / "unit")
        run(work / "unit")
        run(*opts, "-fsanitize=undefined", "-fno-sanitize-recover=undefined",
            ROOT / "tests/motion/qa.c", "-lm", "-o", work / "qa")
        run(work / "qa")
        run(*opts, "-c", "-o", work / "motion.o")
        run("g++", "-std=c++17", *warnings, "-I", export / "include", ROOT / "tests/motion/consumer.cpp",
            work / "motion.o", "-lm", "-o", work / "consumer")
        run(work / "consumer")
        args = ["--project", ROOT / "project.host.json", "--out-dir", work / "host"]
        run(*cmd, "configure", *args)
        run(*cmd, "test", *args, "--locked")
        run(*cmd, "verify", "--out-dir", work / "host", "--require-test")
        host_domains(cmd, work / "domains")
    print("主机与导出检查完成。没有构建 IDF 固件、运行芯片模型或访问设备。")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("xplat", type=Path)
    parser.add_argument("--export-dir", type=Path, help="可选，保留导出物的全新目录")
    args = parser.parse_args()
    main(args.xplat.resolve(), args.export_dir.resolve() if args.export_dir else None)
