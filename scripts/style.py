"""Read-only style and local documentation checks. Optionally use Nexus CI."""
import argparse
from pathlib import Path
import re
import subprocess
import sys

sys.dont_write_bytecode = True
from layout import ROOT, require


def run(*args):
    return subprocess.check_output(args, cwd=ROOT, text=True)


def check(nexus):
    c_files = []
    cmake = []
    for folder in ("components", "ports", "src", "tests", "integrations", "ros2", "simulation"):
        for p in sorted((ROOT / folder).rglob("*")):
            name = p.relative_to(ROOT).as_posix()
            if name == "ports/esp_idf/private/board_pins.h":
                continue
            if p.name == "CMakeLists.txt":
                cmake.append(name)
            if p.suffix not in {".c", ".h", ".cpp"}:
                continue
            c_files.append(name)
            text = p.read_text(encoding="utf-8")
            require(text.startswith("/**") and r"\file" in text[:90]
                    and r"\brief" in text[:210], f"file header: {name}")
            for line, content in enumerate(text.splitlines(), start=1):
                require(len(content) <= 80, f"width: {name}:{line}")
    for md in [ROOT / "README.md", ROOT / "AGENTS.md",
               *(ROOT / "boards").rglob("*.md"), *(ROOT / "docs").glob("*.md"),
               ROOT / "notices/README.md"]:
        for dest in re.findall(r'\]\(([^)]+)\)', md.read_text(encoding="utf-8")):
            if dest.startswith(("https://", "#")):
                continue
            path = (md.parent / dest.split("#")[0]).resolve()
            require(path.is_relative_to(ROOT) and path.exists(),
                    f"broken reference in {md}: {dest}")
    for tool, version in (("clang-format", "14.0.6"), ("gersemi", "0.29.2")):
        require(version in run(tool, "--version").splitlines()[0].split(),
                f"expected {tool} {version}")
    run("clang-format", "--dry-run", "--Werror", *c_files)
    run("gersemi", "--check", *cmake)
    if nexus:
        sys.path.insert(0, str(nexus.resolve() / "scripts/ci"))
        import comment_style
        for name in c_files:
            result = comment_style.inspect_source(name, (ROOT / name).read_bytes())
            require(not result["diagnostics"], f"{name}: {result['diagnostics']}")
        print("PASS Nexus comment_style", len(c_files))
    print("PASS style 14.0.6/0.29.2", len(c_files), "C/C++ sources and headers,",
          len(cmake), "CMake files and local documentation links")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nexus", type=Path)
    check(parser.parse_args().nexus)
