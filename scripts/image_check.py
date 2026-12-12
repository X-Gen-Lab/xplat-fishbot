"""Compare resolved inputs against compiled and linked objects and output hashes."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import re
import sys

from layout import ROOT, json_file, require


def verify(mode):
    local = mode == "local"
    base = ROOT / "build" / mode
    out = base / ("current" if local else "build")
    plan = json_file(out / "composition.json" if local else base / "resolved.json")
    wanted = [Path(x).name for x in plan["sources"]]
    if not local:
        wanted += ["network.c", "session.c"]
        entries = json_file(out / "compile_commands.json")
        inputs = [Path(e["file"]) for e in entries if "/main/" in e["file"]
                  or "/xp_" in e["file"]]
        require(Counter(p.name for p in inputs) == Counter(wanted),
                "compiled source mismatch")
        for path in inputs:
            require(path.resolve().is_relative_to(base), f"unstaged input: {path}")
        for src in plan["packages"]["fishbot.app"]["sources"]:
            suffix = src.removeprefix("project/src/")
            require((base / "main" / suffix).read_bytes() ==
                    (ROOT / "src" / suffix).read_bytes(), f"app drift: {src}")
    require(len(set(wanted)) == len(wanted), "ambiguous compilation units")
    link = "link.map" if local else "fishbot_v2.map"
    text = (out / link).read_text(encoding="utf-8")
    actual = re.findall(r"^esp-idf/(?:main|xp_\w+)/lib\w+\.a\((\w+\.c)\.obj\)", text, re.M)
    require(Counter(wanted) == Counter(actual), f"linked units: {actual} != {wanted}")
    require(("libmicroros.a(" in text) != local, "wrong transport linkage")
    stem = "app" if local else "fishbot_v2"
    files = [stem + ".bin", stem + ".elf", link]
    hashes = {f: sha256((out / f).read_bytes()).hexdigest() for f in files}
    if local:
        published = json_file(out / "manifest.json")["files"]
        require(all(published[f] == h for f, h in hashes.items()), "bad manifest")
    else:
        for p in (ROOT / "ros2/src/fishbot_interfaces/msg").glob("*.msg"):
            for folder in [base / "extra_ros_packages",
                           base / "components/micro_ros_espidf_component/micro_ros_src/src/extra_packages"]:
                require((folder / "fishbot_interfaces/msg" / p.name).read_bytes() ==
                        p.read_bytes(), f"message drift: {p}")
    size = (out / files[0]).stat().st_size
    require(0 < size <= 0x177000, f"application partition overflow: {size}")
    print(json.dumps(dict(mode=mode, inputs=sorted(actual), bytes=size,
                          hashes=hashes), sort_keys=True))
    print("PASS", mode, len(actual), "linked units and firmware hashes")


if __name__ == "__main__":
    verify(sys.argv[1])
