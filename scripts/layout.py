"""Validate the product boundary without importing an SDK or starting a toolchain."""
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
BOARD = Path("boards/fishbot_4wd_v2")
GRAPH = {
    "chassis.motion": set(),
    "chassis.control": {"chassis.motion"},
    "chassis.sensing": set(),
    "fishbot.panel": {"chassis.control", "chassis.sensing"},
    "fishbot.board": {"chassis.control", "chassis.sensing", "fishbot.panel"},
    "fishbot.app": {"chassis.control", "chassis.sensing", "fishbot.panel", "contract.core"},
}
EXPORT = (set(GRAPH) - {"fishbot.app"}) | {"esp-idf.io", "contract.core"}


def load(path):
    return path.read_text(encoding="utf-8")


def json_file(path):
    return json.loads(load(path))


def require(value, reason):
    if not value:
        raise ValueError(reason)


def child(base, name, directory=False):
    parts = name.split("/")
    require(all(re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.-]*", p)
                for p in parts), f"unsafe path: {name}")
    path = base / name
    require(path.resolve() == path.absolute(), f"symlink: {path}")
    require(path.is_dir() if directory else path.is_file(), f"missing input: {path}")
    return path


def includes(text):
    return re.findall(r'^\s*#\s*include\s*[<"]([^>"]+)', text, re.M)


def inspect_tree(root=ROOT):
    product = json_file(root / "project.json")
    paths = product["manifests"]
    require(len(paths) == len(set(paths)), "duplicate manifest")
    require(product["application"] == "fishbot.app", "wrong application")
    require({p for p in paths if p.startswith("@xplat/")} == {
        "@xplat/platform/contracts/core/component.json",
        "@xplat/platform/providers/native/esp-idf/io/provider.json"
    }, "unexpected platform manifest")
    modules = {}
    owned = set()
    for ref in paths:
        if ref.startswith("@xplat/"):
            continue
        path = child(root, ref)
        base = path.parent
        spec = json_file(path)
        name = spec["id"]
        require(name in GRAPH and name not in modules, f"unexpected module {name}")
        deps = spec["dependencies"]
        require(set(deps) == GRAPH[name] and len(deps) == len(set(deps)),
                f"illegal dependency: {name}")
        modules[name] = spec
        dirs = spec["include_dirs"]
        for inc in dirs:
            child(base, inc, True)
        sources = spec["sources"] + spec["headers"]
        public = name not in ("fishbot.board", "fishbot.app")
        if public:
            require(dirs == ["include"] and
                    spec["headers"] == [f"include/fishbot/{base.name}.h"],
                    f"header export: {name}")
        require(all(p.endswith(".c") for p in spec["sources"]) and
                all(p.endswith(".h") for p in spec["headers"]), "wrong input type")
        for src in sources:
            file = child(base, src)
            require(file not in owned, f"duplicate input: {file}")
            owned.add(file)
            content = load(file)
            deps_in_code = includes(content)
            require(len(deps_in_code) == len(re.findall(r"^\s*#\s*include\b", content, re.M)),
                    f"indirect include: {file}")
            if public:
                allowed = {f"fishbot/{m.split('.')[-1]}.h"
                           for m in GRAPH[name] | {name}}
                for header in deps_in_code:
                    require(header in allowed or header in {
                        "stdbool.h", "stddef.h", "stdint.h", "limits.h", "float.h",
                        "math.h", "stdio.h", "string.h", "stdlib.h"
                    }, f"domain include: {file} -> {header}")
            else:
                for header in deps_in_code:
                    if name == "fishbot.board" and header in {
                            "esp_adc/adc_oneshot.h", "esp_adc/adc_cali.h",
                            "esp_adc/adc_cali_scheme.h"}:
                        continue
                    require("/" not in header or header.startswith(
                            ("driver/", "freertos/", "fishbot/", "soc/")),
                            f"foreign include: {header}")
                    require(".." not in header and header not in
                            ("session.h", "network.h"), f"reverse include: {header}")
                    if name == "fishbot.board":
                        require(header not in ("app.h", "profile.h", "mailbox.h",
                                              "mapping.h", "control_loop.h"),
                                f"port depends on application: {header}")
                    elif header.startswith("driver/") or header == "board_pins.h":
                        raise ValueError("direct SDK driver access by application")
        if name == "fishbot.app":
            require(dirs == ["app"], "application include root")
        if name == "fishbot.board":
            require(dirs == ["include", "private"] and
                    spec["esp_idf"]["priv_include_dirs"] == ["private"],
                    "private board pins exposed")
    require(set(modules) == set(GRAPH), "incomplete graph")
    actual = {p for base in ("src", "ports", "components")
              for p in (root / base).rglob("*") if p.suffix in {".c", ".h"}}
    require(actual == owned, f"undeclared or foreign sources: {actual ^ owned}")
    comm = root / "integrations/microros/main"
    require({p.name for p in comm.glob("*.[ch]")} ==
            {"network.c", "network.h", "session.c"}, "unexpected integration source")
    for path in comm.glob("*.[ch]"):
        require(not any(h.startswith(("driver/", "fishbot/", "../", "mailbox.h", "profile.h"))
                        for h in includes(load(path))), f"communication accesses I/O: {path}")
    mobile = root / "integrations/mobile"
    from mobile_assets import MOBILE_SOURCES, MOBILE_HEADERS
    require({p.name for p in mobile.glob("*.[ch]")} ==
            set(MOBILE_SOURCES + MOBILE_HEADERS) | {"host.c", "host.h"},
            "unexpected mobile integration source")
    for name in MOBILE_SOURCES + MOBILE_HEADERS:
        headers = includes(load(mobile / name))
        require(not any(h.startswith(("driver/", "fishbot/", "../", "mailbox.h", "plant.h",
                                      "control_loop.h", "esp_idf/")) for h in headers),
                "mobile accesses hardware or private mailbox")
        if not name.startswith("esp_"):
            require(not any(h.startswith(("esp_", "freertos/", "lwip/", "nvs", "rcl/"))
                            for h in headers), "SDK leakage into mobile service")
    version = modules["fishbot.app"]["version"]
    require(('\\"firmware\\":\\"' + version + '\\"') in load(mobile / "mobile.c"),
            "mobile firmware version mismatch")
    return modules


if __name__ == "__main__":
    print("PASS bounded module graph:", ", ".join(sorted(inspect_tree())))
