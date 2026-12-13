"""Mutate disposable inputs, never the checkout or SDK."""
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from layout import inspect_tree
from prepare import assemble, check_export


def rejects(operation, reason):
    try:
        operation()
    except ValueError as exc:
        assert reason in str(exc), (reason, str(exc))
    else:
        raise AssertionError("accepted: " + reason)


def test(root):
    for folder in ("components", "ports", "src", "integrations", "boards",
                   "tests/esp_idf", "scripts"):
        shutil.copytree(ROOT / folder, root / folder)
    shutil.copyfile(ROOT / "project.json", root / "project.json")
    inspect_tree(root)
    cases = [
        ("src/component.json", '"app/app.c"', '"/app.c"', "unsafe path"),
        ("src/component.json", '"app/app.c"', '"../app.c"', "unsafe path"),
        ("src/component.json", '"app/app.c"', '"main.c"', "duplicate input"),
        ("src/component.json", '"app/app.c",', "", "undeclared"),
        ("src/component.json", '"app/app.c"', '"missing.c"', "missing input"),
        ("components/control/component.json", '"chassis.motion"',
         '"fishbot.panel"', "illegal dependency"),
        ("components/panel/component.json", '"include"', '"include/fishbot"',
         "header export"),
        ("components/motion/motion.c", "#include", "#include <esp_log.h>\n#include",
         "domain include"),
        ("components/sensing/sensing.c", "#include", "#include <freertos/task.h>\n#include",
         "domain include"),
        ("components/panel/panel.c", "#include", "#include <rcl/rcl.h>\n#include",
         "domain include"),
        ("components/control/control.c", "#include", "#include BAD\n#include",
         "indirect include"),
        ("ports/esp_idf/drive.c", "#include", '#include "app.h"\n#include',
         "port depends"),
        ("src/app/control_loop.c", "#include",
         '#include "esp_adc/adc_oneshot.h"\n#include', "foreign include"),
        ("integrations/microros/main/session.c", "#include",
         '#include "driver/gpio.h"\n#include', "communication accesses"),
        ("integrations/mobile/mobile.c", "#include",
         '#include "driver/gpio.h"\n#include', "mobile accesses"),
        ("integrations/mobile/codec.c", "#include",
         '#include "freertos/task.h"\n#include', "SDK leakage"),
        ("src/component.json", '"4.0.0"', '"0.0.0"', "version mismatch"),
        ("ports/esp_idf/provider.json", '"private"', '"include"', "private board pins"),
    ]
    for path, old, new, reason in cases:
        file = root / path
        text = file.read_text()
        assert old in text
        file.write_text(text.replace(old, new, 1))
        rejects(lambda: inspect_tree(root), reason)
        file.write_text(text)
    profile = root / "src/app/profile.h"
    initial = profile.read_text()
    for old, new in [(".commissioned = false", ".commissioned = true"),
                     ("{0, 1, 2, 3}", "{1, 0, 2, 3}")]:
        assert old in initial
        profile.write_text(initial.replace(old, new))
        run = subprocess.run([sys.executable, "-B", root / "scripts/check_reference.py"],
                             text=True, capture_output=True)
        assert run.returncode and "disabled profile or sonar" in run.stderr, run.stderr
    profile.write_text(initial)
    rejects(lambda: assemble({"packages": {"app": {}}, "application": "app",
                              "generated": {}}, root / "stage", root, True), "bindings missing")
    (root / "xplat-components.json").write_text(json.dumps({"components": []}))
    rejects(lambda: check_export({}, root), "export closure")
    inspect_tree(root)
    print("PASS", len(cases) + 4, "layout, stage, export and compiled-profile mutations")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        test(Path(tmp))
