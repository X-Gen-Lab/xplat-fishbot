"""Reject ambiguous settings and attempted commissioning in a disposable document."""
from copy import deepcopy
from pathlib import Path
import sys
import tempfile

from jsonschema import ValidationError

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from profile import decode, render, BOARD, ROOT

original = decode(ROOT / "config/product.json")
pins = decode(ROOT / BOARD / "pinmap.json")
cases = [
    ("mode", "fixture"), ("mode", "chassis"), ("mode", "sil"),
    ("schema", 2), ("period_us", 10001), ("commissioned", True),
    ("control.max_duty", 1.01), ("control.ki", False), ("control.kp", 0),
    ("control.jerk_mps3", 0.1), ("control.max_feedback_mps", 0.12),
    ("calibration.meters_per_count", [0.001] * 3), ("calibration.track_m", 0),
    ("calibration.imu_vertical_axis", 3), ("calibration.drive_ratio", 1),
    ("simulation.deadband", 0.2), ("simulation.tau_s", [1, 1, 1, 0]),
]
for key, val in cases:
    doc = deepcopy(original)
    parent, _, field = key.rpartition(".")
    (doc[parent] if parent else doc)[field] = val
    try:
        render(doc, pins)
    except (ValueError, ValidationError):
        continue
    raise AssertionError(key)
with tempfile.TemporaryDirectory() as work:
    path = Path(work) / "bad.json"
    for data in ('{"x":1,"x":2}', '1e500', 'NaN', 'Infinity'):
        path.write_text(data)
        try:
            decode(path)
        except ValueError:
            continue
        raise AssertionError(data)
render(original, pins)
for a, j, n in ((.1615, 1.009375, 32), (.2187, 2.187, 20), (.56, 8, 14)):
    doc = deepcopy(original)
    doc["control"].update(accel_mps2=a, decel_mps2=1, jerk_mps3=j)
    render(doc, pins)
    if n == 32:
        doc["control"]["accel_mps2"] += 1e-12
        try:
            render(doc, pins)
        except ValueError as error:
            assert "history" in str(error)
        else:
            raise AssertionError("oversized history")
print("PASS static configuration, invalid modes, numeric boundaries and recovery")
