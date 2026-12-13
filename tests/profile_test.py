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
    ("manual_response.wheel_mps", .18), ("manual_response.wheel_mps", .45),
    ("manual_response.kp", .49), ("manual_response.ki", 16.01),
    ("manual_response.kd", .031), ("manual_response.kd", .0011),
    ("manual_response.offset", -1), ("manual_response.blend_mps", 0),
    ("manual_response.blend_mps", .2), ("manual_response.quadratic", 100),
    ("manual_response.jerk_mps3", .01), ("manual_response.ki", False),
    ("control.default_duty", 0), ("control.max_duty", .1),
    ("control.jerk_mps3", 0.1), ("control.max_feedback_mps", 0.12),
    ("calibration.meters_per_count", [0.001] * 3), ("calibration.track_m", 0),
    ("calibration.meters_per_count", [.000103133] * 4),
    ("calibration.meters_per_count", [.000076159] * 3 + [.000103133]),
    ("calibration.wheel_radius_m", .024), ("calibration.drive_ratio", 45),
    ("simulation.motor_reduction", 0), ("simulation.counts_per_motor_rev", 176),
    ("simulation.radius_m", .05),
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
profile, _ = render(original, pins)
assert original["chassis"] == "mecanum_x" and "FB_MECANUM_X" in profile
cal, sim = original["calibration"], original["simulation"]
assert (cal["track_m"], cal["wheelbase_m"]) == (.177, .216)
assert cal["meters_per_count"] == [.000076159] * 4
assert (sim["radius_m"], sim["motor_reduction"], sim["counts_per_motor_rev"]) == (.024, 45, 44)
assert ".commissioned = false" in profile and ".verified = false" in profile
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
