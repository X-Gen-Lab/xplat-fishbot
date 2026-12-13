"""Compare the independent V2 pin table, user drawing and disabled profile offline."""

import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

from check_board import ROOT, TABLE, require

# Original upstream order for each connector, motor A/B followed by encoder A/B.
OFFICIAL = ((5, 4, 6, 7), (15, 16, 18, 17), (3, 8, 20, 19), (46, 9, 11, 10))
DRAWING = "05377eb33fbd022f99a2ca0e583fdec3ffaf8a9a2c917a12acca0e53e5db8f5f"


def read_json(name):
    return json.loads((ROOT / name).read_text(encoding="utf-8"))


def compiled_profile():
    with tempfile.TemporaryDirectory() as directory:
        probe = Path(directory) / "profile"
        subprocess.run([
            "gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic",
            "-Icomponents/motion/include", "-Icomponents/control/include",
            "-Isrc/app", "-Iports/esp_idf/private",
            "tests/esp_idf/profile_probe.c", "-o", probe,
        ], cwd=ROOT, check=True)
        rows = subprocess.check_output([probe], text=True).splitlines()
    require(len(rows) == 5, "compiled configuration")
    return [list(map(int, row.split())) for row in rows]


def main():
    pins = read_json("boards/fishbot_4wd_v2/pinmap.json")
    board = read_json("boards/fishbot_4wd_v2/board.json")
    image = (ROOT / "boards/fishbot_4wd_v2/fishbot-4wd-v2.jpg").read_bytes()
    require(hashlib.sha256(image).hexdigest() == DRAWING, "board drawing")
    settings, *rows = compiled_profile()
    require(settings == [0, 1, TABLE["sonar.trig"], TABLE["sonar.echo"], TABLE["supply.sense"], 0, 0, 1, 2, 3]
            and pins["commissioned"] is False, "disabled profile or sonar")
    require(pins["voltage"]["adc"] == TABLE["supply.sense"] and
            pins["voltage"]["official_scale"] == 5.02, "supply divider")
    require(len(pins["motors"]) == 4, "connector count")

    for index, record in enumerate(pins["motors"]):
        key = f"m{index + 1}"
        fields = [f"{key}-{field}" for field in ("in1", "in2", "p3", "p4")]
        physical = [TABLE[name] for name in fields]
        require(record["port"] == key.upper()
                and record["official_zero_based_index"] == index, key)
        require(record["verified_wheel_position"] is None, "unreviewed wheel map")
        require(physical == record["physical_driver_inputs"]
                + record["socket_E1_E2_gpio"], key)
        for name, pin in zip(fields, physical):
            require(board["reserved"][name] == [f"gpio.GPIO{pin}"], name)
            require(board["routes"][name]["pins"]["io"] == f"gpio.GPIO{pin}", name)
        require(rows[index][:4] == physical, key + " generated pins")
        motor, encoder = rows[index][4:]
        require(motor in (-1, 1) and encoder in (-1, 1)
                and motor == record["motor_sign"]
                and encoder == record["encoder_sign"], key + " signs")
        outputs = physical[:2][::motor]
        inputs = physical[2:][::encoder]
        require(tuple(outputs + inputs) == OFFICIAL[index]
                and outputs[0] == record["official_positive_pwm"]
                and outputs == record["official_motor_args"]
                and inputs == record["official_encoder_args"], key)

    for wire in ("sda", "scl"):
        pin = pins["i2c"][wire]
        require(board["routes"]["imu"]["pins"][wire] == f"gpio.GPIO{pin}"
                and pin == TABLE["imu." + wire], wire)
    require(pins["status_led"] == TABLE["status-led"]
            and board["routes"]["led"]["instance"] == "gpio.GPIO48", "LED")
    require(pins["sonar"]["trigger"] == TABLE["sonar.trig"]
            and pins["sonar"]["echo"] == TABLE["sonar.echo"], "sonar")
    from profile import check
    check()
    print("PASS V2 drawing, connector order, signs and disabled profile")


if __name__ == "__main__":
    main()
