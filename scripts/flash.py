"""Validate the fixed ESP32-S3 flash layout before and after virtual assembly."""
from hashlib import sha256
import os
from pathlib import Path
import subprocess

from layout import json_file, require

OFFSETS = (0, 0x8000, 0x10000)
SETTINGS = {"flash_mode": "dio", "flash_freq": "80m", "flash_size": "4MB"}


def flash_record(out, locked, version, merged=None):
    names = (("bootloader.bin", "partition-table.bin", "app.bin") if locked else
             ("bootloader/bootloader.bin", "partition_table/partition-table.bin", "fishbot_v3.bin"))
    expected = {hex(offset): name for offset, name in zip(OFFSETS, names)}
    recipe = json_file(out / "flasher_args.json")
    require(recipe["flash_files"] == expected and recipe["flash_settings"] == SETTINGS,
            "wrong flash offsets, paths or settings")
    rules = ["flasher_args.json", "flash-plan.json" if locked else "flash_args"]
    if locked:
        require(not (out / "flash_args").exists(), "ambiguous native recipe")
    else:
        args = (out / "flash_args").read_text().split()
        require(args == ["--flash_mode", "dio", "--flash_freq", "80m", "--flash_size", "4MB",
                         "0x0", names[0], "0x10000", names[2], "0x8000", names[1]],
                "flash_args does not select the verified images")
    segments = []
    contents = bytearray(b"\xff" * (4 * 1024 * 1024))
    for name, offset, end, role in zip(names, OFFSETS, (0x8000, 0x9000, 0x187000),
                                        ("bootloader", "partition-table", "app")):
        path = out / name
        require(not path.is_symlink() and path.resolve().is_relative_to(out.resolve()),
                f"invalid image path: {name}")
        data = path.read_bytes()
        require(0 < len(data) <= end - offset, f"invalid {name} size")
        contents[offset:offset+len(data)] = data
        segments.append(dict(file=name, role=role, offset=offset, bytes=len(data),
                             sha256=sha256(data).hexdigest()))
    if locked:
        require(json_file(out / "flash-plan.json")["images"] == segments, "native recipe drift")
    project = b"xplat_native" if locked else b"fishbot_v3"
    require(data[48:80].split(b"\0")[0] == version.encode() and
            data[80:112].split(b"\0")[0] == project and
            data[176:208] == sha256((out / names[2]).with_suffix(".elf").read_bytes()).digest(),
            "app descriptor or ELF identity drift")
    if merged:
        # Pass validated arguments directly. Compare all bytes including erased gaps.
        args = [val for offset, name in expected.items() for val in (offset, out / name)]
        subprocess.run([Path(os.environ["IDF_PYTHON_ENV_PATH"]) / "bin/python", "-m", "esptool",
                        "--chip", "esp32s3", "merge_bin", "-o", merged, "--fill-flash-size",
                        "4MB", *args], check=True)
        require(merged.read_bytes() == contents, "merged flash bytes differ from verified inputs")
    return dict(segments=segments, sha256=sha256(contents).hexdigest(),
                recipes={p: sha256((out / p).read_bytes()).hexdigest() for p in rules})


def assemble(path, merged):
    from image_check import verify
    base = path.parent
    record = json_file(base / "fishbot-build.json")
    mode = record["mode"]
    locked = mode == "local" and not record["incremental"]
    require(path.name == ("current" if locked else "build") and
            (record["incremental"] or base.name == mode), "unbound image directory")
    image = verify(mode, base, locked)
    require(image == record["image"], "build record mismatch before virtual boot")
    result = flash_record(path, locked, record["version"], merged)
    require(result == image["flash"], "input changed during virtual flash assembly")
    print("PASS verified virtual flash", mode, result["sha256"], result["segments"][-1]["sha256"])


if __name__ == "__main__":
    import sys
    assemble(Path(sys.argv[1]).absolute(), Path(sys.argv[2]).absolute())
