"""Exercise the firmware bundle gate without requiring npm for the Host regression."""
import gzip
from hashlib import sha256
import json
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from mobile_assets import web_image


def checksum(path):
    return sha256(path.read_bytes()).hexdigest()


def rejects(root, path, value):
    original = path.read_bytes()
    path.write_bytes(value)
    try:
        web_image(root)
    except (ValueError, gzip.BadGzipFile):
        pass
    else:
        raise AssertionError("accepted stale input " + path.name)
    path.write_bytes(original)


with tempfile.TemporaryDirectory() as directory:
    root = Path(directory).resolve()
    targets = ["package.json", "package-lock.json", "tsconfig.json", ".node-version",
               "build.mjs", "src/app.ts"]
    (root / "src").mkdir()
    for name in targets:
        (root / name).write_text(name)
    dist = root / "dist"
    dist.mkdir()
    inputs = {name: checksum(root / name) for name in targets}
    (dist / "source-digest.json").write_text(json.dumps(inputs))
    (dist / "index.html").write_bytes(b"fixture")
    (dist / "index.html.gz").write_bytes(gzip.compress(b"fixture"))
    files = ["index.html", "index.html.gz", "source-digest.json"]
    (dist / "SHA256SUMS").write_text("".join(f"{checksum(dist / n)}  {n}\n" for n in files))
    assert web_image(root)[0] == (dist / "index.html.gz").read_bytes()
    for name in targets:
        rejects(root, root / name, b"changed")
    for name in files + ["SHA256SUMS"]:
        rejects(root, dist / name, b"damaged")
    rejects(root, dist / "index.html.gz", bytes(65537))
    print("PASS browser source, toolchain, embedded gzip and manifest mutations")
