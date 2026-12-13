"""Validate the self-contained Web bundle before staging or accepting a firmware image."""
import gzip
from hashlib import sha256

from layout import ROOT, child, json_file, require

MOBILE_SOURCES = ("codec.c", "mobile.c", "esp_server.c", "esp_settings.c")
MOBILE_HEADERS = ("codec.h", "mobile.h", "esp_mobile.h")


def mdns_tree(path):
    """Bind the complete exported upstream subtree, including headers and Kconfig."""
    require(path.is_dir() and path.absolute() == path.resolve(), "missing mDNS checkout")
    tree = sha256()
    for entry in sorted(path.rglob("*")):
        require(not entry.is_symlink(), "symlink in mDNS export")
        if entry.is_file():
            tree.update(entry.relative_to(path).as_posix().encode() + b"\0")
            tree.update(sha256(entry.read_bytes()).digest())
    return tree.hexdigest()


def web_image(web=ROOT / "clients/web"):
    dist = child(web, "dist", True)
    names = ["build.mjs", "package.json", "package-lock.json", "tsconfig.json", ".node-version"]
    names.extend(p.relative_to(web).as_posix() for p in (web / "src").rglob("*") if p.is_file())
    for name in names:
        path = web / name
        require(path.resolve() == path.absolute() and path.is_file(), f"bad web input: {name}")
    sources = {name: sha256((web / name).read_bytes()).hexdigest() for name in names}
    require(sources == json_file(child(dist, "source-digest.json")),
            "stale Web sources, run npm ci && npm run build in clients/web")
    html, packed = (child(dist, name).read_bytes() for name in ("index.html", "index.html.gz"))
    require(0 < len(packed) <= 65536 and 0 < len(html) <= 262144
            and gzip.decompress(packed) == html, "bad Web payload or size limit")
    expected = {name: sha256(child(dist, name).read_bytes()).hexdigest()
                for name in ("index.html", "index.html.gz", "source-digest.json")}
    lines = child(dist, "SHA256SUMS").read_text().splitlines()
    require(len(lines) == len(expected) and
            {name: tag for tag, name in (line.split() for line in lines)} == expected,
            "Web output hashes do not match")
    return packed, expected
