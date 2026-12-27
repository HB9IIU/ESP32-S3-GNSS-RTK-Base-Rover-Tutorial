"""Compress the base dashboard so the firmware embeds and serves gzip files.

Edit the originals in data/. This runs before every base build and writes the
compressed copies to .pio/embed/, which board_build.embed_files refers to.
"""
import gzip
from pathlib import Path

Import("env")  # noqa: F821 - provided by PlatformIO

project = Path(env.subst("$PROJECT_DIR"))  # noqa: F821
output = project / ".pio" / "embed"
output.mkdir(parents=True, exist_ok=True)

for source in ("index.html", "vendor/leaflet/leaflet.js", "vendor/leaflet/leaflet.css"):
    path = project / "data" / source
    # mtime=0 keeps the output identical when the source has not changed.
    packed = gzip.compress(path.read_bytes(), 9, mtime=0)
    target = output / (path.name + ".gz")
    if not target.exists() or target.read_bytes() != packed:
        target.write_bytes(packed)
