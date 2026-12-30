#!/usr/bin/env bash
# Descramble one or more .ota files into plain container payloads.
# Usage: unpack-ota.sh <file.ota> [more.ota ...]
# Writes <file>.unscrambled next to each input. See docs/reverse-engineering.md for the containers.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
for f in "$@"; do
  out="${f%.ota}.unscrambled"
  python3 -I - "$f" "$out" "$here/ato_decode.py" <<'PY'
import sys, runpy, pathlib
src, dst, tool = sys.argv[1], sys.argv[2], sys.argv[3]
ns = runpy.run_path(tool)              # provides descramble()
data = pathlib.Path(src).read_bytes()
pathlib.Path(dst).write_bytes(ns["descramble"](data))
print(f"{src} -> {dst} ({len(data)} bytes), magic={data[0x1c:0x20]!r} -> {ns['descramble'](data)[0x1c:0x20]!r}")
PY
done
