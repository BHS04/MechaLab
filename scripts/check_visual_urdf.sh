#!/usr/bin/env bash
# Source-only verification of portable visual URDF; no ROS install or hardware.
set -euo pipefail
[[ $# == 1 ]] || { echo "Usage: $0 DIRECTORY_CONTAINING_RUST_EXAMPLE_BINARIES" >&2; exit 2; }
bin=$(realpath "$1")
root=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"$bin/rotary_training_fixture" "$tmp/fixture" --urdf-mixed
source="$tmp/fixture/assembly.json"
"$bin/export_visual_urdf" "$source" "$tmp/export" 1 2 3 .1
python3 "$root/scripts/verify_visual_urdf.py" "$source" "$tmp/export"
mv "$tmp/export" "$tmp/relocated with spaces"
bundle="$tmp/relocated with spaces"
python3 "$root/scripts/verify_visual_urdf.py" "$source" "$bundle"
urdf=$(find "$bundle" -name model.urdf)
"$bin/native_sim_stream" --fast --urdf-joints --body-poses --exercise "$source" > "$tmp/trace"
python3 "$root/examples/ros2-native/bridge.py" --check --urdf "$urdf" < "$tmp/trace"
python3 "$root/scripts/verify_urdf_motion.py" "$urdf" "$tmp/trace" --require-motion --position-limit-m .001 --angle-limit-rad .03
# The output directory is immutable to another export.
if "$bin/export_visual_urdf" "$source" "$bundle" 1 2 3 .1; then
    echo "Existing folder unexpectedly overwritten" >&2; exit 1
fi
python3 "$root/scripts/verify_visual_urdf.py" "$source" "$bundle"
# Two independently colored occurrences may share one saved asset.
cp -a "$tmp/fixture" "$tmp/shared"
python3 - "$tmp/shared/assembly.json" <<'PY'
import json, sys
from pathlib import Path
path = Path(sys.argv[1])
d = json.loads(path.read_text())
a, b, c = d["components"]
old = c["geometry_asset_id"]
c["geometry_asset_id"] = b["geometry_asset_id"]
c["appearance"] = {"base_color_srgba": [0.8, 0.2, 0.4, 1.]}
d["geometry_assets"] = [asset for asset in d["geometry_assets"] if asset["id"] != old]
path.write_text(json.dumps(d))
PY
"$bin/export_visual_urdf" "$tmp/shared/assembly.json" "$tmp/shared-export" 1 2 3 .1
python3 "$root/scripts/verify_visual_urdf.py" "$tmp/shared/assembly.json" "$tmp/shared-export"
python3 - "$tmp/shared-export/visual-urdf.json" <<'PY'
import json, sys
d = json.load(open(sys.argv[1]))
assert len(d["instances"]) == 3 and len(d["meshes"]) == 2
PY
# Tamper with the copy. A verified mesh checksum must fail before reuse.
mesh=$(find "$bundle" -name '*.obj' | head -1)
cp "$mesh" "$tmp/original.obj"
printf '\nv 0 0 0\n' >> "$mesh"
if python3 "$root/scripts/verify_visual_urdf.py" "$source" "$bundle" > "$tmp/corrupt.log" 2>&1; then
    echo "Corrupt OBJ unexpectedly accepted" >&2; exit 1
fi
grep -q "OBJ checksum mismatch" "$tmp/corrupt.log"
cp "$tmp/original.obj" "$mesh"
printf '\n' >> "$source"
if python3 "$root/scripts/verify_visual_urdf.py" "$source" "$bundle" > "$tmp/stale.log" 2>&1; then
    echo "Stale revision unexpectedly accepted" >&2; exit 1
fi
grep -q "Wrong visual bundle revision" "$tmp/stale.log"
# Mutate a canonical sidecar only in the generated fixture, before export.
object=$(python3 - "$source" <<'PY2'
from pathlib import Path
import sys,json
path = Path(sys.argv[1])
digest = json.loads(path.read_text())["geometry_assets"][0]["mesh_sha256"]
print(Path(str(path) + ".assets") / "sha256" / digest[:2] / digest)
PY2
)
printf 'corrupt' >> "$object"
if "$bin/export_visual_urdf" "$source" "$tmp/rejected" 1 2 3 .1; then
    echo "Corrupt sidecar unexpectedly exported" >&2; exit 1
fi
test ! -e "$tmp/rejected"
echo "Visual resource relocation, shared meshes, colors, motion, stale and corrupt rejection, no-overwrite verified."
