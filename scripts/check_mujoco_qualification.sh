#!/usr/bin/env bash
# Extended external-engine audit, using only generated benchtop assemblies.
# The final passive trajectory gate is deliberately strict and may fail:
# import/pose replay passing is not the same as dynamics equivalence.
set -euo pipefail
[[ $# == 1 ]] || { echo "Usage: $0 EXAMPLE_BINARY_DIRECTORY" >&2; exit 2; }
bin=$(realpath "$1")
root=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
bash "$root/scripts/check_mujoco_urdf.sh" "$bin"
"$bin/rotary_training_fixture" "$tmp/shared" --urdf-mixed
"$bin/rotary_training_fixture" "$tmp/pendulum"
python3 - "$tmp" <<'PY'
import hashlib,json,math,sys
from pathlib import Path
root=Path(sys.argv[1])
# Both modifications concern fresh synthetic saved fixtures only.
for case in ("shared", "pendulum"):
    folder=root/case
    project=folder/"assembly.json"
    doc=json.loads(project.read_bytes())
    if case=="shared":
        _,arm,carriage=doc["components"]
        old=carriage["geometry_asset_id"]
        carriage["geometry_asset_id"]=arm["geometry_asset_id"]
        carriage["appearance"]={"base_color_srgba":[.8,.2,.4,1.]}
        doc["geometry_assets"]=[asset for asset in doc["geometry_assets"] if asset["id"]!=old]
    else:
        # Both aligned pivot frames point along +Y instead of vertical +Z.
        # This generates gravity-driven motion with no motor or floor.
        for frame in doc["reference_frames"]:
            frame["transform"]["rotation_xyzw"]=[-math.sqrt(.5),0.,0.,math.sqrt(.5)]
    project.write_text(json.dumps(doc))
    settings=folder/"settings.json"
    data=json.loads(settings.read_bytes())
    data["source_sha256"]=hashlib.sha256(project.read_bytes()).hexdigest()
    settings.write_text(json.dumps(data))
PY
for case in shared pendulum; do
    "$bin/export_box_physics_urdf" "$tmp/$case/assembly.json" "$tmp/$case/settings.json" "$tmp/$case-export" 1 2 3 .1
    mv "$tmp/$case-export" "$tmp/$case relocated"
    python3 "$root/scripts/verify_mujoco_visual_urdf.py" "$tmp/$case/assembly.json" "$tmp/$case/settings.json" "$tmp/$case relocated"
done
# Deliberately corrupt one visual byte in a disposable exported copy. The
# actual importer must never run on an unverified resource.
mesh=$(find "$tmp/shared relocated" -name '*.obj' | head -1)
cp "$mesh" "$tmp/original.obj"
printf '\nv 0 0 0\n' >> "$mesh"
if python3 "$root/scripts/verify_mujoco_visual_urdf.py" "$tmp/shared/assembly.json" "$tmp/shared/settings.json" "$tmp/shared relocated" > "$tmp/corrupt.log" 2>&1; then
    echo "Corrupt visual unexpectedly imported" >&2; exit 1
fi
grep -q "OBJ checksum mismatch" "$tmp/corrupt.log"
cp "$tmp/original.obj" "$mesh"
"$bin/native_sim_stream" --fast --body-poses --urdf-joints --settings "$tmp/pendulum/settings.json" "$tmp/pendulum/assembly.json" > "$tmp/passive.trace"
urdf=$(find "$tmp/pendulum relocated" -name model.urdf)
python3 "$root/scripts/verify_mujoco_urdf.py" "$urdf" "$tmp/passive.trace" --position-limit-m .001 --angle-limit-rad .03
# Do not mask an actual dynamics failure with narrower time or looser tolerance.
python3 "$root/scripts/verify_mujoco_passive_pendulum.py" "$tmp/pendulum/assembly.json" "$tmp/pendulum/settings.json" "$tmp/pendulum relocated" "$tmp/passive.trace" --max-error-rad .05
