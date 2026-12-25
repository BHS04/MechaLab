#!/usr/bin/env bash
set -euo pipefail
[[ $# == 1 ]] || { echo "Usage: $0 DIRECTORY_CONTAINING_RUST_EXAMPLE_BINARIES" >&2; exit 2; }
bin=$(realpath "$1")
root=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"$bin/rotary_training_fixture" "$tmp/fixture" --urdf-mixed
source="$tmp/fixture/assembly.json"
base="$tmp/fixture/settings.json"
"$bin/export_box_physics_urdf" "$source" "$base" "$tmp/base" 1 2 3 .1
python3 "$root/scripts/verify_box_physics_urdf.py" "$source" "$base" "$tmp/base"
python3 - "$tmp" <<'PY'
import json,sys
from pathlib import Path
p=Path(sys.argv[1])
d=json.loads((p/"fixture/settings.json").read_text())
moving=[b for b in d["bodies"] if b["mass_kg"] is not None]
moving[0]["mass_kg"]=.125
moving[1]["mass_kg"]=.7
(p/"variant.json").write_text(json.dumps(d))
d["version"]=2
d["convex_hulls"]=True
(p/"unsupported.json").write_text(json.dumps(d))
d["version"]=1
d.pop("convex_hulls")
d["source_sha256"]="0"*64
(p/"stale.json").write_text(json.dumps(d))
PY
"$bin/export_box_physics_urdf" "$source" "$tmp/variant.json" "$tmp/variant" 1 2 3 .1
python3 "$root/scripts/verify_box_physics_urdf.py" "$source" "$tmp/variant.json" "$tmp/variant"
python3 - "$tmp" <<'PY'
import json,math,sys
from pathlib import Path
p=Path(sys.argv[1])
a,b=(json.loads((p/x/"visual-urdf.json").read_text())["physics"]["bodies"] for x in ("base","variant"))
for aa,bb in zip(a,b):
    assert aa["body_id"]==bb["body_id"] and aa["center_m"]==bb["center_m"] and aa["size_m"]==bb["size_m"]
    if aa["inertial"]:
        aa,bb=aa["inertial"],bb["inertial"]
        ratio=bb["mass_kg"]/aa["mass_kg"]
        assert all(math.isclose(y,x*ratio) for x,y in zip(aa["inertia_diag_kg_m2"],bb["inertia_diag_kg_m2"]))
PY
for kind in unsupported stale; do
    if "$bin/export_box_physics_urdf" "$source" "$tmp/$kind.json" "$tmp/rejected-$kind" 1 2 3 .1; then
        echo "Invalid settings unexpectedly exported" >&2; exit 1
    fi
    test ! -e "$tmp/rejected-$kind"
done
if "$bin/export_box_physics_urdf" "$source" "$base" "$tmp/base" 1 2 3 .1; then
    echo "Existing output unexpectedly overwritten" >&2; exit 1
fi
python3 "$root/scripts/verify_box_physics_urdf.py" "$source" "$base" "$tmp/base"
echo "Box physics settings, COM tensor, mass scaling and negative controls passed."
