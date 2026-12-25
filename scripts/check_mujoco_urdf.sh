#!/usr/bin/env bash
# Run with optional MuJoCo 3.3.7 available to Python. Generic saved fixture only.
set -euo pipefail
[[ $# == 1 ]] || { echo "Usage: $0 EXAMPLE_BINARY_DIRECTORY" >&2; exit 2; }
bin=$(realpath "$1")
root=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"$bin/rotary_training_fixture" "$tmp/fixture" --urdf-mixed
project="$tmp/fixture/assembly.json"
settings="$tmp/fixture/settings.json"
python3 - "$settings" "$tmp/unequal.json" "$tmp/heavy.json" <<'PY'
import json,sys
from pathlib import Path
d=json.loads(Path(sys.argv[1]).read_text())
for row, mass in zip((r for r in d["bodies"] if r["mass_kg"] is not None), (.105, .125)):
    row["mass_kg"]=mass
Path(sys.argv[2]).write_text(json.dumps(d))
for row, mass in zip((r for r in d["bodies"] if r["mass_kg"] is not None), (.125, .7)):
    row["mass_kg"]=mass
Path(sys.argv[3]).write_text(json.dumps(d))
PY
for variant in base unequal; do
    source="$settings"
    [[ "$variant" == base ]] || source="$tmp/unequal.json"
    "$bin/export_box_physics_urdf" "$project" "$source" "$tmp/$variant" 1 2 3 .1
    python3 "$root/scripts/verify_box_physics_urdf.py" "$project" "$source" "$tmp/$variant"
    urdf=$(find "$tmp/$variant" -name model.urdf)
    "$bin/native_sim_stream" --fast --body-poses --urdf-joints --exercise --settings "$source" "$project" > "$tmp/$variant.trace"
    python3 "$root/examples/ros2-native/bridge.py" --check --pose-tolerances .001 .03 --urdf "$urdf" < "$tmp/$variant.trace"
    python3 "$root/scripts/verify_mujoco_urdf.py" "$urdf" "$tmp/$variant.trace" --position-limit-m .001 --angle-limit-rad .03
done
# Wrong sign on either reversed axis must be caught by actual external FK.
python3 - "$urdf" "$tmp" <<'PY'
from pathlib import Path
import re,sys
xml=Path(sys.argv[1]).read_text()
matches=list(re.finditer(r'axis xyz="0 0 -1"',xml))
assert len(matches)==2
for i,m in enumerate(matches):
    Path(sys.argv[2],f"wrong-{i}.urdf").write_text(xml[:m.start()]+'axis xyz="0 0 1"'+xml[m.end():])
PY
for wrong in "$tmp"/wrong-*.urdf; do
    if python3 "$root/scripts/verify_mujoco_urdf.py" "$wrong" "$tmp/unequal.trace" --position-limit-m .001 --angle-limit-rad .03 > "$tmp/wrong.log" 2>&1; then
        echo "External engine accepted wrong joint direction" >&2; exit 1
    fi
    grep -q "MuJoCo measured poses exceed comparison tolerances" "$tmp/wrong.log"
    cat "$tmp/wrong.log"
done
# A heavier payload exposes actual native constraint compliance. Do not
# silently relax the reviewed tolerances or publish this inaccurate replay.
"$bin/export_box_physics_urdf" "$project" "$tmp/heavy.json" "$tmp/heavy" 1 2 3 .1
python3 "$root/scripts/verify_box_physics_urdf.py" "$project" "$tmp/heavy.json" "$tmp/heavy"
urdf=$(find "$tmp/heavy" -name model.urdf)
"$bin/native_sim_stream" --fast --body-poses --urdf-joints --exercise --settings "$tmp/heavy.json" "$project" > "$tmp/heavy.trace"
if python3 "$root/examples/ros2-native/bridge.py" --replay --pose-tolerances .001 .03 --urdf "$urdf" < "$tmp/heavy.trace" > "$tmp/heavy-bridge.log" 2>&1; then
    echo "Heavy-load replay unexpectedly passed" >&2; exit 1
fi
grep -q "URDF pose mismatch" "$tmp/heavy-bridge.log"
cat "$tmp/heavy-bridge.log"
if python3 "$root/scripts/verify_mujoco_urdf.py" "$urdf" "$tmp/heavy.trace" --position-limit-m .001 --angle-limit-rad .03 > "$tmp/heavy-mujoco.log" 2>&1; then
    echo "Heavy-load comparison unexpectedly passed" >&2; exit 1
fi
grep -q "MuJoCo measured poses exceed comparison tolerances" "$tmp/heavy-mujoco.log"
cat "$tmp/heavy-mujoco.log"
echo "Actual MuJoCo imports, two passing mass variants, reversed-axis and heavy-load negative controls passed."
