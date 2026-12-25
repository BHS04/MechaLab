#!/usr/bin/env bash
# Local end-to-end proof, using generated CAD only. No ROS or hardware.
set -euo pipefail
[[ $# == 1 ]] || { echo "Usage: $0 EXAMPLE_BINARY_DIRECTORY" >&2; exit 2; }
bin=$(realpath "$1")
root=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"$bin/rotary_training_fixture" "$tmp/fixture" --urdf-mixed
project="$tmp/fixture/assembly.json"
settings="$tmp/fixture/settings.json"
"$bin/export_box_physics_urdf" "$project" "$settings" "$tmp/export" 1 2 3 .1
python3 "$root/scripts/verify_box_physics_urdf.py" "$project" "$settings" "$tmp/export"
urdf=$(find "$tmp/export" -name model.urdf)
stream() {
    "$bin/native_sim_stream" --fast --body-poses --urdf-joints --exercise "$@" "$project"
}
check() {
    python3 "$root/examples/ros2-native/bridge.py" --check --urdf "$urdf" < "$1"
}
stream --settings "$settings" > "$tmp/base.trace"
check "$tmp/base.trace"
python3 "$root/scripts/verify_urdf_motion.py" "$urdf" "$tmp/base.trace" --require-motion --position-limit-m .001 --angle-limit-rad .03
python3 - "$tmp" <<'PY'
from pathlib import Path
import json, sys
p=Path(sys.argv[1])
d=json.loads((p/"fixture/settings.json").read_text())
d["bodies"].reverse()
(p/"reordered.json").write_text(json.dumps(d,indent=4))
d=json.loads((p/"fixture/settings.json").read_text())
for name, change in [("floor",{"floor":True}),("friction",{"friction":.6}),("hull",{"version":2,"convex_hulls":True})]:
    (p/f"{name}.json").write_text(json.dumps(dict(d,**change)))
for b in d["bodies"]:
    if b["mass_kg"] is not None:
        b["mass_kg"] *= 2
(p/"mass.json").write_text(json.dumps(d))
PY
stream --settings "$tmp/reordered.json" > "$tmp/reordered.trace"
check "$tmp/reordered.trace"
cmp "$tmp/base.trace" "$tmp/reordered.trace"
stream > "$tmp/legacy.trace"
for changed in legacy mass floor friction hull; do
    if [[ "$changed" != legacy ]]; then
        stream --settings "$tmp/$changed.json" > "$tmp/$changed.trace"
    fi
    if check "$tmp/$changed.trace" > "$tmp/negative.log" 2>&1; then
        echo "Mismatched $changed stream unexpectedly accepted" >&2; exit 1
    fi
    grep -q "same saved simulation settings" "$tmp/negative.log"
    if [[ "$changed" == mass ]]; then
        # Prove the actual measured run changed, not just the header digest.
        python3 - "$tmp/base.trace" "$tmp/mass.trace" <<'PY'
import json,sys
from pathlib import Path
a,b=[list(map(json.loads,Path(f).read_text().splitlines())) for f in sys.argv[1:]]
assert a[1:] != b[1:], "Mass alteration did not change measured simulation"
PY
    fi
done
# A different export and stream using the same changed saved settings must agree.
"$bin/export_box_physics_urdf" "$project" "$tmp/mass.json" "$tmp/changed-export" 1 2 3 .1
urdf=$(find "$tmp/changed-export" -name model.urdf)
check "$tmp/mass.trace"
echo "Settings-bound replay, canonical row order, measured mass response and negative controls passed."
