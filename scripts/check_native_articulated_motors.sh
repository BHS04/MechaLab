#!/usr/bin/env bash
# Opt-in simulated motor qualification; generic saved CAD and no contact.
set -euo pipefail
[[ $# == 1 ]] || { echo "Usage: $0 EXAMPLE_BINARY_DIRECTORY" >&2; exit 2; }
bin=$(realpath "$1")
root=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"$bin/rotary_training_fixture" "$tmp/fixture" --urdf-mixed
project="$tmp/fixture/assembly.json"
settings="$tmp/fixture/settings.json"
python3 - "$settings" "$tmp/heavy.json" "$tmp/floor.json" <<'PY'
import json,sys
from pathlib import Path
d=json.loads(Path(sys.argv[1]).read_bytes())
Path(sys.argv[3]).write_text(json.dumps(dict(d,floor=True)))
for b,m in zip((b for b in d["bodies"] if b["mass_kg"] is not None),(.125,.7)):
    b["mass_kg"]=m
Path(sys.argv[2]).write_text(json.dumps(d))
PY
for variant in base heavy; do
    source="$settings"
    [[ "$variant" == base ]] || source="$tmp/heavy.json"
    "$bin/export_box_physics_urdf" "$project" "$source" "$tmp/$variant" 1 2 3 .1
    python3 "$root/scripts/verify_box_physics_urdf.py" "$project" "$source" "$tmp/$variant"
    urdf=$(find "$tmp/$variant" -name model.urdf)
    for run in first second; do
        "$bin/native_sim_stream" --fast --body-poses --urdf-joints --articulated-motors --exercise \
          --settings "$source" "$project" > "$tmp/$variant-$run.trace"
    done
    cmp "$tmp/$variant-first.trace" "$tmp/$variant-second.trace"
    python3 "$root/examples/ros2-native/bridge.py" --check --pose-tolerances .001 .03 --urdf "$urdf" < "$tmp/$variant-first.trace"
    python3 "$root/scripts/verify_mujoco_urdf.py" "$urdf" "$tmp/$variant-first.trace" --position-limit-m .001 --angle-limit-rad .03
    python3 - "$tmp/$variant-first.trace" <<'PY'
import json,math,sys
h,*rows=map(json.loads,open(sys.argv[1]))
assert h["engine"]=="rapier3d-f64-articulated-motors-v1"
assert h["motor_effort_measurement"]=="unavailable" and len(rows)==100
expected={"rad":(.25,100.,5.,10.,.03),"m":(.02,200.,20.,50.,.0025)}
for i,j in enumerate(h["joints"]):
    amp,k,d,cap,tolerance=expected[j["unit"]]
    for n,r in enumerate(rows,1):
        assert r["active_contact_pairs"]==0
        command=r["motor_commands"][i]
        assert set(command)=={"target","stiffness","damping","max_effort"}
        assert abs(command["target"]-amp*math.sin(math.tau*n/100))<1e-12
        assert (command["stiffness"],command["damping"],command["max_effort"])==(k,d,cap)
    positions=[r["position"][i] for r in rows]
    error=max(abs(r["position"][i]-r["motor_commands"][i]["target"]) for r in rows)
    assert min(positions)<-.5*amp and max(positions)>.5*amp
    assert error<=tolerance, f"tracking error {error} exceeds fixture tolerance {tolerance}"
    print(f"{j['unit']} measured range [{min(positions):.6g}, {max(positions):.6g}], max tracking error {error:.6g}.")
PY
done
# Reject any mode request that could silently change contact or command scope.
for invalid in floor no-exercise both-profiles; do
    args=(--fast --body-poses --urdf-joints --articulated-motors)
    if [[ "$invalid" == floor ]]; then
        args+=(--exercise --settings "$tmp/floor.json")
    elif [[ "$invalid" == no-exercise ]]; then
        args+=(--settings "$settings")
    else
        args+=(--exercise --passive-articulated --settings "$settings")
    fi
    if "$bin/native_sim_stream" "${args[@]}" "$project" > "$tmp/rejected" 2> "$tmp/error"; then
        echo "Unexpectedly accepted $invalid" >&2; exit 1
    fi
    test ! -s "$tmp/rejected"
    grep -q "articulated" "$tmp/error"
done
echo "Articulated two-joint motor replay and configured-cap/command checks passed."
