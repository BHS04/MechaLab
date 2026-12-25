#!/usr/bin/env bash
# Floor-only articulated contact qualification from a generated saved CAD.
set -euo pipefail
[[ $# == 1 ]] || { echo "Usage: $0 EXAMPLE_BINARY_DIRECTORY" >&2; exit 2; }
bin=$(realpath "$1")
root=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"$bin/rotary_training_fixture" "$tmp/fixture"
project="$tmp/fixture/assembly.json"
settings="$tmp/fixture/settings.json"
python3 - "$project" "$settings" "$tmp/floor-off.json" <<'PY'
import json,hashlib,sys
from pathlib import Path
p,s,off=map(Path,sys.argv[1:])
d=json.loads(p.read_bytes())
# Grounded base away from the falling carriage. Carriage mesh's lower
# local edge = -8 mm, so origin 28 mm places bottom 20 mm above Z=0.
a,b=d["components"]
a["transform"]["position_m"]=[-.3,0.,.15]
b["transform"]["position_m"]=[0.,0.,.028]
d["reference_frames"][0]["transform"]["position_m"]=[.3,0.,-.122]
joint=d["joints"][0]
joint["kind"]="prismatic"
joint["limits"]={"minimum":-.4,"maximum":.2}
p.write_text(json.dumps(d))
v=json.loads(s.read_bytes())
v["source_sha256"]=hashlib.sha256(p.read_bytes()).hexdigest()
v["floor"]=True
for row in v["bodies"]:
    if row["mass_kg"] is not None: row["mass_kg"]=.20
s.write_text(json.dumps(v))
off.write_text(json.dumps(dict(v,floor=False)))
PY
"$bin/export_box_physics_urdf" "$project" "$settings" "$tmp/export" 1 2 3 .1
python3 "$root/scripts/verify_box_physics_urdf.py" "$project" "$settings" "$tmp/export"
urdf=$(find "$tmp/export" -name model.urdf)
for run in first second; do
    "$bin/native_sim_stream" --fast --body-poses --urdf-joints --articulated-floor --settings "$settings" "$project" > "$tmp/$run.trace"
done
cmp "$tmp/first.trace" "$tmp/second.trace"
python3 "$root/examples/ros2-native/bridge.py" --check --pose-tolerances .001 .03 --urdf "$urdf" < "$tmp/first.trace"
python3 "$root/scripts/verify_mujoco_urdf.py" "$urdf" "$tmp/first.trace" --position-limit-m .001 --angle-limit-rad .03
"$bin/native_sim_stream" --fast --body-poses --urdf-joints --passive-articulated --settings "$tmp/floor-off.json" "$project" > "$tmp/off.trace"
if python3 "$root/examples/ros2-native/bridge.py" --check --urdf "$urdf" < "$tmp/off.trace" > "$tmp/mismatch.log" 2>&1; then
    echo "Floor-off trace incorrectly accepted with floor-on URDF" >&2; exit 1
fi
grep -q 'same saved simulation settings' "$tmp/mismatch.log"
python3 - "$tmp" <<'PY'
import json,math,sys
from pathlib import Path
p=Path(sys.argv[1])
h,*rows=map(json.loads,(p/"first.trace").read_text().splitlines())
_,*off=map(json.loads,(p/"off.trace").read_text().splitlines())
assert h["engine"]=="rapier3d-f64-articulated-floor-v1" and len(rows)==len(off)==100
obs=[r["floor_contacts"][0] for r in rows]
assert not obs[0]["active_pair"] and abs(obs[0]["gap_m"]-(.02-.5*9.81*.05**2))<.0005
assert abs(rows[0]["position"][0]-off[0]["position"][0])<1e-12
assert off[4]["position"][0] < -.2
assert abs(rows[-1]["position"][0]+.02)<.0015
assert min(o["gap_m"] for o in obs)>-.0015 and abs(obs[-1]["vertical_com_velocity_m_s"])<.005
assert obs[-1]["active_pair"]
impulse=sum(o["interval_normal_impulse_n_s"] for o in obs[-20:])
expected=.2*(9.81+obs[-1]["vertical_com_velocity_m_s"]-obs[-21]["vertical_com_velocity_m_s"])
assert abs(impulse-expected)<.005
print(f"Saved CAD: settled gap {obs[-1]['gap_m']:.9f} m, "
      f"last-second normal impulse {impulse:.9f} N s (expected {expected:.9f}).")
PY
for invalid in no-floor drive passive-with-floor; do
    args=(--fast --body-poses --urdf-joints)
    if [[ "$invalid" == no-floor ]]; then
        args+=(--articulated-floor --settings "$tmp/floor-off.json")
    elif [[ "$invalid" == drive ]]; then
        args+=(--articulated-floor --exercise --settings "$settings")
    else
        args+=(--passive-articulated --settings "$settings")
    fi
    if "$bin/native_sim_stream" "${args[@]}" "$project" > "$tmp/rejected" 2> "$tmp/error"; then
        echo "Unexpectedly accepted $invalid" >&2; exit 1
    fi
    test ! -s "$tmp/rejected"
    grep -q 'articulated' "$tmp/error"
done
echo "Native floor contact and saved CAD replay passed; independent external FK only."
