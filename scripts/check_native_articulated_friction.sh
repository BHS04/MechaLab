#!/usr/bin/env bash
# Independent normal-load/friction audit on generated saved CAD; no hardware.
set -euo pipefail
[[ $# == 1 || ( $# == 2 && "$2" == "--desktop-tests" ) ]] || {
    echo "Usage: $0 EXAMPLE_BINARY_DIRECTORY [--desktop-tests]" >&2
    exit 2
}
bin=$(realpath "$1")
root=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"$bin/rotary_training_fixture" "$tmp/fixture" --urdf-mixed
project="$tmp/fixture/assembly.json"
settings="$tmp/fixture/settings.json"
python3 - "$tmp/fixture" <<'PY'
import json,hashlib,sys
from pathlib import Path
p=Path(sys.argv[1])
f=p/"assembly.json"
d=json.loads(f.read_bytes())
a,b,c=d["components"]
a["transform"]["position_m"]=[-.3,0.,.2]
b["transform"]["position_m"]=[0.,0.,.15]
c["transform"]["position_m"]=[0.,0.,.028]
frames=d["reference_frames"]
frames[0]["transform"]["position_m"]=[.3,0.,-.05]
frames[1]["transform"]["position_m"]=[0.,0.,0.]
frames[2]["transform"]["position_m"]=[0.,0.,-.122]
frames[3]["transform"]["position_m"]=[0.,0.,0.]
j,k=d["joints"]
j["kind"]="prismatic"
j["limits"]={"minimum":-.2,"maximum":.4}
k["limits"]={"minimum":-.5,"maximum":.5}
f.write_text(json.dumps(d))
s=p/"settings.json"
v=json.loads(s.read_bytes())
v["source_sha256"]=hashlib.sha256(f.read_bytes()).hexdigest()
v["floor"]=True
for row,mass in zip((row for row in v["bodies"] if row["mass_kg"] is not None),(.05,.2)):
    row["mass_kg"]=mass
s.write_text(json.dumps(v))
(p/"zero.json").write_text(json.dumps(dict(v,friction=0.)))
(p/"drive-id").write_text("joint_"+k["id"].replace("-",""))
PY
if [[ ${2:-} == --desktop-tests ]]; then
    # Generate the exact saved CAD for the desktop replay qualification.
    # No MuJoCo, ROS, display, or package build is needed.
    "$bin/rotary_training_fixture" "$tmp/rotary"
    cd "$root"
    MECHALAB_DESKTOP_ARTICULATED_FIXTURE="$tmp/fixture" \
    MECHALAB_DESKTOP_ARTICULATED_ROTARY_FIXTURE="$tmp/rotary" \
        cargo test --locked -p mechalab-desktop --bin mechalab desktop_articulated_ -- --ignored --nocapture --test-threads=1
    exit
fi
drive=$(cat "$tmp/fixture/drive-id")
for variant in zero friction; do
    source="$settings"
    [[ "$variant" != zero ]] || source="$tmp/fixture/zero.json"
    "$bin/export_box_physics_urdf" "$project" "$source" "$tmp/$variant" 1 2 3 .1
    python3 "$root/scripts/verify_box_physics_urdf.py" "$project" "$source" "$tmp/$variant"
    urdf=$(find "$tmp/$variant" -name model.urdf)
    for run in first second; do
        "$bin/native_sim_stream" --fast --body-poses --urdf-joints --articulated-floor-motors --exercise \
          --drive-joint "$drive" --settings "$source" "$project" > "$tmp/$variant-$run.trace"
    done
    cmp "$tmp/$variant-first.trace" "$tmp/$variant-second.trace"
    python3 "$root/examples/ros2-native/bridge.py" --check --pose-tolerances .001 .03 --urdf "$urdf" < "$tmp/$variant-first.trace"
    python3 "$root/scripts/verify_mujoco_urdf.py" "$urdf" "$tmp/$variant-first.trace" --position-limit-m .001 --angle-limit-rad .03
done
python3 - "$tmp" <<'PY'
import json,sys
from pathlib import Path
p=Path(sys.argv[1])
results=[]
for variant in ("zero","friction"):
    h,*rows=map(json.loads,(p/f"{variant}-first.trace").read_text().splitlines())
    assert len(rows)==100 and h["engine"]=="rapier3d-f64-articulated-floor-motors-v1"
    assert h["motor_effort_measurement"]=="unavailable"
    # All free during the first second, then just the authored reversed horizontal axis.
    assert all(r["motor_commands"]==[None,None] for r in rows[:20])
    assert all(r["motor_commands"]==[None,{"target":.4,"stiffness":100.,"damping":.01,"max_effort":1.5}] for r in rows[20:])
    window=rows[20:25]
    assert all(not r["floor_contacts"][0]["active_pair"] and r["floor_contacts"][1]["active_pair"] for r in window)
    normal=sum(r["floor_contacts"][1]["interval_normal_impulse_n_s"] for r in window)
    tangent=sum(r["floor_contacts"][1]["interval_tangent_impulse_sum_n_s"] for r in window)
    travel=window[-1]["position"][1]
    speed=-window[-1]["floor_contacts"][1]["horizontal_com_velocity_m_s"][0]
    assert abs(normal-.25*9.81*.25)<.01
    assert abs(rows[19]["position"][1])<1e-8
    print(f"{variant}: travel {travel:.9f} m, speed {speed:.9f} m/s, normal {normal:.9f} N s, tangential magnitude sum {tangent:.9f} N s")
    results.append((travel,speed,normal,tangent))
x0,v0,_,t0=results[0]
x1,v1,n1,t1=results[1]
assert abs(v0-1.5*.25/.2)<.04 and abs(x0-.5*1.5/.2*.25**2)<.005
assert .01<x1<x0 and 0.1<v1<v0 and abs(t0)<1e-10
assert abs(t1-.4*n1)<.005 and abs(t1-.2*(v0-v1))<.02
PY
if "$bin/native_sim_stream" --fast --body-poses --urdf-joints --articulated-floor-motors --exercise \
    --drive-joint joint_missing --settings "$settings" "$project" > "$tmp/rejected" 2> "$tmp/error"; then
    echo "Unknown drive joint unexpectedly accepted" >&2; exit 1
fi
test ! -s "$tmp/rejected"
grep -q 'selected drive joint' "$tmp/error"
echo "Saved articulated friction qualification passed; actual MuJoCo imported FK only."
