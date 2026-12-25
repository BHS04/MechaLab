#!/usr/bin/env bash
# Opt-in native reduced-coordinate qualification. Generic saved CAD only.
set -euo pipefail
[[ $# == 1 ]] || { echo "Usage: $0 EXAMPLE_BINARY_DIRECTORY" >&2; exit 2; }
bin=$(realpath "$1")
root=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"$bin/rotary_training_fixture" "$tmp/pendulum"
"$bin/rotary_training_fixture" "$tmp/slider"
"$bin/rotary_training_fixture" "$tmp/coupled" --urdf-mixed
python3 - "$tmp" <<'PY'
import hashlib,json,math,sys
from pathlib import Path
root=Path(sys.argv[1])
for case in ("pendulum","slider","coupled"):
    folder=root/case
    project=folder/"assembly.json"
    doc=json.loads(project.read_bytes())
    if case=="pendulum":
        for frame in doc["reference_frames"]:
            frame["transform"]["rotation_xyzw"]=[-math.sqrt(.5),0.,0.,math.sqrt(.5)]
    elif case=="slider":
        joint=doc["joints"][0]
        joint["kind"]="prismatic"
        joint["limits"]={"minimum":-.025,"maximum":.05}
        for a,b in (("body_a_id","body_b_id"),("frame_a_id","frame_b_id")):
            joint[a],joint[b]=joint[b],joint[a]
    else:
        angle=math.pi/6
        c,s=math.cos(angle),math.sin(angle)
        q=[0.,math.sin(angle/2),0.,math.cos(angle/2)]
        for part in doc["components"]:
            t=part["transform"]
            x,y,z=t["position_m"]
            t["position_m"]=[c*x+s*z,y,-s*x+c*z]
            assert t["rotation_xyzw"]==[0,0,0,1]
            t["rotation_xyzw"]=q
    project.write_text(json.dumps(doc))
    settings=folder/"settings.json"
    data=json.loads(settings.read_bytes())
    data["source_sha256"]=hashlib.sha256(project.read_bytes()).hexdigest()
    settings.write_text(json.dumps(data))
    if case=="pendulum":
        (folder/"floor.json").write_text(json.dumps(dict(data,floor=True)))
PY
for case in pendulum slider coupled; do
    project="$tmp/$case/assembly.json"
    settings="$tmp/$case/settings.json"
    "$bin/export_box_physics_urdf" "$project" "$settings" "$tmp/$case-export" 1 2 3 .1
    python3 "$root/scripts/verify_box_physics_urdf.py" "$project" "$settings" "$tmp/$case-export"
    urdf=$(find "$tmp/$case-export" -name model.urdf)
    for run in first second; do
        "$bin/native_sim_stream" --fast --body-poses --urdf-joints --passive-articulated --settings "$settings" "$project" > "$tmp/$case-$run.trace"
    done
    cmp "$tmp/$case-first.trace" "$tmp/$case-second.trace"
    python3 "$root/examples/ros2-native/bridge.py" --check --pose-tolerances .001 .03 --urdf "$urdf" < "$tmp/$case-first.trace"
    python3 "$root/scripts/verify_mujoco_urdf.py" "$urdf" "$tmp/$case-first.trace" --position-limit-m .001 --angle-limit-rad .03
done
python3 "$root/scripts/verify_mujoco_passive_pendulum.py" "$tmp/pendulum/assembly.json" "$tmp/pendulum/settings.json" "$tmp/pendulum-export" "$tmp/pendulum-first.trace" --max-error-rad .05
python3 - "$tmp" <<'PY'
import json,sys,math
from pathlib import Path
root=Path(sys.argv[1])
for case in ("pendulum","slider","coupled"):
    header,*rows=map(json.loads,(root/f"{case}-first.trace").read_text().splitlines())
    assert header["engine"]=="rapier3d-f64-articulated-passive-v1"
    assert len(rows)==100 and all(r["active_contact_pairs"]==0 for r in rows)
    if case=="slider":
        q=[r["position"][0] for r in rows]
        assert abs(q[0]-.5*9.81*.05**2)<.0003
        assert max(q)<.0501 and abs(q[-1]-.05)<1e-7
        print(f"Reversed slider: terminal {q[-1]:.9f} m, peak {max(q):.9f} m.")
    if case=="coupled":
        ranges=[(min(r["position"][i] for r in rows),max(r["position"][i] for r in rows)) for i in range(2)]
        assert ranges[0][1]-ranges[0][0]>.1 and ranges[1][1]-ranges[1][0]>.01
        assert ranges[1][0]>-.0301 and ranges[1][1]<.0301
        print(f"Tilted reversed 2-DOF assembly: {ranges} (rad, m).")
PY
project="$tmp/pendulum/assembly.json"
settings="$tmp/pendulum/settings.json"
# Legacy still selects the original engine. No hidden migration of run settings.
"$bin/native_sim_stream" --fast --body-poses --urdf-joints --settings "$settings" "$project" > "$tmp/legacy.trace"
python3 - "$tmp/legacy.trace" <<'PY'
import json,sys
with open(sys.argv[1]) as stream: assert json.loads(stream.readline())["engine"]=="rapier3d-f64"
PY
for invalid in floor exercise missing-settings; do
    args=(--fast --body-poses --urdf-joints --passive-articulated)
    if [[ "$invalid" == floor ]]; then args+=(--settings "$tmp/pendulum/floor.json")
    elif [[ "$invalid" == exercise ]]; then args+=(--exercise --settings "$settings")
    fi
    if "$bin/native_sim_stream" "${args[@]}" "$project" > "$tmp/rejected" 2> "$tmp/error"; then
        echo "Unexpectedly accepted $invalid" >&2; exit 1
    fi
    test ! -s "$tmp/rejected"
    grep -q "passive.articulated" "$tmp/error"
done
echo "Passive articulated qualification passed; default solver untouched."
