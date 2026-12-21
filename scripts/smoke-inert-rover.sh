#!/usr/bin/env bash
# Exercise the same inert saved fixture through generation, replay, validation and export.
set -euo pipefail

cd "$(dirname "$0")/.."
if [[ -n "${MECHALAB_SMOKE_OUTPUT:-}" ]]; then
    scratch="$MECHALAB_SMOKE_OUTPUT"
    mkdir -- "$scratch"
else
    scratch="$(mktemp -d)"
    trap 'rm -rf -- "$scratch"' EXIT
fi

run_example() {
    local example="$1"
    shift
    if [[ -n "${MECHALAB_SMOKE_RUNNER:-}" ]]; then
        python3 "$MECHALAB_SMOKE_RUNNER" --stage "$example" "$@"
    elif [[ "$example" == run_saved_rover ]]; then
        cargo run --quiet -p mecha-application --features rover-bench --example "$example" -- "$@"
    else
        cargo run --quiet -p mecha-application --example "$example" -- "$@"
    fi
}
fixture="$scratch/rover"
project="$fixture/inert-rover.json"
prefix=4d4c524f-5645-4000-8000-0000000000

run_example inert_rover_fixture "$fixture"
run_example run_saved_rover \
    "$project" "${prefix}14" "${prefix}16" "${prefix}15" "${prefix}29" "${prefix}28" \
    --replay examples/mechasim-electrical/motor-recording.json "${prefix}70" val_motor \
    --limits 12 3 0.25 > "$scratch/motion.json"
run_example validate_saved_rover \
    "$project" "${prefix}02" "${prefix}03" 0.002 > "$scratch/validation.json"
run_example export_inert_rover \
    "$project" "$scratch/inert-rover.glb" "${prefix}02" \
    --wheel "${prefix}03" --wheel "${prefix}04"
python3 - "$scratch" <<'PY'
from pathlib import Path
import json
import struct
import sys

directory = Path(sys.argv[1])
motion = json.loads((directory / "motion.json").read_text())
validation = json.loads((directory / "validation.json").read_text())
glb = (directory / "inert-rover.glb").read_bytes()

def require(condition, message):
    if not condition:
        raise SystemExit(f"Saved inert rover smoke failed: {message}")

require(motion["schema"] == "mechalab.saved-rover-bench.v1", "unexpected trace schema")
require(motion["electrical_source"]["mode"] == "constant_final_voltage_from_pinned_mechasim_electrical_recording",
        "the run did not use the electrical recording")
require(len(motion["samples"]) == 20 and motion["samples"][-1]["step"] == 240,
        "the run did not complete the fixed fixture duration")
require(motion["samples"][-1]["chassis_project_x_m"] - motion["samples"][0]["chassis_project_x_m"] > 0.02,
        "recorded voltage did not move the simulated rover")
limits = motion["simulation_limits"]
checks = {entry["quantity"]: entry for entry in limits["checks"]}
require(limits["checked_steps"] == 240 and limits["status"] == "exceeded",
        "the independent demo current limit should be exceeded at a solver tick")
require(checks["terminal_voltage_v"]["status"] == "within_limit" and
        checks["shaft_torque_nm"]["status"] == "within_limit",
        "demo voltage or shaft torque unexpectedly exceeded its declared limit")
current = checks["winding_current_a"]
require(current["status"] == "exceeded" and current["peak_magnitude"] > 3 and
        1 <= current["first_exceeded_step"] <= current["peak_step"] <= 240,
        "the all-step current check did not report the peak and first exceedance")
require(validation["manifest_sha256"] == motion["manifest_sha256"], "project versions disagree")
require(validation["selected_visual_clearance"]["exact_interference_evaluated"] is False,
        "conservative bounds were mistakenly labeled as an exact interference test")
require(validation["findings"], "the engineering report is empty")
require(len(glb) >= 20 and struct.unpack_from("<4sII", glb) == (b"glTF", 2, len(glb)),
        "invalid GLB envelope")
json_size, json_type = struct.unpack_from("<I4s", glb, 12)
require(json_type == b"JSON" and 20 + json_size < len(glb), "missing the GLB JSON or binary payload")
model = json.loads(glb[20:20 + json_size])
nodes = model["nodes"]
roots = model["scenes"][model["scene"]]["nodes"]
require(len(nodes) == 3 and len(roots) == 1, "expected a chassis and two wheel nodes")
root = nodes[roots[0]]
wheels = [nodes[index] for index in root["children"]]
prefix = "4d4c524f-5645-4000-8000-0000000000"
require(root["extras"]["mechaLabComponentId"] == prefix + "02" and
        {node["extras"]["mechaLabComponentId"] for node in wheels} == {prefix + "03", prefix + "04"},
        "authored chassis or wheel UUIDs were not preserved")
require(len(wheels) == 2 and wheels[0]["mesh"] == wheels[1]["mesh"],
        "wheel occurrences did not keep their shared mesh")
require(len(model["buffers"]) == 1 and "uri" not in model["buffers"][0],
        "the inert preview must be self-contained")
print("Saved inert rover smoke passed: electrical replay, powered motion, limit diagnostics, validation, GLB.")
PY
