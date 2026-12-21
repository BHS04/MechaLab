#!/usr/bin/env bash
# Exercise the same inert saved fixture through generation, replay, validation and export.
set -euo pipefail

cd "$(dirname "$0")/.."
scratch="$(mktemp -d)"
trap 'rm -rf -- "$scratch"' EXIT
fixture="$scratch/rover"
project="$fixture/inert-rover.json"
prefix=4d4c524f-5645-4000-8000-0000000000

cargo run --quiet -p mecha-application --example inert_rover_fixture -- "$fixture"
cargo run --quiet -p mecha-application --features rover-bench --example run_saved_rover -- \
    "$project" "${prefix}14" "${prefix}16" "${prefix}15" "${prefix}29" "${prefix}28" \
    --replay examples/mechasim-electrical/motor-recording.json "${prefix}70" val_motor > "$scratch/motion.json"
cargo run --quiet -p mecha-application --example validate_saved_rover -- \
    "$project" "${prefix}02" "${prefix}03" 0.002 > "$scratch/validation.json"
cargo run --quiet -p mecha-application --example export_inert_rover -- \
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

assert motion["schema"] == "mechalab.saved-rover-bench.v1"
assert motion["electrical_source"]["mode"] == "constant_final_voltage_from_pinned_mechasim_electrical_recording"
assert len(motion["samples"]) == 20 and motion["samples"][-1]["step"] == 240
assert motion["samples"][-1]["chassis_project_x_m"] - motion["samples"][0]["chassis_project_x_m"] > 0.02
assert validation["manifest_sha256"] == motion["manifest_sha256"]
assert validation["selected_visual_clearance"]["exact_interference_evaluated"] is False
assert validation["findings"]
assert struct.unpack_from("<4sII", glb) == (b"glTF", 2, len(glb))
print("Saved inert rover smoke passed: electrical replay, powered motion, validation, GLB.")
PY
