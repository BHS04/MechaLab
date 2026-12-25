#!/usr/bin/env bash
# Local smoke test. No ROS, hardware, packages, or private CAD.
set -euo pipefail
if [[ $# != 1 ]]; then
    echo "Usage: $0 DIRECTORY_CONTAINING_RUST_EXAMPLE_BINARIES" >&2
    exit 2
fi
bin=$(realpath "$1")
root=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"$bin/rotary_training_fixture" "$tmp/fixture" --urdf-mixed
"$bin/export_kinematic_urdf" "$tmp/fixture/assembly.json" "$tmp/model.urdf" 1 2 3 .1
"$bin/native_sim_stream" --fast --body-poses --urdf-joints --exercise "$tmp/fixture/assembly.json" > "$tmp/trace.ndjson"
python3 "$root/scripts/verify_kinematic_urdf.py" "$tmp/fixture/assembly.json" "$tmp/model.urdf"
python3 "$root/examples/ros2-native/bridge.py" --check --pose-tolerances .001 .03 --urdf "$tmp/model.urdf" < "$tmp/trace.ndjson"
# Numerical solver compliance: fixture-specific, not a general CAD tolerance.
python3 "$root/scripts/verify_urdf_motion.py" "$tmp/model.urdf" "$tmp/trace.ndjson" --require-motion --position-limit-m .001 --angle-limit-rad .03
# Deliberate wrong direction on each reversed axis must fail nonzero comparison.
python3 - "$tmp" <<'PY2'
from pathlib import Path
import re
import sys
d = Path(sys.argv[1])
xml = (d / "model.urdf").read_text()
matches = list(re.finditer(r'axis xyz="0 0 -1"', xml))
assert len(matches) == 2
for i, match in enumerate(matches):
    (d / f"wrong-{i}.urdf").write_text(xml[:match.start()] + 'axis xyz="0 0 1"' + xml[match.end():])
PY2
for wrong in "$tmp"/wrong-*.urdf; do
    if python3 "$root/scripts/verify_urdf_motion.py" "$wrong" "$tmp/trace.ndjson" --require-motion --position-limit-m .001 --angle-limit-rad .03 > "$tmp/wrong.log" 2>&1; then
        echo "Wrong axis unexpectedly passed" >&2; exit 1
    fi
    # A complete replay must also fail before attempting to import ROS.
    if python3 "$root/examples/ros2-native/bridge.py" --replay --pose-tolerances .001 .03 --urdf "$wrong" < "$tmp/trace.ndjson" > "$tmp/bridge-wrong.log" 2>&1; then
        echo "Bridge accepted wrong axis" >&2; exit 1
    fi
    grep -q "URDF pose mismatch" "$tmp/bridge-wrong.log"
    cat "$tmp/wrong.log"
    grep -q "Measured poses exceed URDF FK comparison tolerances" "$tmp/wrong.log"
done
echo "Both wrong-axis traces rejected."
# Reformat only the generated fixture's manifest. CAD is still
# readable, but the previous export must no longer match its exact revision.
printf '\n' >> "$tmp/fixture/assembly.json"
"$bin/native_sim_stream" --fast --urdf-joints "$tmp/fixture/assembly.json" > "$tmp/stale.ndjson"
if python3 "$root/examples/ros2-native/bridge.py" --check --urdf "$tmp/model.urdf" < "$tmp/stale.ndjson" > "$tmp/stale.log" 2>&1; then
    echo "Stale export unexpectedly passed" >&2; exit 1
fi
grep -q "same saved revision" "$tmp/stale.log"
echo "Stale revision rejected."
