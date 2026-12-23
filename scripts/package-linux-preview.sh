#!/usr/bin/env bash
# Build and qualify a standalone Linux preview without GitHub Actions.
set -euo pipefail
usage() { echo "usage: bash scripts/package-linux-preview.sh [--headless-local] NEW_OUTPUT_DIRECTORY" >&2; exit 2; }
local_only=0
if [[ ${1:-} == --headless-local ]]; then
    local_only=1
    shift
fi
[[ $# == 1 ]] || usage
[[ $(uname -s) == Linux && $(uname -m) == x86_64 ]] || { echo "Linux x86-64 required" >&2; exit 1; }
out=$(realpath -m -- "$1")
cd "$(dirname "$0")/.."
for tool in cargo rustc git python3 readelf strip sha256sum tar xz timeout; do
    command -v "$tool" >/dev/null || { echo "Missing build tool: $tool" >&2; exit 1; }
done
if (( ! local_only )); then
    command -v xvfb-run >/dev/null || { echo "Desktop qualification requires xvfb-run; use --headless-local only for a local diagnostic." >&2; exit 1; }
    command -v xauth >/dev/null || { echo "Desktop qualification requires xauth" >&2; exit 1; }
fi
# A lock file is generated once, then all build commands use that exact
# dependency resolution. Preserve the lock alongside the preview.
dirty=$(git status --porcelain --untracked-files=normal -- . ':!Cargo.lock')
if (( ! local_only )) && [[ -n "$dirty" ]]; then
    echo "A release-qualification build needs a clean source checkout." >&2
    exit 1
fi
mkdir -- "$out"  # Never overwrite an existing output directory.
stage="$out/stage"
mkdir -- "$stage"
export CARGO_PROFILE_DEV_DEBUG=0 CARGO_INCREMENTAL=0
jobs=${MECHALAB_BUILD_JOBS:-2}
[[ "$jobs" =~ ^[1-9][0-9]*$ ]] || { echo "Invalid MECHALAB_BUILD_JOBS" >&2; exit 1; }
features=truck-boolean,rover-bench
if [[ ! -f Cargo.lock ]]; then
    cargo generate-lockfile
fi
cargo build --locked -p mechalab-desktop --features "$features" -j "$jobs"
target=$(cargo metadata --locked --no-deps --format-version 1 | python3 -c 'import json,sys; print(json.load(sys.stdin)["target_directory"])')
# The build target is native Linux; cross-target configurations are not a
# supported packaging path.
install -m 0755 "$target/debug/mechalab" "$stage/mechalab"
strip --strip-unneeded "$stage/mechalab"
# Optional ROS interoperability tools, built from the same pinned sources.
cargo build --locked -p mecha-application --features physics-3d \
    --example native_sim_stream --example native_body_meshes -j "$jobs"
mkdir "$stage/ros2"
for tool in native_sim_stream native_body_meshes; do
    install -m 0755 "$target/debug/examples/$tool" "$stage/ros2/$tool"
    strip --strip-unneeded "$stage/ros2/$tool"
done
cp examples/ros2-native/{bridge.py,visuals.py,saved_body_view.rviz,PACKAGE-README.md} "$stage/ros2/"
# All executable components must meet the same glibc baseline.
glibc=$(readelf --version-info "$stage/mechalab" "$stage/ros2/native_sim_stream" "$stage/ros2/native_body_meshes" | grep -oE 'GLIBC_[0-9]+([.][0-9]+)+' | sort -Vu | tail -n 1)
[[ -n "$glibc" ]]
printf '%s\n' "$glibc" > "$stage/GLIBC_REQUIRED.txt"
if (( ! local_only )); then
    printf '%s\n' "$glibc" GLIBC_2.39 | sort -V --check=quiet || {
        echo "Requires $glibc; Ubuntu 24.04 baseline is GLIBC_2.39" >&2
        exit 1
    }
fi

mkdir "$stage/examples"
cargo run --locked -p mecha-application --features physics-3d --example four_bar_fixture -j "$jobs" -- "$stage/examples/four-bar"
cargo run --locked -p mecha-application --features physics-3d --example rotated_slot_fixture -j "$jobs" -- "$stage/examples/rotated-slot"
cargo metadata --locked --format-version 1 --filter-platform x86_64-unknown-linux-gnu \
    --features mechalab-desktop/truck-boolean,mechalab-desktop/rover-bench \
    | python3 scripts/collect-rust-notices.py "$stage/third-party-notices"
cp Cargo.lock "$stage/Cargo.lock"
git rev-parse HEAD > "$stage/SOURCE_COMMIT.txt"
rustc --version > "$stage/RUST_VERSION.txt"
printf '%s\n' "$features" > "$stage/BUILD_FEATURES.txt"
printf '%s\n' "${dirty:-clean}" > "$stage/SOURCE_STATUS.txt"
if (( local_only )); then
    label=LOCAL_HEADLESS_ONLY
else
    label=LINUX_PREVIEW_QUALIFIED
fi
cat > "$stage/START-HERE.txt" <<README
MechaLab pre-release preview — $label
Bundled native dynamics; no ROS, MuJoCo, Python, or Rust required by the core.
Settings lists optional ROS 2 Jazzy and KiCad packages. The optional ros2/
bridge requires Python and ROS for live publication; see ros2/PACKAGE-README.md.
A graphical Linux session and normal system graphics libraries are required.
Actual executable glibc symbol requirement: $glibc.
Run ./mechalab. Open examples/four-bar/planar-four-bar.json or
examples/rotated-slot/gap/assembly.json, then use Assembly Physics.
Keep CAD asset folders beside their manifest. Simulation settings are separate.
For a headless solver check: ./mechalab --check-native-physics
LOCAL_HEADLESS_ONLY does not establish Ubuntu 24.04 or graphical compatibility.
Neither qualification is a certification of manufacturing or physical accuracy.
README
# Test what will be distributed, not the build tree. Hash every packaged
# file before the archive, then verify it after extraction and after tests.
(
    cd "$stage"
    find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS
)
archive="$out/mechalab-linux-preview.tar.xz"
if (( local_only )); then archive="$out/mechalab-local-headless.tar.xz"; fi
XZ_OPT="-T2 -3" tar -cJf "$archive.incomplete" -C "$stage" .
extracted="$out/extracted"
mkdir "$extracted"
tar -xJf "$archive.incomplete" -C "$extracted"
(
    cd "$extracted"
    sha256sum --check --quiet SHA256SUMS
    env -i PATH=/no-external-programs ./mechalab --check-native-physics | tee "$out/native-physics-check.txt"
    grep -Eq '^MECHALAB_NATIVE_PHYSICS result=ok travel_m=' "$out/native-physics-check.txt"
    env -i PATH=/no-external-programs ./mechalab --check-native-four-bar examples/four-bar/planar-four-bar.json | tee "$out/native-four-bar-check.txt"
    grep -Eq '^MECHALAB_SAVED_FOUR_BAR result=ok max_pin_error_m=' "$out/native-four-bar-check.txt"
    env -i PATH=/no-external-programs ./ros2/native_sim_stream --fast --body-poses \
        examples/four-bar/planar-four-bar.json \
        | PYTHONDONTWRITEBYTECODE=1 python3 ros2/bridge.py --check --publish-tf \
        | tee "$out/ros2-stream-check.txt"
    grep -Fxq 'Validated 100 native physics samples.' "$out/ros2-stream-check.txt"
    env -i PATH=/no-external-programs ./ros2/native_body_meshes \
        examples/four-bar/planar-four-bar.json "$out/ros2-visual-check"
    if (( ! local_only )); then
        mkdir -m 700 "$out/runtime"
        XDG_RUNTIME_DIR="$out/runtime" LIBGL_ALWAYS_SOFTWARE=1 WGPU_BACKEND=vulkan \
            timeout 45s xvfb-run -a -s '-screen 0 1280x800x24 -nolisten tcp' \
            ./mechalab --smoke-open-wgpu examples/rotated-slot/gap/assembly.json \
            2>&1 | tee "$out/desktop-wgpu-check.txt"
        grep -Eq '^MECHALAB_SMOKE result=ok renderer=wgpu .*submitted_mesh_assets=[1-9][0-9]* capture=[1-9][0-9]*x[1-9][0-9]*$' "$out/desktop-wgpu-check.txt"
    fi
    sha256sum --check --quiet SHA256SUMS
)
# Do not expose a final archive name until every required qualification passed.
mv -- "$archive.incomplete" "$archive"
sha256sum "$archive" > "$out/ARCHIVE_SHA256.txt"
printf '%s\n' "$label" > "$out/QUALIFICATION.txt"
echo "MECHALAB_PACKAGE result=ok qualification=$label glibc=$glibc archive=$archive"
