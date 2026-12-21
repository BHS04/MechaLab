#!/usr/bin/env python3
"""Measure the headless saved-rover workflow; this is not a desktop benchmark."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parent.parent
TARGETS = ("inert_rover_fixture", "run_saved_rover", "validate_saved_rover", "export_inert_rover")


def read_field(path, name):
    try:
        for line in Path(path).read_text().splitlines():
            key, _, value = line.partition(":")
            if key.strip() == name:
                return value.strip()
    except OSError:
        pass
    return None


def read_optional(path):
    try:
        return Path(path).read_text().strip()
    except OSError:
        return None


def command_text(*args):
    return subprocess.check_output(args, cwd=ROOT, text=True).strip()


def sha256(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def stage(name, args):
    manifest = json.loads(Path(os.environ["MECHALAB_PROFILE_MANIFEST"]).read_text())
    output = Path(os.environ["MECHALAB_PROFILE_DIRECTORY"])
    binary = manifest["executables"][name]
    before_ns = time.monotonic_ns()
    # Flush before waiting so stage subprocess output goes to the smoke
    # runner's existing redirect (especially the JSON-producing commands).
    with subprocess.Popen([binary, *args], cwd=ROOT) as child:
        _, status, usage = os.wait4(child.pid, 0)
        child.returncode = os.waitstatus_to_exitcode(status)
    elapsed_s = (time.monotonic_ns() - before_ns) / 1_000_000_000
    receipt = {
        "stage": name,
        "elapsed_s": elapsed_s,
        "user_cpu_s": usage.ru_utime,
        "system_cpu_s": usage.ru_stime,
        "child_peak_rss_kib": usage.ru_maxrss,
        "exit_code": child.returncode,
    }
    (output / f"{name}.json").write_text(json.dumps(receipt, indent=2) + "\n")
    return child.returncode if child.returncode >= 0 else 128 - child.returncode


def build_examples(profile):
    command = [
        "cargo", "build", "--locked", "--profile", profile, "-p", "mecha-application",
        "--features", "rover-bench", "--message-format=json-render-diagnostics",
    ]
    # This repository intentionally does not commit Cargo.lock. Permit Cargo to
    # resolve one on a fresh checkout; record the resulting exact lock digest.
    if not (ROOT / "Cargo.lock").is_file():
        command.remove("--locked")
    for target in TARGETS:
        command += ["--example", target]
    executables = {}
    with subprocess.Popen(command, cwd=ROOT, text=True, stdout=subprocess.PIPE) as build:
        for line in build.stdout:
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                continue
            if record["reason"] == "compiler-message":
                rendered = record["message"].get("rendered")
                if rendered:
                    print(rendered, file=sys.stderr, end="")
            elif record["reason"] == "compiler-artifact" and record.get("executable"):
                target = record["target"]
                if "example" in target["kind"] and target["name"] in TARGETS:
                    executables[target["name"]] = str(Path(record["executable"]).resolve())
        if build.wait():
            raise SystemExit("Example build failed; no profile was recorded.")
    if set(executables) != set(TARGETS):
        raise SystemExit("Cargo did not report all expected example executables.")
    return executables


def source_snapshot():
    revision = command_text("git", "rev-parse", "HEAD")
    patch = subprocess.check_output(
        ["git", "diff", "--no-ext-diff", "--binary", revision, "--"], cwd=ROOT)
    return {
        "revision": revision,
        "tracked_tree_clean": not bool(patch),
        "tracked_changes_sha256": hashlib.sha256(patch).hexdigest(),
    }


def require_same_source(expected, phase):
    if source_snapshot() != expected:
        raise SystemExit(f"Tracked source changed {phase}; no profile was recorded.")


def main():
    if sys.platform != "linux":
        raise SystemExit("This harness uses Linux wait4 peak-RSS units (KiB).")
    if len(sys.argv) >= 3 and sys.argv[1] == "--stage":
        return stage(sys.argv[2], sys.argv[3:])
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="new output directory")
    parser.add_argument("--profile", choices=("release", "dev"), default="release")
    parser.add_argument("--fixture-label", choices=("cloud", "reference", "other"), default="other")
    args = parser.parse_args()
    output = args.output.resolve()
    source = source_snapshot()
    if args.fixture_label == "reference" and not source["tracked_tree_clean"]:
        raise SystemExit("Use a clean tracked checkout for a reference profile.")
    output.mkdir()  # Refuse to replace an earlier report.
    manifest = output / "build.json"
    toolchain = command_text("rustc", "--version")
    executables = build_examples(args.profile)
    require_same_source(source, "during the build")
    lock = sha256(ROOT / "Cargo.lock")
    manifest.write_text(json.dumps({
        **source,
        "profile": args.profile,
        "rustc": toolchain,
        "cargo_profile_overrides_present": any(key.startswith("CARGO_PROFILE_") for key in os.environ),
        "executables": executables,
        "cargo_lock_sha256": lock,
    }, indent=2) + "\n")
    evidence = output / "evidence"
    env = dict(os.environ,
               MECHALAB_SMOKE_OUTPUT=str(evidence),
               MECHALAB_SMOKE_RUNNER=str(Path(__file__).resolve()),
               MECHALAB_PROFILE_DIRECTORY=str(output),
               MECHALAB_PROFILE_MANIFEST=str(manifest))
    subprocess.run(["bash", str(ROOT / "scripts/smoke-inert-rover.sh")], cwd=ROOT, env=env, check=True)
    require_same_source(source, "during the measured workflow")
    if sha256(ROOT / "Cargo.lock") != lock or command_text("rustc", "--version") != toolchain:
        raise SystemExit("Cargo.lock or rustc changed during the run; no profile was recorded.")
    report = {
        "schema": "mechalab.headless-rover-profile.v1",
        "fixture_label": args.fixture_label,
        "machine": {
            "system": platform.system(),
            "kernel": platform.release(),
            "architecture": platform.machine(),
            "logical_cpus_visible": os.cpu_count(),
            "linux_cgroup_memory_max": read_optional("/sys/fs/cgroup/memory.max"),
            "linux_cgroup_cpu_max": read_optional("/sys/fs/cgroup/cpu.max"),
            "cpu_model": read_field("/proc/cpuinfo", "model name"),
            "mem_total_kib": int((read_field("/proc/meminfo", "MemTotal") or "0").split()[0]) or None,
        },
        "build": {k: v for k, v in json.loads(manifest.read_text()).items() if k != "executables"},
        "input_recording_sha256": sha256(ROOT / "examples/mechasim-electrical/motor-recording.json"),
        "manifest_sha256": sha256(evidence / "rover/inert-rover.json"),
        "glb_sha256": sha256(evidence / "inert-rover.glb"),
        "stages": [json.loads((output / f"{name}.json").read_text()) for name in TARGETS],
        "limitations": [
            "headless CLI stages only; not interactive viewport, GPU, or application-wide RSS",
            "each process peak is measured independently; do not sum these as concurrent memory",
            "single run, no warm/cold statistics or 4 GB compatibility guarantee",
        ],
    }
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"Wrote headless profile: {output / 'report.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
