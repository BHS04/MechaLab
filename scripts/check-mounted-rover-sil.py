#!/usr/bin/env python3
"""Bind the inert PCB-placement report to the two saved-project SIL traces."""

import argparse
import hashlib
import json
from pathlib import Path


def require(condition, message):
    if not condition:
        raise SystemExit(f"Mounted rover SIL check failed: {message}")


def json_file(path):
    return json.loads(path.read_bytes())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for name in ("base_project", "mounted_project", "placement", "base_sil", "mounted_sil"):
        cli.add_argument(name, type=Path)
    args = cli.parse_args()

    base_sha, mounted_sha = digest(args.base_project), digest(args.mounted_project)
    placement, base, mounted = map(json_file, (args.placement, args.base_sil, args.mounted_sil))
    require(placement["schema"] == "mechalab.inert-pcb-mount.v1", "unexpected placement schema")
    require(base_sha != mounted_sha and placement["base_project_manifest_sha256"] == base_sha
            and placement["mounted_project_manifest_sha256"] == mounted_sha,
            "placement report does not describe these two distinct saved manifests")

    pcb = placement["pcb"]
    clearance = placement["clearance"]
    require(pcb["verified_native_importer"] == "mecha-occt-xcaf", "expected the native substrate")
    require(pcb["component_id"] in clearance["selected_components"], "clearance pair excludes the board")
    require(clearance["status"] == "lower_bound_establishes_minimum"
            and clearance["exact_interference_evaluated"] is False,
            "expected only conservative clearance evidence")
    require(0.019 <= clearance["world_aabb_separation_m"] <= 0.021,
            "unexpected authored board/chassis gap")

    for report in (base, mounted):
        require(report["schemaVersion"] == 1, "unexpected live SIL schema")
        require(report["mechanicalFixture"]["type"] == "explicit-saved-axles",
                "SIL host did not use the explicit saved binding")
        require(report["deterministicForwardReplay"] is True, "SIL was not repeatable")
        require(report["forward"] and report["reverse"] and report["frozenForwardBaseline"],
                "one or more SIL traces are empty")
        require(report["forward"][-1]["chassisTravelM"] > 0.025
                and report["reverse"][-1]["chassisTravelM"] < -0.025,
                "simulated travel did not follow the selected polarity")
    require(base == mounted, "adding the visual-only board unexpectedly changed the SIL report")

    print(json.dumps({
        "schema": "mechalab.inert-pcb-mounted-sil.v1",
        "base_project_manifest_sha256": base_sha,
        "mounted_project_manifest_sha256": mounted_sha,
        "pcb_component_id": pcb["component_id"],
        "pcb_mesh_sha256": pcb["verified_mesh_sha256"],
        "world_aabb_separation_m": clearance["world_aabb_separation_m"],
        "mechasim_revision": mounted["source"]["revision"],
        "forward_travel_m": mounted["forward"][-1]["chassisTravelM"],
        "reverse_travel_m": mounted["reverse"][-1]["chassisTravelM"],
        "visual_mount_preserves_same_build_sil": True,
        "scope": "PCB substrate visualization and passive SIL on the same saved project; no wired PCB, physical controls, real motor circuit, exact collision or hardware test",
    }, indent=2))


if __name__ == "__main__":
    main()
