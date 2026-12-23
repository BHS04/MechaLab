#!/usr/bin/env python3
"""Reproduce the CPU benchmark on the saved rotated-slot gap fixture."""
import argparse
import copy
import json
import pathlib
import subprocess

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("binary", type=pathlib.Path)
    p.add_argument("gap_fixture", type=pathlib.Path)
    p.add_argument("output", type=pathlib.Path)
    a = p.parse_args()
    exe, base, out = (x.resolve() for x in (a.binary, a.gap_fixture, a.output))
    # Require the authored saved fixture and timeline; never modify them.
    template = json.loads((base / "position-timeline.json").read_text())
    settings = json.loads((base / "settings.json").read_text())
    assert template["joint_names"] == ["Fixed guide mount", "Vertical slide"]
    assert template["source_sha256"] == settings["source_sha256"]
    out.mkdir()
    sensor = {
        "version": 1, "source_sha256": settings["source_sha256"],
        "imu": {"body_index": 2, "offset_from_com_body_m": [0, 0, 0],
                "sensor_to_body_xyzw": [0, 0, 0, 1]},
        "encoders": [{"kind": "linear", "joint_index": 2, "metres_per_count": 0.0001}],
    }
    (out / "sensors.json").write_text(json.dumps(sensor))
    # The two validation families were used to diagnose the initial model's
    # extrapolation failure. The two final test families were held out.
    cases = [
        ("train-forward", "train", [0,120,360,480], [0,-.04,-.10,-.10]),
        ("train-return", "train", [0,160,320,480], [0,-.08,-.02,-.02]),
        ("train-short", "train", [0,90,300,480], [0,-.025,-.06,-.04]),
        ("train-hold", "train", [0,70,360,480], [0,-.07,-.07,-.01]),
        ("validation-reversal", "validation", [0,130,270,480], [0,-.065,-.015,-.095]),
        ("validation-timing", "validation", [0,210,310,480], [0,-.092,-.045,-.045]),
        ("test-new-sweep", "test", [0,115,300,480], [0,-.053,-.087,-.035]),
        ("test-new-pause", "test", [0,230,345,480], [0,-.094,-.094,-.018]),
    ]
    episodes = []
    for name, split, ticks, targets in cases:
        timeline = copy.deepcopy(template)
        for frame, tick, target in zip(timeline["frames"], ticks, targets):
            frame["tick"] = tick
            frame["targets"][1]["target"] = target
        path = out / f"{name}.json"
        path.write_text(json.dumps(timeline))
        episodes.append({"id": name, "family": name, "split": split,
                         "settings": str(base / "settings.json"), "timeline": path.name})
    (out / "plan.json").write_text(json.dumps({
        "version": 1, "project": str(base / "assembly.json"), "sensors": "sensors.json",
        "episodes": episodes,
    }))
    subprocess.run([str(exe), "--training-batch", str(out / "plan.json"), str(out / "dataset")], check=True)
    for report in ("report.json", "report-repeat.json"):
        subprocess.run([str(exe), "--training-baseline", str(out / "dataset"), "2", str(out / report)], check=True)
    if (out / "report.json").read_bytes() != (out / "report-repeat.json").read_bytes():
        raise SystemExit("Deterministic model report mismatch.")
    report = json.loads((out / "report.json").read_text())
    test = report["test"]["moving"]
    print(json.dumps(test, indent=2))
    if not test["guarded_rmse_m"] < min(test["carry_last_rmse_m"], test["constant_velocity_rmse_m"]):
        raise SystemExit("Held-out moving benchmark did not beat both simple baselines.")
if __name__ == "__main__":
    main()
