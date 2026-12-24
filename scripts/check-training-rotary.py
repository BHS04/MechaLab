#!/usr/bin/env python3
"""Train and evaluate direct circular endpoint forecasts on a saved bench hinge."""
import argparse
import csv
import json
import pathlib
import subprocess
import math


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("binary", type=pathlib.Path)
    p.add_argument("fixture", type=pathlib.Path)
    p.add_argument("output", type=pathlib.Path)
    a = p.parse_args()
    exe, base, out = (v.resolve() for v in (a.binary, a.fixture, a.output))
    settings = json.loads((base / "settings.json").read_text())
    out.mkdir()
    (out / "sensors.json").write_text(json.dumps({
        "version": 1, "source_sha256": settings["source_sha256"],
        "imu": {"body_index": 2, "offset_from_com_body_m": [0, 0, 0],
                "sensor_to_body_xyzw": [0, 0, 0, 1]},
        "encoders": [{"kind": "rotary", "joint_index": 1, "counts_per_turn": 4096}],
    }))
    cases = [
        ("train-sweep", "train", [0,120,360,480], [0, .8, -.7, -.7]),
        ("train-return", "train", [0,160,320,480], [0,-.9,.3,.6]),
        ("train-short", "train", [0,90,300,480], [0,.45,-.35,.4]),
        ("train-hold", "train", [0,70,360,480], [0,-.6,-.6,.6]),
        ("validation-turn", "validation", [0,130,270,480], [0,.65,-.2,.9]),
        ("test-cross", "test", [0,140,295,480], [0,-.55,.7,-.25]),
        ("test-pause", "test", [0,100,290,480], [0,.52,.52,-.7]),
        ("test-return", "test", [0,185,380,480], [0,-.85,.4,-.3]),
    ]
    episodes = []
    for name, split, ticks, targets in cases:
        timeline = {"version": 1, "source_sha256": settings["source_sha256"],
                    "joint_names": ["Bench hinge"], "frames": []}
        for tick, target in zip(ticks, targets):
            timeline["frames"].append({"tick": tick, "targets": [
                {"target": target, "stiffness": 10.0, "damping": 0.25, "max_effort": 2.0}
            ]})
        path = out / f"{name}.json"
        path.write_text(json.dumps(timeline))
        episodes.append({"id": name, "family": name, "split": split,
                         "settings": str(base / "settings.json"), "timeline": path.name})
    (out / "plan.json").write_text(json.dumps({
        "version": 1, "project": str(base / "assembly.json"),
        "sensors": "sensors.json", "episodes": episodes,
    }))
    subprocess.run([str(exe), "--training-batch", str(out / "plan.json"), str(out / "dataset")], check=True)
    # Require actual wrap-crossing samples in held-out native traces, rather
    # than merely assuming the authored drive crosses zero.
    wraps = [0, 0]
    for path in sorted((out / "dataset").glob("test-*.csv")):
        with path.open() as f:
            for row in csv.DictReader(f):
                raw = float(row["next_obs_encoder_01_position"]) - float(row["obs_encoder_01_position"])
                if raw > math.pi:
                    wraps[0] += 1
                elif raw < -math.pi:
                    wraps[1] += 1
    assert min(wraps) > 0, f"No bidirectional wrap crossings: {wraps}"
    print("Held-out wrapped negative and positive crossings:", wraps)
    for h in (1, 6, 24):
        reports = [out / f"rotary-{h}.json", out / f"rotary-{h}-repeat.json"]
        for report in reports:
            subprocess.run([str(exe), "--training-rotary-forecast", str(out / "dataset"), "1",
                            str(h), str(report)], check=True)
        assert reports[0].read_bytes() == reports[1].read_bytes()
        report = json.loads(reports[0].read_text())
        assert report["position_unit"] == "rad"
        assert report["test"]["all"]["samples"] == 3 * (479 - h)
        assert report["test"]["moving"]["samples"] > 0
        assert "model_rmse_m" not in report["test"]["moving"]
        print(json.dumps({"horizon_ticks": h, "validation": report["validation"],
                          "test": report["test"], "per_family": report["per_family"]}, indent=2))


if __name__ == "__main__":
    main()
