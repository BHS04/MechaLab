#!/usr/bin/env python3
"""Compare independent and cross-joint forecasts on a saved coupled 2R bench."""
import argparse
import csv
import json
import math
import pathlib
import subprocess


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
        "imu": {"body_index": 3, "offset_from_com_body_m": [0, 0, 0],
                "sensor_to_body_xyzw": [0, 0, 0, 1]},
        "encoders": [{"kind": "rotary", "joint_index": j, "counts_per_turn": 4096}
                     for j in (1, 2)],
    }))
    # Test A/B share identical proximal commands but intentionally distinct
    # distal commands. Their family stays entirely on the held-out side.
    cases = [
        ("train-a", "train-a", "train", [0,120,360,480], [0,.7,-.6,.4], [0,-.6,.7,-.4]),
        ("train-b", "train-b", "train", [0,160,320,480], [0,-.8,.3,.6], [0,.6,.2,-.5]),
        ("train-c", "train-c", "train", [0,90,300,480], [0,.45,-.35,.4], [0,.7,-.5,.2]),
        ("train-d", "train-d", "train", [0,70,360,480], [0,-.6,-.6,.6], [0,-.7,.6,.6]),
        ("train-e", "train-e", "train", [0,110,240,480], [0,.4,.7,-.7], [0,.2,-.8,.5]),
        ("train-f", "train-f", "train", [0,140,280,480], [0,.2,-.8,.5], [0,-.8,.4,-.6]),
        ("validation", "validation", "validation", [0,130,270,480], [0,.65,-.2,.7], [0,-.4,.55,-.65]),
        ("test-a", "test-contrast", "test", [0,140,295,480], [0,-.55,.7,-.25], [0,-.5,.55,-.4]),
        ("test-b", "test-contrast", "test", [0,140,295,480], [0,-.55,.7,-.25], [0,.5,-.55,.4]),
        ("test-return", "test-return", "test", [0,185,380,480], [0,-.75,.4,-.3], [0,.6,-.4,.3]),
    ]
    episodes = []
    for name, family, split, ticks, proximal, distal in cases:
        timeline = {"version": 1, "source_sha256": settings["source_sha256"],
                    "joint_names": ["Bench hinge", "Distal hinge"], "frames": []}
        for tick, q1, q2 in zip(ticks, proximal, distal):
            timeline["frames"].append({"tick": tick, "targets": [
                {"target": q, "stiffness": k, "damping": d, "max_effort": 2.0}
                for q, k, d in [(q1, 3.0, 0.10), (q2, 3.0, 0.10)]
            ]})
        path = out / f"{name}.json"
        path.write_text(json.dumps(timeline))
        episodes.append({"id": name, "family": family, "split": split,
                         "settings": str(base / "settings.json"), "timeline": path.name})
    (out / "plan.json").write_text(json.dumps({
        "version": 1, "project": str(base / "assembly.json"),
        "sensors": "sensors.json", "episodes": episodes,
    }))
    dataset = out / "dataset"
    subprocess.run([str(exe), "--training-batch", str(out / "plan.json"), str(dataset)], check=True)

    def rows(name):
        with (dataset / f"{name}.csv").open() as f:
            return list(csv.DictReader(f))

    # Establish actual mechanical coupling rather than assume it from geometry.
    left, right = rows("test-a"), rows("test-b")
    assert len(left) == len(right) == 479
    assert all(a["tick"] == b["tick"] and all(
        a[k] == b[k] for k in a if k.startswith("action_position_joint_01_")
    ) for a, b in zip(left, right))
    assert any(a["action_position_joint_02_target_rad"] !=
               b["action_position_joint_02_target_rad"] for a, b in zip(left, right))
    gap = max(abs((float(a["obs_encoder_01_position"]) -
                   float(b["obs_encoder_01_position"]) + math.pi) % math.tau - math.pi)
              for a, b in zip(left, right))
    assert gap > 2 * math.tau / 4096, "Physical cross-effect not established"
    print(f"Same proximal commands; changed distal commands: proximal response diverges {math.degrees(gap):.3f} degrees")
    summary = []
    for target, companion in ((1, 2), (2, 1)):
        for h in (6, 24):
            own = out / f"own-{target}-{h}.json"
            cross = out / f"cross-{target}-{h}.json"
            repeat = out / f"cross-{target}-{h}-repeat.json"
            subprocess.run([str(exe), "--training-rotary-forecast", str(dataset), str(target),
                            str(h), str(own)], check=True)
            for path in (cross, repeat):
                subprocess.run([str(exe), "--training-coupled-forecast", str(dataset),
                                str(target), str(companion), str(h), str(path)], check=True)
            assert cross.read_bytes() == repeat.read_bytes()
            o, c = [json.loads(path.read_text()) for path in (own, cross)]
            assert o["manifest_sha256"] == c["manifest_sha256"]
            assert o["features"] == c["features"][:13] and len(c["features"]) == 20
            for split in ("training", "validation", "test"):
                for section in ("all", "moving", "stationary"):
                    for key in ("samples", "carry_last_rmse_rad", "constant_velocity_rmse_rad"):
                        assert o[split][section][key] == c[split][section][key]
            assert c["test"]["all"]["samples"] == 3 * (479 - h)
            assert c["test"]["moving"]["samples"] > 0
            summary.append({"target":target, "companion":companion, "horizon":h,
                            "independent":o["test"], "coupled":c["test"],
                            "independent_families":o["per_family"], "coupled_families":c["per_family"],
                            "independent_validation":o["validation"], "coupled_validation":c["validation"]})
    # Invalid selections must fail without writing a report.
    invalid = out / "invalid.json"
    for a, b in [(1, 1), (1, 3), (0, 2)]:
        result = subprocess.run([str(exe), "--training-coupled-forecast", str(dataset),
                                str(a), str(b), "6", str(invalid)], capture_output=True)
        assert result.returncode and not invalid.exists()
    (out / "comparison.json").write_text(json.dumps({"cross_effect_deg":math.degrees(gap),
                                                     "comparisons":summary}, indent=2))
    for item in summary:
        print("Target", item["target"], "horizon", item["horizon"],
              "own / coupled / velocity (degrees):",
              *[round(math.degrees(v), 4) for v in (
                  item["independent"]["moving"]["guarded_rmse_rad"],
                  item["coupled"]["moving"]["guarded_rmse_rad"],
                  item["coupled"]["moving"]["constant_velocity_rmse_rad"])],
              "fallback", item["coupled"]["moving"]["fallback_samples"])


if __name__ == "__main__":
    main()
