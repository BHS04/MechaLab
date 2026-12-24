#!/usr/bin/env python3
"""Qualify native rotary forecasting across fixed-geometry link masses."""
import argparse
import copy
import csv
import hashlib
import json
import math
import pathlib
import subprocess


DISTAL_BODY = "4d43484c-4849-4000-8000-000000000020"
COUNTS = 4096
MASS_FACTORS = {"light": 0.75, "middle": 1.0, "heavy": 1.25}
# Each schedule and all its mass variants are confined to one partition.
SCHEDULES = [
    ("train-sweep", "train", [0,120,360,480], [0,.7,-.6,.4], [0,-.6,.7,-.4]),
    ("train-return", "train", [0,160,320,480], [0,-.8,.3,.6], [0,.6,.2,-.5]),
    ("train-short", "train", [0,90,300,480], [0,.45,-.35,.4], [0,.7,-.5,.2]),
    ("train-hold", "train", [0,70,360,480], [0,-.6,-.6,.6], [0,-.7,.6,.6]),
    ("validation", "validation", [0,130,270,480], [0,.65,-.2,.7], [0,-.4,.55,-.65]),
    ("test-weave", "test", [0,95,230,345,480], [0,.35,-.65,.45,-.2], [0,-.5,.35,-.3,.5]),
    ("test-dwell", "test", [0,145,255,410,480], [0,-.65,-.65,.5,.1], [0,.55,-.25,.45,-.2]),
]


def write(path, data):
    path.write_text(json.dumps(data, indent=2))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build_plan(base, out):
    settings = json.loads((base / "settings.json").read_text())
    source = settings["source_sha256"]
    assert digest(base / "assembly.json") == source
    ids = [b["body_id"] for b in settings["bodies"]]
    assert len(ids) == 3 and ids.count(DISTAL_BODY) == 1, "Expected saved coupled fixture"
    distal = next(b for b in settings["bodies"] if b["body_id"] == DISTAL_BODY)
    nominal = distal["mass_kg"]
    assert isinstance(nominal, (int, float)) and nominal > 0
    masses = {}
    for name, factor in MASS_FACTORS.items():
        variant = copy.deepcopy(settings)
        masses[name] = nominal * factor
        next(b for b in variant["bodies"] if b["body_id"] == DISTAL_BODY)["mass_kg"] = masses[name]
        write(out / f"settings-{name}.json", variant)
    write(out / "sensors.json", {
        "version": 1, "source_sha256": source,
        "imu": {"body_index": 3, "offset_from_com_body_m": [0, 0, 0],
                "sensor_to_body_xyzw": [0, 0, 0, 1]},
        "encoders": [{"kind": "rotary", "joint_index": j, "counts_per_turn": COUNTS}
                     for j in (1, 2)],
    })
    episodes, groups = [], {}
    for family, split, ticks, proximal, distal in SCHEDULES:
        timeline = {"version": 1, "source_sha256": source,
                    "joint_names": ["Bench hinge", "Distal hinge"], "frames": [
            {"tick": t, "targets": [
                {"target": q, "stiffness": 3.0, "damping": 0.1, "max_effort": 2.0}
                for q in (q1, q2)]}
            for t, q1, q2 in zip(ticks, proximal, distal)]}
        write(out / f"{family}.json", timeline)
        for mass in ("light", "heavy", "middle") if split == "test" else ("light", "heavy"):
            name = f"{family}-{mass}"
            groups[name] = mass
            episodes.append({"id": name, "family": family, "split": split,
                             "settings": f"settings-{mass}.json", "timeline": f"{family}.json"})
    write(out / "plan.json", {"version": 1, "project": str(base / "assembly.json"),
                              "sensors": "sensors.json", "episodes": episodes})
    return source, masses, groups


def read_rows(path, mass):
    with path.open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 479
    assert all(row["meta_imu_body_uuid"] == DISTAL_BODY and
               math.isclose(float(row["meta_imu_body_mass_kg"]), mass, abs_tol=1e-12)
               for row in rows), "Mass metadata does not match the configured distal body"
    return rows


def mass_contrast(dataset, masses, groups):
    rows = {key: read_rows(dataset / f"{key}.csv", masses[mass])
            for key, mass in groups.items()}
    result = {}
    for family, split, *_ in SCHEDULES:
        left, right = (rows[f"{family}-{m}"] for m in ("light", "heavy"))
        actions = [k for k in left[0] if k.startswith("action_")]
        assert actions
        assert all(a["tick"] == b["tick"] and all(a[k] == b[k] for k in actions)
                   for a, b in zip(left, right)), "Commands must match for mass-only contrast"
        result[family] = {"split": split, "max_angle_difference_deg": [
            math.degrees(max(abs((float(a[f"obs_encoder_{j:02}_position"]) -
                                  float(b[f"obs_encoder_{j:02}_position"]) + math.pi)
                                 % math.tau - math.pi) for a, b in zip(left, right)))
            for j in (1, 2)]}
    assert max(max(x["max_angle_difference_deg"]) for x in result.values()
               if x["split"] == "test") > 360 / COUNTS, "No measured held-out mass effect"
    return result


def aggregate(episodes):
    """Pool squared errors by window count, not by averaging per-episode RMSE."""
    metrics = [e["metrics"] for e in episodes]
    result = {"episodes": len(episodes),
              "returned_to_origin_windows": sum(m["returned_to_origin_windows"] for m in metrics)}
    for section in ("all", "moving", "stationary"):
        blocks = [m[section] for m in metrics]
        count = sum(b["samples"] for b in blocks)
        result[section] = {"samples": count,
                           "fallback_samples": sum(b["fallback_samples"] for b in blocks)}
        for k in ("model", "guarded", "carry_last", "constant_velocity"):
            key = f"{k}_rmse_rad"
            result[section][key] = (math.sqrt(sum(b["samples"] * b[key]**2
                                                  for b in blocks if b["samples"]) / count)
                                    if count else None)
    return result


def compare(exe, dataset, out, groups):
    summaries = []
    for target, companion in ((1, 2), (2, 1)):
        for h in (6, 24):
            reports = {}
            for kind in ("independent", "coupled"):
                report = out / f"{kind}-{target}-{h}.json"
                cmd = [str(exe), "--training-rotary-forecast" if kind == "independent"
                       else "--training-coupled-forecast", str(dataset), str(target)]
                if kind == "coupled":
                    cmd.append(str(companion))
                subprocess.run(cmd + [str(h), str(report)], check=True)
                reports[kind] = json.loads(report.read_text())
            own, cross = reports["independent"], reports["coupled"]
            assert own["manifest_sha256"] == cross["manifest_sha256"]
            assert own["features"] == cross["features"][:13]
            a, b = own["per_episode"], cross["per_episode"]
            assert len(a) == len(b) == len(groups)
            for x, y in zip(a, b):
                assert (x["id"], x["family"], x["split"]) == (y["id"], y["family"], y["split"])
                for section in ("all", "moving", "stationary"):
                    for key in ("samples", "carry_last_rmse_rad", "constant_velocity_rmse_rad"):
                        assert x["metrics"][section][key] == y["metrics"][section][key]
            by_mass = {}
            for kind, report in reports.items():
                by_mass[kind] = {}
                for mass in MASS_FACTORS:
                    selected = [e for e in report["per_episode"]
                                if e["split"] == "test" and groups[e["id"]] == mass]
                    assert len(selected) == 2
                    pooled = aggregate(selected)
                    assert pooled["all"]["samples"] == 2 * (479 - h)
                    by_mass[kind][mass] = pooled
            summaries.append({"target": target, "companion": companion, "horizon_ticks": h,
                              "test_by_mass": by_mass,
                              "test_by_family": {k: v["per_family"] for k,v in reports.items()},
                              "validation": {k: v["validation"] for k,v in reports.items()},
                              "all_test": {k: v["test"] for k,v in reports.items()}})
    return summaries


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("binary", type=pathlib.Path)
    p.add_argument("fixture", type=pathlib.Path)
    p.add_argument("output", type=pathlib.Path)
    a = p.parse_args()
    exe, base, out = (v.resolve() for v in (a.binary, a.fixture, a.output))
    out.mkdir()
    source, masses, groups = build_plan(base, out)
    dataset = out / "dataset"
    subprocess.run([str(exe), "--training-batch", str(out / "plan.json"), str(dataset)], check=True)
    manifest = json.loads((dataset / "manifest.json").read_text())
    assert manifest["unique_dataset_count"] == 16 and len(manifest["episodes"]) == 16
    assert all(e["outcome"] == "complete" for e in manifest["episodes"])
    for family, *_ in SCHEDULES:
        entries = [e for e in manifest["episodes"] if e["family"] == family]
        assert len({e["split"] for e in entries}) == len({e["timeline_sha256"] for e in entries}) == 1
    contrasts = mass_contrast(dataset, masses, groups)
    summaries = compare(exe, dataset, out, groups)
    assert digest(base / "assembly.json") == source
    write(out / "comparison.json", {
        "source_sha256": source, "distal_body_uuid": DISTAL_BODY, "masses_kg": masses,
        "unseen_interpolation_mass": "middle", "mass_contrast": contrasts,
        "comparisons": summaries,
    })
    for item in summaries:
        for mass in MASS_FACTORS:
            own, cross = (item["test_by_mass"][k][mass]["moving"] for k in ("independent", "coupled"))
            print(f"joint {item['target']}, {item['horizon_ticks']} ticks, {mass}: "
                  f"independent/coupled/velocity deg "
                  f"{math.degrees(own['guarded_rmse_rad']):.4f}/"
                  f"{math.degrees(cross['guarded_rmse_rad']):.4f}/"
                  f"{math.degrees(cross['constant_velocity_rmse_rad']):.4f}; "
                  f"fallback {own['fallback_samples']}/{cross['fallback_samples']}")
    print("Mass-only maximum angle contrasts (deg):", contrasts)


if __name__ == "__main__":
    main()
