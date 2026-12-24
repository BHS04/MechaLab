#!/usr/bin/env python3
"""Freeze an evaluated model, predict from origin-only rows, score separately."""
import argparse
import csv
import hashlib
import json
import math
import os
import pathlib
import subprocess


def run(exe, args, cwd, ok=True):
    # No training directory or executable lookup needed by the prediction command.
    p = subprocess.run([str(exe), *map(str, args)], cwd=cwd,
                       env={"PATH": "/no-external-programs"}, capture_output=True, text=True)
    if ok:
        assert p.returncode == 0, p.stdout + p.stderr
    else:
        assert p.returncode != 0, f"Unexpected success: {args}"
    return p


def write_csv(path, header, rows):
    with path.open("x", newline="") as f:
        w = csv.DictWriter(f, header, lineterminator="\n", extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)


def sha(text):
    return hashlib.sha256(text.encode()).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("binary", type=pathlib.Path)
    p.add_argument("batch", type=pathlib.Path)
    p.add_argument("output", type=pathlib.Path)
    p.add_argument("target", type=int)
    p.add_argument("horizon", type=int, choices=(1,6,24))
    p.add_argument("--mode", choices=("linear","rotary","coupled"), required=True)
    p.add_argument("--companion", type=int)
    a = p.parse_args()
    exe, batch, out = (v.resolve() for v in (a.binary, a.batch, a.output))
    out.mkdir()
    report = out / "fit.json"
    if a.mode == "coupled":
        assert a.companion is not None
        cmd = ["--training-coupled-forecast", batch, a.target, a.companion, a.horizon, report]
    elif a.mode == "rotary":
        cmd = ["--training-rotary-forecast", batch, a.target, a.horizon, report]
    elif a.horizon == 1:
        cmd = ["--training-baseline", batch, a.target, report]
    else:
        cmd = ["--training-forecast", batch, a.target, a.horizon, report]
    run(exe, cmd, out)
    fit = json.loads(report.read_text())
    manifest = json.loads((batch / "manifest.json").read_text())
    isolated = out / "replay"
    isolated.mkdir()
    model = isolated / "model.json"
    run(exe, ["--training-freeze", report, model], out)
    model_bytes = model.read_bytes()
    frames = 0
    tested_cases = 0
    max_score_difference = 0.
    first_origin = None
    for entry in manifest["episodes"]:
        if entry["split"] != "test" or entry["outcome"] != "complete":
            continue
        with (batch / entry["output"]).open() as f:
            reader = csv.DictReader(f)
            original_header = reader.fieldnames
            rows = list(reader)
        header = [k for k in original_header if not k.startswith("next_")]
        origin = isolated / (entry["id"] + "-origin.csv")
        run(exe, ["--training-origin-trace", batch / entry["output"], origin], isolated)
        with origin.open() as f:
            trace_reader = csv.DictReader(f)
            assert trace_reader.fieldnames == header
            assert list(trace_reader) == [{k:r[k] for k in header} for r in rows]
        prediction = isolated / (entry["id"] + "-prediction.csv")
        run(exe, ["--training-predict", model.name, origin.name, prediction.name], isolated)
        lines = prediction.read_text().splitlines(keepends=True)
        assert len(lines) == len(rows)  # one warmup row; all remaining origins
        evaluated = next(e for e in fit["per_episode"] if e["id"] == entry["id"])
        n = evaluated["metrics"]["all"]["samples"]
        assert sha("".join(lines[1:n+1])) == evaluated["prediction_rows_sha256"], "In-memory prediction digest differs"
        # A fresh process sees a truncated prefix, with no labels even for the final row.
        prefix = isolated / (entry["id"] + "-prefix.csv")
        prefix_predictions = isolated / (entry["id"] + "-prefix-prediction.csv")
        write_csv(prefix, header, rows[:32])
        run(exe, ["--training-predict", model.name, prefix.name, prefix_predictions.name], isolated)
        assert prefix_predictions.read_bytes() == "".join(lines[:32]).encode()
        repeat = isolated / (entry["id"] + "-repeat.csv")
        run(exe, ["--training-predict", model.name, origin.name, repeat.name], isolated)
        assert repeat.read_bytes() == prediction.read_bytes()
        # The scoring stage (not the predictor) accesses future labels.
        col = f"obs_encoder_{a.target:02}_position"
        next_col = "next_" + col
        diff = (lambda x,y: x-y) if a.mode == "linear" else (lambda x,y: (x-y+math.pi)%math.tau-math.pi)
        errors = []
        fallbacks = 0
        by_tick = {int(r["tick"]):r for r in rows}
        for row in csv.DictReader(lines[:n+1]):
            t, endpoint = int(row["origin_tick"]), int(row["endpoint_tick"])
            assert endpoint == t + a.horizon
            q = float(by_tick[t][col])
            qn = float(by_tick[endpoint-1][next_col])
            d = diff(qn, q)
            if abs(d) > 1e-12:
                errors.append(diff(float(row["guarded_delta"]), d)**2)
                fallbacks += row["fallback_reason"] != "none"
        measured = evaluated["metrics"]["moving"]
        assert len(errors) == measured["samples"] and fallbacks == measured["fallback_samples"]
        if errors:
            rmse = math.sqrt(sum(errors)/len(errors))
            score_diff = abs(rmse - measured["guarded_rmse_" + fit["position_unit"]])
            assert score_diff < 2e-9
            max_score_difference = max(max_score_difference, score_diff)
        frames += len(lines)-1
        tested_cases += 1
        if first_origin is None:
            first_origin = header, rows[:32]
    assert first_origin and tested_cases > 0 and model.read_bytes() == model_bytes
    header, rows = first_origin
    invalid = isolated / "invalid-output.csv"

    def reject_trace(name, change=None, fields=header):
        modified = [dict(row) for row in rows]
        if change:
            change(modified)
        path = isolated / f"{name}.csv"
        write_csv(path, fields, modified)
        run(exe, ["--training-predict", model.name, path.name, invalid.name], isolated, ok=False)
        assert not invalid.exists()

    reject_trace("different-cad", lambda r: [x.update(meta_source_sha256="a"*64) for x in r])
    reject_trace("different-mount", lambda r: [x.update(meta_imu_com_offset_body_x_m="0.001") for x in r])
    reject_trace("gap", lambda r: r.pop(2))
    reject_trace("wrong-clock", lambda r: r[2].update(time_s="0.25"))
    reject_trace("future-label-column", fields=header + ["next_tick"])
    reject_trace("missing-history", lambda r: r.__delitem__(slice(1,None)))
    envelope = json.loads(model.read_text())
    damaged = isolated / "damaged.json"
    envelope["payload_json"] += " "
    damaged.write_text(json.dumps(envelope))
    run(exe, ["--training-predict", damaged.name, origin.name, invalid.name], isolated, ok=False)
    assert not invalid.exists()
    # Even a recomputed checksum cannot make an invalid feature contract valid.
    payload = json.loads(json.loads(model.read_text())["payload_json"])
    payload["features"][0], payload["features"][1] = payload["features"][1],payload["features"][0]
    envelope["payload_json"] = json.dumps(payload, separators=(",",":"))
    envelope["payload_sha256"] = sha(envelope["payload_json"])
    malformed = isolated / "wrong-feature-order.json"
    malformed.write_text(json.dumps(envelope))
    run(exe, ["--training-predict", malformed.name, origin.name, invalid.name], isolated, ok=False)
    assert not invalid.exists()
    altered = json.loads(report.read_text())
    altered["model"]["weights"][0] += 1.0
    forged_report = out / "inconsistent-report.json"
    forged_report.write_text(json.dumps(altered))
    invalid_model = out / "invalid-model.json"
    run(exe, ["--training-freeze", forged_report, invalid_model], out, ok=False)
    assert not invalid_model.exists()
    # Existing files must never be overwritten.
    run(exe, ["--training-freeze", report, model], out, ok=False)
    assert model.read_bytes() == model_bytes
    print(f"Verified {tested_cases} held-out episodes, {frames} origin-only predictions, max re-score difference {max_score_difference:.3g} {fit['position_unit']}")


if __name__ == "__main__":
    main()
