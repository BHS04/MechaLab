#!/usr/bin/env python3
"""Fit a small one-step winding-current predictor to native simulation data."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import sys

MAX_BYTES = 8_000_000
FEATURES = ["bias", "current_a", "rear_speed_rad_s", "voltage_v"]


def real(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("expected a finite number")
    return float(value)


def state(value):
    if not isinstance(value, dict):
        raise ValueError("missing observation")
    for field in ("current_a", "rear_speed_rad_s", "chassis_x_m"):
        real(value.get(field))
    contacts = value.get("wheel_contacts")
    if not isinstance(contacts, list) or len(contacts) != 2 or any(type(c) is not bool for c in contacts):
        raise ValueError("invalid wheel contact state")
    return value


def episodes(path):
    with path.open("rb") as fp:
        raw = fp.read(MAX_BYTES + 1)
    if len(raw) > MAX_BYTES or not raw.endswith(b"\n"):
        raise ValueError("input exceeds the dataset budget or has an incomplete final record")
    source = iter(json.loads(line) for line in raw.splitlines())

    def expect(kind):
        row = next(source, None)
        if not isinstance(row, dict) or row.get("type") != kind:
            raise ValueError(f"expected {kind} record")
        return row

    header = expect("header")
    count, steps = header.get("episode_count"), header.get("samples_per_episode")
    if (header.get("schema") != "mechalab.motor-episodes.v1"
            or not isinstance(header.get("project_sha256"), str)
            or not re.fullmatch(r"[0-9a-f]{64}", header["project_sha256"])
            or not math.isclose(real(header.get("step_s")), 1 / 240, rel_tol=1e-12)
            or type(count) is not int or not 2 <= count <= 64
            or type(steps) is not int or not 1 <= steps <= 1200):
        raise ValueError("invalid motor dataset header")
    split = {"train": [], "test": []}
    ids, profiles = set(), set()
    initial = None
    for _ in range(count):
        ep = expect("episode")
        key, label = ep.get("episode"), ep.get("split")
        schedule, interval = ep.get("voltage_profile_v"), ep.get("steps_per_segment")
        if (not isinstance(key, str) or not key or key in ids or label not in ("train", "test")
                or type(interval) is not int or interval <= 0 or not isinstance(schedule, list)
                or len(schedule) * interval != steps):
            raise ValueError("invalid or repeated episode")
        schedule = tuple(map(real, schedule))
        if schedule in profiles or any(abs(v) > 12 for v in schedule):
            raise ValueError("duplicate voltage profile or simulation rails exceeded")
        profiles.add(schedule)
        ids.add(key)
        previous = state(ep.get("state"))
        if initial is None:
            initial = previous
        if previous != initial or previous["wheel_contacts"] != [True, True]:
            raise ValueError("episodes did not start from the same settled state")
        samples = []
        for step in range(steps):
            row = expect("transition")
            voltage = real(row.get("voltage_v"))
            current, target = state(row.get("obs")), state(row.get("next"))
            if (row.get("episode") != key or type(row.get("step")) is not int or row["step"] != step
                    or voltage != schedule[step // interval] or current != previous):
                raise ValueError("episode is out of order or does not match its command/observation")
            samples.append(([1.0, current["current_a"], current["rear_speed_rad_s"], voltage],
                            target["current_a"]))
            previous = target
        split[label].append(samples)
    end = expect("complete")
    sentinel = object()
    if end.get("rows") != count * steps or next(source, sentinel) is not sentinel or not all(split.values()):
        raise ValueError("dataset is incomplete or lacks a held-out split")
    return hashlib.sha256(raw).hexdigest(), header, split


def fit(rows):
    # Four fixed features: normal equations with scaled columns and pivoting.
    size = len(FEATURES)
    scales = [max(abs(x[i]) for x, _ in rows) for i in range(size)]
    if any(s <= 0 for s in scales):
        raise ValueError("training dataset does not excite all required inputs")
    design = [([v / scale for v, scale in zip(x, scales)], y) for x, y in rows]
    matrix = [
        [math.fsum(x[i] * x[j] for x, _ in design) for j in range(size)]
        + [math.fsum(x[i] * y for x, y in design)]
        for i in range(size)
    ]
    for i in range(size):
        pivot = max(range(i, size), key=lambda j: abs(matrix[j][i]))
        matrix[i], matrix[pivot] = matrix[pivot], matrix[i]
        div = matrix[i][i]
        if abs(div) < 1e-12:
            raise ValueError("training inputs are linearly dependent")
        matrix[i] = [value / div for value in matrix[i]]
        for j in range(size):
            if i != j:
                offset = matrix[j][i]
                matrix[j] = [a - offset * b for a, b in zip(matrix[j], matrix[i])]
    return [matrix[i][-1] / scales[i] for i in range(size)]


def predict(coefs, obs):
    return math.fsum(c * x for c, x in zip(coefs, obs))


def evaluate(coefs, grouped):
    model, baseline, rollout = [], [], []
    for episode in grouped:
        rolled = episode[0][0][1]
        for obs, target in episode:
            model.append(abs(predict(coefs, obs) - target))
            baseline.append(abs(obs[1] - target))
            # Feed back predicted current only. Shaft speed remains measured
            # from the same simulation, so this is not a full plant rollout.
            rolled = predict(coefs, [obs[0], rolled, obs[2], obs[3]])
            rollout.append(abs(rolled - target))
    return {
        "one_step_mae_a": math.fsum(model) / len(model),
        "one_step_peak_error_a": max(model),
        "persistence_mae_a": math.fsum(baseline) / len(baseline),
        "current_rollout_with_observed_speed_mae_a": math.fsum(rollout) / len(rollout),
    }


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("dataset", type=Path)
    cli.add_argument("--out", type=Path, help="write a new JSON model; do not overwrite")
    args = cli.parse_args()
    try:
        digest, header, split = episodes(args.dataset)
        coeffs = fit([row for ep in split["train"] for row in ep])
        result = {
            "schema": "mechalab.motor-current-linear.v1",
            "source": "simulation only; not a physical controller",
            "features": FEATURES,
            "coefficients": coeffs,
            "dataset_sha256": digest,
            "source_project_sha256": header["project_sha256"],
            "train_episodes": len(split["train"]),
            "test_episodes": len(split["test"]),
            "test": evaluate(coeffs, split["test"]),
        }
        serialized = json.dumps(result, indent=2, allow_nan=False)
        if args.out is not None:
            with args.out.open("x", encoding="utf-8") as fp:
                fp.write(serialized + "\n")
        print(serialized)
    except (OSError, ValueError, OverflowError) as error:
        print(f"Pilot failed: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
