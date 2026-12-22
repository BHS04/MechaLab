import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from fit import episodes, evaluate, fit


def fixture():
    initial = {"current_a": 0.0, "rear_speed_rad_s": 0.0, "chassis_x_m": 0.0,
               "wheel_contacts": [True, True]}
    rows = [{
        "type": "header", "schema": "mechalab.motor-episodes.v1", "project_sha256": "a" * 64,
        "step_s": 1 / 240, "samples_per_episode": 2, "episode_count": 2,
    }]
    for split, volts in (("train", [1, 2]), ("test", [3, 4])):
        rows.append({"type": "episode", "episode": split, "split": split,
                     "voltage_profile_v": volts, "steps_per_segment": 1, "state": initial})
        last = initial
        for i, v in enumerate(volts):
            after = dict(initial, current_a=v / 4)
            rows.append({"type": "transition", "episode": split, "step": i, "voltage_v": v,
                         "obs": last, "next": after})
            last = after
    rows.append({"type": "complete", "rows": 4})
    return rows


class PilotTest(unittest.TestCase):
    def parse(self, rows):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "pilot.jsonl"
            path.write_text("".join(json.dumps(r) + "\n" for r in rows))
            return episodes(path)

    def test_correct_order_and_whole_episode_split(self):
        _, _, split = self.parse(fixture())
        self.assertEqual([len(split[k]) for k in ("train", "test")], [1, 1])
        self.assertEqual([row[0][-1] for row in split["test"][0]], [3.0, 4.0])

    def test_rejects_incomplete_discontinuous_and_leaked_records(self):
        options = [fixture()[:-1], fixture(), fixture()]
        options[1][3]["obs"] = dict(options[1][3]["obs"], current_a=99)
        options[2][4]["voltage_profile_v"] = [1, 2]
        for rows in options:
            with self.assertRaises(ValueError):
                self.parse(rows)

    def test_fits_and_scores_a_known_linear_response(self):
        training = [([1., i, w, v], .2 + .8 * i - .02 * w + .12 * v)
                    for i in [-1., 1.] for w in [-2., 2.] for v in [-3., 3.]]
        result = fit(training)
        for got, target in zip(result, [.2, .8, -.02, .12]):
            self.assertAlmostEqual(got, target, places=12)
        heldout = [[([1., 0.0, 3., .5], .2), ([1., .2, -3., -.5], .36)]]
        scores = evaluate(result, heldout)
        self.assertLess(scores["one_step_mae_a"], 1e-12)
        self.assertLess(scores["current_rollout_with_observed_speed_mae_a"], 1e-12)
        self.assertGreater(scores["persistence_mae_a"], .1)


if __name__ == "__main__":
    unittest.main()
