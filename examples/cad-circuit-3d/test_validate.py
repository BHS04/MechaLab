import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import validate


class CircuitTests(unittest.TestCase):
    def setUp(self):
        self.c, _ = validate.read_circuit(Path(__file__).with_name("circuit.json"))

    def test_held_speed_uses_the_analytic_rl_solution(self):
        c = self.c
        resistance = c["driver_series_ohm"] + c["winding_ohm"]
        speed = 12.0
        current, torque, emf, volts = validate.motor_tick(c, 0.0, speed, c["source_v"])
        expected = (c["source_v"] - c["motor_constant_si"] * speed) / resistance
        expected *= 1 - math.exp(-resistance * validate.DT / c["winding_h"])
        self.assertAlmostEqual(current, expected)
        self.assertAlmostEqual(torque, c["motor_constant_si"] * current - c["shaft_drag_nm_per_rad_s"] * speed)
        self.assertAlmostEqual(volts + c["driver_series_ohm"] * current, c["source_v"])
        self.assertAlmostEqual(emf, c["motor_constant_si"] * speed)

    def test_reversing_voltage_state_and_speed_reverses_signs(self):
        p = validate.motor_tick(self.c, .2, 12, self.c["source_v"])
        n = validate.motor_tick(self.c, -.2, -12, -self.c["source_v"])
        self.assertEqual(p, tuple(-v for v in n))

    def test_rejects_nonfinite_circuit_and_unknown_cad_before_executing(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "bad.json"
            path.write_text(json.dumps(dict(self.c, source_v=float("nan"))))
            with self.assertRaisesRegex(ValueError, "source_v"):
                validate.read_circuit(path)
            path.write_text("{}")
            with self.assertRaisesRegex(ValueError, "pinned"):
                validate.read_cad(path)


if __name__ == "__main__":
    unittest.main()
