# MechaLab motor-response learning pilot

Generate labeled transitions from the saved inert rover on the bundled native
Rapier 3D engine and fit a small linear predictor in Python. This is an
offline learning example, **not** a robot controller or an Altronics
co-simulation. No ROS, GPU, MuJoCo, model downloads or device connection are
required.

```sh
set -e
work=$(mktemp -d)
cargo run -p mecha-application --example inert_rover_fixture -- "$work/rover"
cargo run -p mecha-application --features physics-3d --example motor_episodes -- \
  "$work/rover/inert-rover.json" > "$work/episodes.jsonl"
python3 examples/motor-learning/fit.py "$work/episodes.jsonl" --out "$work/current-model.json"
```

## What gets recorded

- Each episode starts a fresh simulation using the verified CAD fixture and
  settles at zero input for one second. The generator checks that the
  settled state is identical across resets.
- Each row contains the actual pre-step observation, signed simulated voltage,
  and next observation at 240 Hz. Recorded signals include winding current,
  instantaneous shaft speed, fore-aft position, and both wheel contacts.
  The observation and action precede the next-state label by one tick.
- Twelve voltage profiles train the predictor and four complete, distinct
  profiles are held out. Never shuffle adjacent ticks across train and test.
  The reader rejects incomplete episodes, duplicate profiles, mismatched
  input schedules, and discontinuities.
- The fit predicts next winding current from current, shaft speed and
  voltage. It reports held-out error against an unchanged-current baseline,
  plus a current-only rollout using **observed** shaft speed. That rollout
  does not predict mechanical state or close the loop around the solver.
- The data and JSON model include the saved project's digest. The model is a
  deliberately simple test of the timing and split, not a replacement for
  the known circuit equations. Expect a very small error: both train and
  test use the same synthetic winding parameters. New physical motors,
  electronics, conditions, and actual Altronics circuits require separate
  data, bindings, and evaluation.

For a determinism check, generate the JSONL twice from the same project and
compare bytes. Parser and fitter tests:

```sh
python3 -m unittest discover -s examples/motor-learning -p 'test_*.py'
```

### Motion validity follow-up

The zero-input episode is retained as a diagnostic, not discarded. In the
verified inert fixture, the chassis traveled about 0.10 m fore-aft during the
1.5-second zero-voltage window. A repeatable starting state and a good
current fit do not prove the mechanical model is at rest. Resolve the
zero-input motion in the contact/assembly model before using these runs to
train a navigation or movement controller.
