# Saved-rover simulation limit checks

The saved-rover example can check caller-supplied terminal-voltage, winding-current,
and output-shaft-torque limits. In the [saved-rover workflow](FIRST_RELEASE_ROVER.md),
append the following to the `run_saved_rover` command, after its existing arguments:

```sh
--limits 12 3 0.25
```

Values are positive absolute magnitudes in V, A, and N·m, respectively. They are
review thresholds for the simulation, not commands. They do not change the
motor model's settings, clip its results or stop the run. Values exactly at a
limit count as within the limit. The report checks each fixed solver step, not
only the displayed samples. For each quantity it records the signed value
at the peak magnitude, the step of that peak, and the first step exceeding the
limit, if any. A run with no supplied limits reports `not_evaluated`. A valid
run with an exceedance still returns its report; consumers must inspect its
`simulation_limits.status`, not treat exit status as a safety result.

The release smoke uses a deliberately low 3 A test threshold and expects the
recorded-voltage case to exceed it. These demonstration values are not component
ratings or a hardware safety or compliance decision. In particular, the checker
does not measure between solver steps, winding temperature, controller input
current, or physical rover performance.
