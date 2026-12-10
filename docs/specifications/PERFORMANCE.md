# Low-End Performance Requirements

## 1. Target profile

Initial design target:
- Approximately 4 GB system RAM.
- Integrated GPU.
- 2–4 CPU cores or equivalent low-power processor.
- Linux as the first validation platform.
- No assumption of a discrete GPU or constant network access.

A specific reference machine must be recorded in benchmark results before performance claims are made.

## 2. Product behavior under resource constraints

- Keep the editor usable when no simulation is loaded.
- Load geometry, textures, plugins, and domain solvers lazily.
- Use a bounded memory cache.
- Use simplified collision geometry rather than CAD tessellation for every physical body.
- Separate UI rendering from solver execution.
- Apply backpressure to telemetry and event queues.
- Allow low, standard, and higher-fidelity modes.
- Pause or throttle background work when the user is editing.
- Avoid one thread per plugin/model unless measurements justify it.

## 3. Provisional budget goals

These are targets for measurement, not guarantees:
- Idle desktop shell: aim for a few hundred MB or less.
- Simple imported assembly: remain comfortably below 1 GB where possible.
- Starter rover simulation: keep total MechaLab process memory within a measured budget that leaves room for the OS and other required tools.
- Avoid loading OCCT and other optional engines until their capabilities are requested.

The exact budgets must be revised using measurements on the named reference machine. Do not trade correctness for a benchmark number.

## 4. Frame and simulation behavior

Rendering and simulation are separate clocks.

Track:
- Frame-time p50/p95/p99.
- Simulation-step p50/p95/p99.
- Simulation-time / wall-clock-time ratio.
- CPU and GPU use.
- Peak resident memory.
- Asset import time.
- Cache hit rate.
- Telemetry queue depth.

A 60 FPS average is insufficient if p99 frame time shows repeated freezes.

## 5. Benchmark fixtures

Maintain small, repeatable fixtures:
1. Empty desktop.
2. 20–50 component assembly.
3. 100 rigid-body stress fixture for physics profiling, not a minimum guarantee.
4. Representative STEP assembly with recorded triangle/solid counts.
5. Starter rover with motor models and telemetry.
6. PCB plus enclosure collision/clearance scene.

The exact test sizes must reflect the available reference machine and must be labeled as test fixtures, not universal product limits.

## 6. Optimization order

1. Profile the actual bottleneck.
2. Reduce unnecessary geometry and collision complexity.
3. Bound caches and queues.
4. Avoid unnecessary cloning/serialization.
5. Use incremental document invalidation.
6. Use parallelism only when it improves measured performance and does not break reproducibility.
7. Consider lower-level optimization only after profiling.

## 7. Acceptance

A performance change is accepted only when:
- The same benchmark fixture is used before and after.
- Hardware, OS, build mode, and settings are recorded.
- Memory and latency distributions are reported.
- Numerical behavior and test results remain valid.
