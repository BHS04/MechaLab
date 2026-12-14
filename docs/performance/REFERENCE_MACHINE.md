# Reference Machine and Performance Baseline

**Status:** Not measured yet. Do not treat target values as verified results.

## Reference machine

| Field | Value |
|---|---|
| Device / model | TBD |
| CPU | TBD |
| Logical cores | TBD |
| RAM | TBD |
| GPU | TBD |
| Graphics driver | TBD |
| Distribution / kernel | TBD |
| Desktop environment / display server | TBD |
| Storage | TBD |
| Rust version | TBD |
| Build profile | TBD |
| Date measured | TBD |

## Baseline measurements

| Scenario | Peak RSS | Frame p50 | Frame p95 | Frame p99 | Notes |
|---|---:|---:|---:|---:|---|
| Empty desktop shell | TBD | TBD | TBD | TBD | Not measured |
| Empty project open | TBD | TBD | TBD | TBD | Not measured |
| 20-component document | TBD | TBD | TBD | TBD | Not measured |

## Measurement procedure

For the CPU viewport microbenchmark, run:

```bash
cargo test --release -p mechalab-desktop --bin mechalab cpu_preview_reference_benchmark -- --ignored --nocapture
```

The test prints CPU model, RAM, distribution, kernel, session type (where available), logical thread count, build mode, estimated mesh/BVH payload, and warmed median/P95 timings for BVH construction, CPU geometry-build/sort/egui-mesh preparation, and BVH picking at each CPU quality. It also compares shared-transform cache construction with independent hierarchy walks for eight shared ancestors and 256 leaf occurrences. The measured windows use 21 samples after warm-up. It is a microbenchmark of CPU viewport stages, not an end-to-end UI frame or a full-process memory baseline. Record the GPU/driver and full application RSS separately.

1. Use a clean release or debug build and record which one.
2. Record OS, CPU, RAM, GPU, driver, and display server.
3. Start from a fresh application process.
4. Measure idle after a consistent warm-up interval.
5. Open the same fixture project and repeat the measurement.
6. Record peak resident memory and frame-time distributions, not only averages.
7. Repeat at least three times and report the range or median.
8. Attach raw output or scripts to the performance issue/PR.

No 4 GB RAM compatibility claim should be made until the reference machine has 4 GB RAM and the application has been measured under the intended workload.
