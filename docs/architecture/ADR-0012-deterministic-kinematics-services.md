# ADR-0012 — Deterministic Kinematics Services

**Status:** Accepted for the first implemented analysis slice.

## Context

A CAD assembly must provide useful mechanical logic before general-purpose CAD authoring or physics exists. Kinematic mobility and linkage position are geometric engineering operations; they must not depend on a model provider, renderer, or physics engine.

## Decision

Create a standalone mecha-kinematics crate with no desktop, CAD-kernel, physics, model-runtime, or network dependency. Its first stable slice provides:

- Planar and spatial nominal Grübler–Kutzbach mobility estimates.
- Strict input validation for body/joint identity and graph references.
- Ground-connectivity diagnostics.
- A planar four-bar position solver returning both assembly branches, closure residual, and toggle flag.

The mobility result is explicitly named nominal because the topological formula assumes independent constraints. Geometry-dependent constraint rank and general nonlinear loop closure are future capabilities.

## Consequences

- CAD/UI code can call reusable engineering functions rather than implement equations in panels.
- Tests can verify ideal mechanisms without a CAD backend.
- The four-bar solver is a focused proof point for the numerical architecture.
- Physics remains a separate domain; this crate computes geometric configurations, not forces or time integration.
- A future local language model may propose typed operations, but deterministic services remain the source of numerical results.

## Next validation gate

Compare the four-bar solver against analytical fixtures through ordinary and toggle configurations. Before implementing general closed-loop solving, define the supported joint-frame model, constraint residuals, convergence criteria, singularity handling, and reference mechanisms.
