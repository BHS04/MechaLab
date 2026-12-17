# ADR-0015 — Sparse and partitioned sketch constraint solving

**Status:** In progress; deterministic dependency partitioning and test-only partitioned iteration primitives implemented; production integration and full parity validation pending.

## Context

The current planar sketch solver uses central finite differences, a dense Jacobian, dense normal equations, and a pivoted dense linear solve. Configurable parameter/equation limits bound resource use, but a small independent sketch entity can still contribute to a global dense system. This is wasteful for ordinary sketches containing several disconnected profiles and becomes a scalability ceiling as sketches grow.

The solver is a CPU-first engineering service. It must remain deterministic, bounded, preview-only until accepted through the revision-checked document command path, and usable without a GPU or external numerical service.

## Decision

Evolve the solver in incremental, measurable stages:

### Progress

- **Stage 1 — dependency graph: implemented.** `mecha-application::partition_sketch_constraints` builds deterministic connected components for every current `SketchConstraintKind`. It preserves source ordering, includes unconstrained singleton entities, and rejects duplicate entity IDs or missing references. Unit tests cover disconnected groups, mixed single-/pair-entity constraints, and missing references.
- **Stage 1.5 — parameter layout: implemented.** The solver maps each deterministic dependency component to exact parameter-vector indices and source constraint indices, including unconstrained singleton entities and interleaved geometry blocks. Duplicate entity and constraint identities fail closed.
- **Stage 2a — component-local evaluation primitives: implemented, not yet active.** Local residual evaluation selects source constraint indices while retaining the complete candidate sketch for reference resolution. Local finite differences perturb only component parameter columns.
- **Stage 2b — component-local linear systems: implemented as primitives, not yet active.** Each component builds its own local Jacobian, `JᵀJ`, `Jᵀr`, and objective without allocating a global dense Jacobian or normal matrix. The local Jacobian is retained in the component system for rank analysis and later diagnostics. Empty-constraint singleton components retain correctly sized zero systems. Regression coverage compares local Jacobian rows/columns and normal/gradient blocks with the dense reference.
- **Stage 2c — component rank thresholding: implemented as a primitive, not yet active.** Retained component Jacobians share one absolute threshold derived from the maximum absolute entry across all components, preserving the dense solver’s global rank policy. Aggregate component rank is checked against the dense Jacobian in regression coverage.
- **Stage 2d — damped component steps and parameter scatter: implemented as primitives, not yet active.** Each local normal system applies the same diagonal damping policy as the dense solver and solves independently. A guarded scatter operation maps local deltas back to source parameter indices, rejecting overlaps, invalid indices, shape mismatches, and non-finite values. A regression compares local steps with the dense reference on disconnected components.
- **Stage 2e — component proposal assembly: implemented as a primitive, not yet active.** A shared-damping helper now solves every local system and scatters the resulting deltas as one candidate proposal. If any local system is singular, the entire proposal is rejected so the caller can retry with increased global damping, preserving the dense solver's retry semantics. Regression coverage compares the assembled candidate with the dense reference step.
- **Production boundary:** stages 1.5–2e remain test-only implementation primitives. They are compiled under `cfg(test)` until the partitioned iteration and diagnostics are integrated into the production solver. This avoids shipping unused internal APIs or suppressing dead-code diagnostics prematurely. The dense solver remains the only production numerical path.
- **Stage 2f — candidate objective parity: covered by test-only regression.** After assembling a partitioned proposal, the test applies it to a complete candidate sketch, reevaluates the full dense residual vector, and verifies that the sum of independently reevaluated component objectives matches the dense global objective. This explicitly avoids treating pre-step local linearization objectives as candidate acceptance scores. The active solver still uses the dense path.
- **Stage 2f — global iteration decision: implemented as a test-only helper, not yet active.** One partitioned iteration builds all component systems with one shared damping value, assembles one candidate, evaluates the complete candidate residual vector through the dense evaluator, and applies the dense solver's strict global objective comparison. Accepted and rejected proposals update damping with the same `×0.3` / `×10` policy; a singular local solve rejects the whole proposal and requests a shared-damping retry. A step below the dense solver's relative step threshold is marked stagnated. Regression coverage checks an improving constrained component, global objective equivalence, residual identity/order, relative step-stagnation, and a multi-iteration comparison against the dense reference for three disconnected components spanning horizontal line and circle-radius constraints, heterogeneous parameter widths, and reversed constraint/entity ordering; the regression also compares aggregate rank, remaining DOF, redundancy, satisfaction counts, and scaled residual diagnostics against the dense reference. The production solver remains dense.
- **Still pending:** direct objective-rejection regression, production integration, aggregate diagnostics in the public result, end-to-end parity tests across supported constraint kinds, resource accounting, and performance benchmarks. Positive diagonal damping makes each finite positive-semidefinite normal system positive definite in exact arithmetic; a genuinely singular local solve is therefore a defensive failure path rather than an expected outcome for valid finite inputs. A regression confirms that even a zero-rank local system is regularized by positive damping. Keep whole-proposal rejection/retry handling as a defensive guard, but do not claim that ordinary rank deficiency exercises it.

1. **Dependency graph:** derive entity-to-constraint connectivity from each supported constraint kind. Isolated entities and disconnected constraint groups must remain separate. Unknown or future constraint kinds must fail closed into a conservative connected group rather than be incorrectly split.
2. **Component partitioning:** solve independent connected components independently, using stable entity/constraint ordering. Preserve stable IDs and original sketch ordering when assembling the candidate.
3. **Local systems:** assemble each component's residual and Jacobian only for parameters it actually touches. Do not allocate a global dense matrix for independent components.
4. **Rank and diagnostics:** compute rank and redundant-equation counts per component, then aggregate them. Preserve residual identity (constraint ID, component index, unit). A rank deficiency is not automatically a conflict: distinguish redundant equations from unsatisfied/inconsistent residuals.
5. **Resource budgets:** enforce global and per-component limits before allocating matrices. Bound intermediate allocations and return the existing typed resource-limit error when a configured budget is exceeded.
6. **Sparse backend only after evidence:** benchmark the partitioned dense implementation first. Introduce a sparse matrix dependency only if measured representative workloads justify its maintenance and memory cost. Keep the public solver API independent of the numerical backend.

## Global rank-threshold parity

The dense reference solver derives one absolute pivot threshold from the maximum
absolute entry in the complete scaled Jacobian. A component-local implementation
must compute that global maximum before aggregating component ranks, then apply
the same absolute threshold to every component. Deriving a separate relative
threshold per component is not equivalent when disconnected components have
different numerical scales; it can change reported rank, remaining degrees of
freedom, and redundant-equation counts. A private threshold-based rank primitive
and a regression test now capture this requirement. Component-local solving
must preserve this behavior or prove equivalent diagnostic parity.

## Numerical and behavioral invariants

- SI units and the existing residual scaling/tolerance policy remain authoritative.
- The source sketch is immutable during preview.
- The candidate is accepted only through the normal revision-checked application command; undo/redo semantics do not change.
- Results must be deterministic for identical input and settings, independent of hash-map iteration order.
- Singular, underconstrained, redundant, inconsistent, stagnated, and resource-limited states must not be collapsed into one generic failure.
- CPU-only operation is the baseline. GPU acceleration is neither required nor assumed.
- Existing result fields and serialized project schemas must not change merely to introduce an internal solver optimization.

## Validation plan

Add tests for:
- component parameter-index layouts preserve source order for interleaved and unconstrained entities;
- duplicate entity identities are rejected before local index construction;
- two disconnected constrained components solved independently;
- candidate objective parity: sum of component residual objectives equals the complete dense objective after applying the candidate;
- global acceptance/rejection uses the complete candidate objective, including cases where one component improves while another worsens;
- partitioned iteration preserves the dense solver's strict objective comparison, shared damping update, singular retry, and step-stagnation behavior;
- multi-iteration partitioned-loop parity against the dense reference for multiple disconnected components with mixed horizontal and radius constraints, including aggregate diagnostic parity;
- a singular component proposal rejects the whole iteration and retries with shared global damping;
- a constrained component beside an unconstrained entity;
- duplicate equations inside one component;
- an inconsistent component beside a solvable component;
- deterministic results across repeated runs;
- per-component and aggregate resource limits;
- preservation of entity order, IDs, and source immutability;
- stale preview rejection and undo after an accepted solve.

Benchmark representative small, medium, and large sketches on the documented low-end reference machine. Record wall time, peak memory, parameter/equation counts, and component-size distribution. Do not claim a scalability improvement without before/after measurements.

## Rollout

Keep the existing dense implementation as a reference path while the partitioned path is validated. Switch the default only after parity tests cover all currently supported constraint kinds and benchmark evidence shows a real benefit. A future sparse backend must remain optional and must not increase the minimum hardware requirement.
