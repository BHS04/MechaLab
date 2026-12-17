# Engineering Assistance Interface

**Status:** Optional integration contract; no model runtime is bundled.

## 1. Goal

Natural-language interfaces can make CAD and engineering workflows easier to discover. A small local model may be useful for translating a request such as “estimate the mobility of this linkage” into calls to stable engineering services.

The model is not an engineering solver. MechaLab remains fully functional without a model, network connection, external assistant, or MCP client.

## 2. Responsibilities

An independent external client may:

- Explain available commands and diagnostics.
- Translate plain-language intent into a typed proposal.
- Ask the user for missing units, dimensions, references, or assumptions.
- Call deterministic MechaLab query/analysis services.
- Summarize numerical results while preserving assumptions and warnings.

The deterministic application and engineering services must:

- Validate all IDs, units, dimensions, references, and observed document revisions.
- Calculate mobility and positions.
- Reject impossible or unsupported configurations.
- Return structured diagnostics and provenance.
- Require explicit user confirmation before any mutation.

The model must never invent a numerical solution, silently fill missing engineering parameters, bypass command validation, mutate document state directly, or claim certification/safety.

## 3. Typed proposal shape

A future versioned proposal contract should contain:

- operation: a registered operation identifier.
- document_revision: the exact revision observed by the client.
- targets: stable project/body/joint/component UUIDs.
- parameters: typed numeric values and explicit unit identifiers.
- assumptions: user-confirmed assumptions, not hidden model guesses.
- explanation: concise reason for the proposal.
- confidence: optional language-model metadata; never used as engineering validity.
- requires_confirmation: always true for document mutations.

The application should return either a structured validation error or a deterministic result. A model confidence score cannot override a failed validator or solver.

## 4. Low-resource deployment

A small quantized local model may run outside the MechaLab core on a capable machine or separate helper process. It should be optional, lazy-started, memory-bounded, and isolated from document ownership. The first deployment can use an independent MCP-compatible client once MechaLab exposes reviewed application services.

Do not load model weights at desktop startup. Do not add a network dependency to CAD import, kinematics, save/load, or validation. Model failure must not disable engineering features.

## 5. Privacy and engineering responsibility

The user must know which project data is sent to an external client/model. Local-only execution should be the default for any future local helper. Do not transmit proprietary geometry, source CAD bytes, or component metadata without explicit user action.

Generated suggestions are untrusted proposals. Engineering correctness comes from deterministic services, testable formulas, solver residuals, and documented assumptions—not fluent language or model confidence.
