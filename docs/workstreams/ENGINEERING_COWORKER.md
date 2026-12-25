# MechaLab engineering coworker: small local specialists

Goal: useful autocomplete and routine engineering assistance in the
existing CAD/physics workflow, beyond a general chatbot. The movement
estimator is one small specialist; it does not solve CAD intent or
design engineering. Keep models small, independently tested and loaded
on demand, rather than keeping several large generative models resident.

## First model: context-aware CAD command completion

Use an explicit finite catalog of existing operations, with stable
command identifiers, required selection/document state, display text,
and existing validation/undo behavior. Start with prefix completion and
a tiny trained command-ranking classifier (sparse token features +
selection/workbench context + previous accepted operation). Provide
top-three suggestions, confidence, abstention and a deterministic
prefix-only baseline. Generate initial labeled examples from the
actual supported command catalog, then compare on held-out manually
authored workflow families (not random paraphrases of the same examples
in both train and test). Measure top-1/top-3, abstention, invalid action
rate, model size, CPU latency and memory. Do not claim feedback learning
or real-user performance until separately tested.

User accepts a specific command and its typed parameters. The ranker
does not generate executable code, arbitrary shell commands, guessed
dimensions or hardware commands. Missing required selections or values
must remain missing; do not fabricate geometry.

## Second specialist: workflow recommendation

Recommend a short sequence of existing verified operations for a task
(e.g. inspect selected component, check assembly clearance, generate
a measured simulation recording, review tracking). Rank only catalog
actions supported by the current immutable document revision and
workbench state. Compare against rule-based suggestions and hold out
entire project/workflow families. Display a step-by-step preview and
the reason a step is blocked. Permit reviewed, deterministic execution
of approved reversible actions with existing undo and preflight;
revalidate before every step. Read-only analysis can be automatic,
but a proposed CAD edit should remain a preview until applied.
Do not autonomously publish, buy, access unrelated files or actuate
physical hardware.

## Third specialist: later natural-language engineering assistance

If a compact language model is useful, use it only to map user intent
to typed catalog requests, request missing parameters, or explain
verified results. A small model may be worse than a deterministic
ranker for structured actions; choose it only after measuring accuracy,
latency and RAM on the user's resource budget. Do not require a paid
API, GPU or large model for basic CAD completion.

## Runtime and training boundaries

- Existing movement inference stays separate from command completion.
- Models are versioned artifacts with an explicit feature/command
  vocabulary, training provenance and independently held-out metrics.
- CPU-only first. Keep the initial ranker artifact under a small
  measured budget (target less than 1 MiB); benchmark rather than
  promise latency or total memory. Load only the specialist required
  by the current action and release unused resources.
- Use synthetic command examples and authorized local project workflows.
  Later, opt-in corrections can improve completion; do not collect
  private files, credentials, conversation content or unrelated data.
- The application owns simulation, geometry validation, permissions,
  revision checks, undo and actual tool execution. A model proposes
  intent; the application decides whether that intent is valid.
- Production status requires reproducible offline tests, held-out
  evaluation, usable desktop previews and clear limitations.

Implementation order: finish and freeze the age-aware movement estimator;
then implement the first catalog-backed completion model and its
held-out workflow benchmark before adding broader coworker automation.
