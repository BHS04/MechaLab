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

## Implemented: first command-completion model

Open **Engineering coworker • command autocomplete** in the main
toolbar and start typing a workbench name or a short English task
description. The local ranker returns up to three valid existing
workbench names with descriptions. **Complete** fills the text box;
**Open** explicitly opens the selected workbench. The selection/context
is checked again before opening. No document command, save, geometry
creation, training run, external operation or hardware action is
performed by the suggestion. A locked document or unavailable
workbench abstains. The built-in model loads on first expansion and
is dropped when the panel collapses.

The first learned model is a supervised sparse class-centroid ranker
over word, prefix and character-trigram features with inverse class
frequency weighting and a bounded exact-prefix bonus. It learns from
60 hand-authored command examples for 12 existing workbench actions;
there is no API, language model or GPU. Eligibility is governed by
the current document prerequisites, saved state and
compiled physics support, rather than a prediction score alone.
Scores are similarities, not calibrated probabilities. The fixed
threshold can abstain. The supported vocabulary is deliberately
limited to the available workbench-opening actions.

Rebuild the trained artifact and benchmark offline:

```sh
mechalab --train-cad-completion NEW_MODEL.json NEW_REPORT.json
```

The serialized trained model is 79,846 bytes (about 78 KiB).
In 36 independently written synthetic held-out English queries,
the correct workbench ranked first 35 times and in the top three
all 36 times; the literal catalog prefix baseline found 12.
Seven of eight unrelated queries abstained. “Play a song” was an
out-of-domain false suggestion for Motion Rehearsal; “is the assembly
structurally connected” ranked Assembly above Validation. Neither
case automatically opens a workbench or edits geometry. These are
small authored benchmarks, not a claim of broad natural-language or
real-user accuracy. The default panel deterministically trains the
same model from the embedded examples; external model loading and
opt-in feedback learning are later features.

Tests establish identical repeated model bytes, artifact/report
roundtrip, no overwrite, unavailable-action filtering, and that
opening a valid workbench changes no document revision or contents.
CPU latency and resident-memory benchmarks on the user's laptop
remain unmeasured. Next expand the catalog's evaluation coverage and
add typed parameter completion and preview-only workflow sequences.

## Implemented: live component parameter completion

After entering Measure or Clearance, choose **Suggest parts**. Type a
component name or UUID into Part A or Part B, or choose the currently
selected viewport occurrence. Exact matches rank before prefixes and
substring matches (up to eight per input). Duplicate names stay
distinct with their full occurrence UUIDs; nothing is selected on
the user's behalf. Changing a search clears that slot's selection.
Measure permits one part; Clearance requires two distinct parts and
a saved, clean document. The draft binds to the document session
and revision and is discarded when either changes.

**Open with these parts** fills the existing workbench selection,
clears its old result and opens its window. It never invokes Measure
or Check clearance; review the existing gap setting and press the
workbench's own analysis button. Clearance refuses to replace a
selection while its background worker is running. Existing mesh and
group validation remains in the workbench; matching a component name
does not establish clearance or even confirm that a mesh exists.

This typed parameter layer is deterministic, not a second trained
model. It complements the local command ranker and requires no
additional model weights, credentials or external service. Tests
cover ambiguous names, exact UUIDs, missing/duplicate/stale selections,
unsaved Clearance and document-preserving workbench prefill.

## Implemented: workflow recommendation preview

Open **Engineering coworker • workflow suggestions** and describe a
goal separately from command autocomplete. A second local sparse
classifier ranks up to three of six reviewed templates: CAD fit review,
robot description export, joint motion setup, movement dataset and
model, sketch to solid, and linkage motion review. Choose a template
to see three suggested workbenches and their purpose. Each step
shows a reason if it is unavailable (e.g. missing sketch or saved
document). **Open** rechecks these prerequisites and only opens that
one existing workbench. A suggested sequence is guidance, not a
completed checklist: each tool still has its own geometry, file,
solver and action validation. No automatic edits, file writes,
training runs, or simulation execution are triggered.

The second sparse model trains independently on 48 authored task
descriptions and loads on demand. Its offline benchmark uses 24
separately authored examples of the six known workflow families and
eight unrelated inputs, plus a literal workflow-name prefix baseline.
The original 24-example development split exposed missed matches;
additional examples and a lower threshold were introduced before
writing the separate final evaluation split. The unrelated inputs
were retained from development; they are not a fresh OOD test.
This measures recognition of known tasks, not generalization to
unseen workflow families or users. No private project data is used.

```sh
mechalab --train-cad-workflows NEW_MODEL.json NEW_REPORT.json
```

The final model serializes to 81,176 bytes (about 79 KiB).
On the new 24-query evaluation, 23 ranked the intended template first
(and in the top three); literal prefix alone found none. The remaining
query, “check whether the lid has sufficient room for the header,”
abstained. All eight retained unrelated inputs abstained. Development
top-1 improved from 13/24 to 22/24. These small authored datasets do
not establish real-user accuracy; the model never executes a step.

## Implemented: revision-bound review progress

The selected workflow now keeps a three-step review checklist while
the panel is collapsed. Opening a workbench or generating a report
does not mark a step reviewed. For Measure, Clearance and Validation,
the panel displays a summary from the existing workbench's current
result. **Mark report reviewed** is enabled only when that report is
available and the workbench prerequisites are met. A partial
measurement, possible interference, failed rules, or unevaluated
checks remain explicitly visible; review is not a passing status.

Each report has a fresh in-memory identity. Changing Measure's
selection, Clearance's selected pair/gap/saved fingerprint, replacing
a result, or changing the document/session invalidates the relevant
review. Clearance uses the same saved snapshot identity as its
workbench, not a new external disk integrity scan. Other steps
can be explicitly **marked manually reviewed**; these acknowledgements
are not evidence of successful simulation, training or export.

The checklist belongs to the active session and exact document
revision; edits, undo/redo or opening a different document clear all
marks, and changing workflow resets it. It stays in memory only,
does not modify CAD/undo, and does not run any workbench automatically.
This is the review-state foundation for later bounded automation.

## Implemented: one-click reviewed fit audit

In **Engineering coworker • automatic fit review**, open Clearance
setup, select the two occurrences (or use the command coworker's
part suggestions), enter the required gap in mm, and save the
project. Choose **Preview fit review** to see exact names, UUIDs,
gap and saved revision; then **Run all three checks**.

The plan is a typed saved-clearance request, bound to the session,
revision, file, manifest fingerprint, selected pair and exact gap.
If any input changes, the preview is invalidated. Dirty or locked
projects, missing or identical parts, invalid gaps and an already
running clearance worker cannot start a plan. The app rechecks the
request before execution.

One explicit run starts the existing saved clearance worker, populates
and runs the existing live measurement workbench for the same pair,
and runs existing engineering validation. All three windows open
with their own detailed reports. Clearance runs in the background;
measurement and validation use their existing synchronous read-only
implementations. The worker independently verifies the saved manifest
and meshes. Missing mesh bounds, overlap warnings, failed rules and
unevaluated checks are not converted into a pass. A returned error
in one check doesn't erase the other reports.

No geometry, project file, undo entry, training job, hardware command
or external service is changed by the automation. A later edit or
selection change invalidates old evidence. Review confirmations
remain explicit; this is not an automatic fabrication decision.

The saved articulated CAD fixture produced two complete measured
envelopes, one clearance finding and ten validation findings. The
automated results exactly matched direct calls to the existing three
analysis APIs; the document revision, dirty state and project file
bytes were unchanged. The fixture test also rejected a stale saved
fingerprint and a new session. The ordinary desktop suite passed
173 tests; the separately enabled fixture test passed as well.

## Implemented: unified fit-audit summary

After running the three-check fit audit, the same coworker panel now
shows a unified current summary. Measurement includes both occurrence
envelopes and origin distance, clearance includes counts by broad-phase
status and the minimum AABB separation, and validation includes counts
of pass, fail, warning and not-evaluated findings. Each row is marked
report available, review needed, running or error. Follow-up advice
is deterministic and tied to the actual finding category, not a
generative guess. Detailed findings remain in the three workbenches.

An audit captures the exact three report/run identities. It shows the
clearance job as pending until that same worker completes. A change
to the selected pair, requested gap, saved snapshot, revision, or any
of the three report identities invalidates the summary; it cannot
assemble a report from unrelated or manually rerun checks.

**Copy audit summary JSON** is enabled after the checks finish, even
if a check returned an error. The summary includes the project UUID,
revision, saved manifest fingerprint, named occurrence UUIDs and gap
in mm. It does not include the local file path. It is a summary, not
a substitute for detailed workbench findings or a certification.
Copying is explicit; no report file is written or uploaded.

## Implemented: warning-to-CAD navigation

A current fit audit now lists up to 32 flagged *mesh occurrence*
pairs, possible interference first and then by increasing bound
separation. The summary JSON includes the displayed pairs, names,
UUIDs, finding categories and bound gaps, with the display limit
explicit; the complete counts and the full Clearance workbench
remain available. Established-gap pairs are not listed as warnings.

Click **Select A** or **Select B** to select the corresponding
occurrence in the CAD viewport/project inspector. The two verified
viewport mesh envelopes are highlighted red (A) and amber (B),
using their authored world transforms. The overlay is conservative
world-axis bounds, not an exact intersection surface. If the
viewport mesh is unavailable or its source digest does not match,
the overlay omits that box and shows the number available. Tree
selection respects the user's active search filter.

The action revalidates the audit's current document, snapshot,
three result identities, actual warning pair and chosen occurrence.
Changing a report, revision, selection/gap used by the audit or
saved snapshot clears stale highlights. **Clear warning highlight**
removes the display overlay. Selecting a warning changes no CAD
geometry, project file or undo history; it does not rerun or edit
the clearance check.

## Implemented: reviewed clearance correction preview

For a current flagged mesh pair, **Suggest move A / B** proposes one
translation of the selected loose root imported part. The coworker
checks six world-axis separating moves, shortest first, and accepts
only a destination that establishes the user-specified bound gap
against every other verified mesh occurrence. The engine recomputes
the candidate envelope from the same composed placement as the
editor. This is deterministic geometry, not a language-model guess.
A numerical cushion handles touching bounds; it is not a design
tolerance. The search is limited to 1000 mm per move and 512 mesh
occurrences. Missing/stale mesh bounds, managed imports, generated
features, assemblies, nested parts and mechanical bodies prevent a
suggestion. No eligible move means manual engineering review.

The proposal opens the existing placement editor with its cyan
preview and before/after gap, signed XYZ offset, checked-pair count
and closest destination gap. It never applies a transform itself.
Editing the proposal invalidates its displayed clearance result;
changing the underlying audit, document or saved setup closes the
stale proposal. The existing explicit Apply and Undo commands are
used. Rerun the clearance review after applying. The destination
check is **not** a swept motion test, exact B-rep test, joint solver,
electrical check or fabrication certificate. Meshless leaves are
reported separately and are not evaluated.

## Implemented: post-apply destination review

When the user explicitly applies a coworker placement draft, MechaLab
recomputes the moving occurrence's actual current world bounds from
the authored document and verified mesh cache. It independently checks
every moving-to-other mesh pair against the original requested gap.
The applied-placement panel compares the before/proposed/actual bound
gaps, counts possible interference and unestablished margins, and lists
up to eight warning examples. Even a manually modified draft gets
a fresh review rather than inheriting the original proposal's result.
Unknown/stale mesh bounds produce an explicit unverified result; retry
is available when the meshes load. Undo, further document edits or a
new session expire the result. The original closed/saved audit is not
reused as proof. A normal manual placement remains a normal edit.

This is evidence for the current in-memory authored revision, not a
saved project review, exact CAD collision or physical safety check.
No automatic save is performed. The user can explicitly save and then
rerun the complete saved fit audit.

## Implemented: conservative translation sweep

A clear final position is not necessarily reachable by a straight
translation. Each destination candidate now also encloses the
continuous straight, single-axis translation in its start/end AABB
union. Every moving-to-other verified mesh pair is checked against
the user-requested margin over that union. A pair with established
gap at the start must retain it; a disjoint pair with an unestablished
margin must not get closer or become touching/overlapping. Candidates
that create or worsen such warnings are skipped, even if the final
destination was clear. If all destination candidates fail the sweep,
the message identifies up to four implicated parts. Existing start
overlaps are unresolved, not certified safe, and are counted in the
preview; changes in pre-existing overlap depth are not assessed. The sweep's closest bound gap includes the starting pose.

For a pure single-axis translation this union is the complete swept
AABB envelope, not a time-sampled animation or an exact geometry
collision test. It does not analyze rotating parts, deformation,
wiring, or actual assembly motion. Meshless leaves remain unevaluated;
manual changes to the draft invalidate the suggested path evidence.
The post-apply live review still checks actual destination only.

## Implemented: explicit local completion feedback

Open **Engineering coworker → command autocomplete → Teach a
completion (local, optional)**, type a phrase and choose the desired
available workbench, then press **Teach this phrase**. The separate
small few-shot ranker retains up to 64 explicitly taught phrases.
Exact aliases take precedence over the frozen base classifier, even
if the base originally abstained. A strongly similar non-exact
phrase may reorder existing eligible top-three suggestions only,
with a minimum cosine similarity of 0.84 and a margin of 0.08 over
a conflicting command. It cannot invent new commands, bypass context
guards, widen the base result set for near matches, or auto-open a
tool. Similarity is not a calibrated probability.

Regular queries, Complete, Open, project names and CAD geometry are
not logged. The feedback stays in memory across panel collapse and
project changes. Forget individual examples or Clear session examples.
Saving a new bounded (64 KiB maximum) JSON profile is explicit and
refuses overwrites; loading a validated profile explicitly replaces
session examples. Files include taught text and command labels, so
avoid teaching sensitive text. No automatic writes, external model
requests, data upload or project-file changes are performed.

This is a lightweight example-based personalization layer, not
large-model fine-tuning. The underlying base classifier remains
unchanged. The synthetic ambiguity regression uses one taught
punctuation variant of the known misranked phrase; that tests local
correction, not independent real-user generalization.

## Implemented: V2 intent recognition and abstention

The original 60-positive-phrase sparse classifier is retained as the
benchmark baseline. V2 adds 48 authored engineering phrases and 32
unsupported-intent phrases in five negative prototype groups. Positive
and negative prototypes share the same sparse TF/IDF feature space.
A non-prefix query must reach similarity 0.20 and exceed its strongest
negative prototype by 0.05. Explicit workbench name prefixes instead
return only matching available workbenches, so unavailable commands
do not silently switch to an unrelated command. The explicit local
feedback layer still works with this typed command interface.

Training and evaluation corpora are separate, reviewable JSON files.
The threshold and negative margin were selected on 24 development
engineering prompts, 12 development unsupported prompts, and the
older regression prompts, before evaluating the new authored set of
48 engineering and 16 unsupported prompts. The CLI model/report export
includes baseline/V2 results and misses, with top-1, top-3, abstention,
and serialized model bytes. This is a synthetic engineering-language
benchmark, not independently collected real user accuracy.

Measured in the Rust implementation: V2 is 172,565 serialized bytes.
On the original 36 supported + 8 unrelated regression prompts, V2
ranked 36/36 first and rejected all eight. On the separate 48 supported
+ 16 unsupported evaluation, V1 → V2 was 39 → 40 correct top-first,
44 → 40 correct top-three, and 6 → 15 unsupported abstentions.
The stricter guard trades some recall for fewer misleading suggestions:
six supported evaluation phrases abstained versus three for V1.
The remaining unsupported false positive was a request for a YouTube
video description (URDF suggestion). These observed misses are kept
in the report and not retuned on this evaluation split.

## Implemented: V3 recall recovery with an independent query gate

V3 adds 48 engineering phrases targeted at earlier misses and 17
negative examples in three additional unsupported-intent groups, for
156 supported and 49 unsupported training examples in total. V1 and
V2 remain frozen for comparison. The prior V2 evaluation is explicitly
a V3 development set, not a fresh holdout. V3 separates the acceptance
gate (top similarity ≥0.18, at least 0.05 above the strongest negative
prototype) from the display cutoff (0.15, maximum three eligible
alternatives). Thus uncertain alternatives are only shown after the
query itself passes the gate. Explicit typed prefixes and eligibility
guards still apply, and the local feedback layer remains separate.

The new authored V3 evaluation contains 48 engineering prompts and
16 unsupported prompts distinct from training, in a separate JSON file.
The acceptance and alternative thresholds were selected on earlier
development/regression data before reading the fresh evaluation
results. The CLI reports both frozen V2 and V3 on the same data.
These are synthetic regressions, not real-user accuracy or safety
certification.

Rust results: V3 serializes to 231,013 bytes. On the fresh evaluation,
V2 → V3 top-first was 37 → 42/48, top-three 40 → 44/48, unsupported
abstention 15 → 16/16. Four fresh supported phrases still lacked the
correct command in the top three; no claim of perfect generalization.
The remaining errors are retained in the export.

## Implemented: typed measurement and clearance setup

The command box accepts an explicit grammar in addition to free-text
intent suggestions:

- `measure "Camera board"`
- `measure "Camera board" to "Front windshield"`
- `clearance "Camera board" to "Front windshield" gap 2 mm`
- `clearance @FULL-UUID to @FULL-UUID gap 0.1 in`

Quote complete occurrence names (case-insensitive exact match) or use
a full @UUID to disambiguate repeated names. Escaped quotes and
backslashes are supported in quoted names. The clearance gap is
explicit: mm, cm, m or in, with or without a space. A nonnegative
decimal is required and the converted value must be within the
existing 0–10000 mm workbench range. No unit inference, fuzzy
auto-selection or arbitrary commands are allowed. Once the typed
grammar starts with a quote or @UUID, invalid syntax does not fall
back to the intent classifier.

The exact named IDs and converted gap are previewed, then **Open
reviewed setup** prefills the existing workbench without running it.
The same session/revision/context checks apply; saved clearance
requires a clean saved project and rejects a busy clearance worker.
Old report evidence is cleared atomically with the new setup.
No document edits, automatic analysis, saves, or feedback-profile
recording are performed from typed input.

## Implemented: authored sketch constraint groups and suggestions

Sketch Workbench shows a numerical group-state marker on geometry and in
the entity list: FREE (no constraints), DOF (underconstrained), FULL
(locally full rank and satisfied), or VIOLATED (current unsatisfied
residuals). Each marker refers to the connected group, not necessarily
an item's individual freedom. The diagnostic evaluates the authored
geometry directly using the existing bounded solver's residual scales,
finite-difference Jacobian and shared numerical rank cutoff, without
solving or mutating geometry. Dependent equations are counted separately;
a violated equation or dependent row alone does not prove a contradiction.

Select an entity and press Preview useful constraints. Current-alignment
horizontal/vertical, measured line length or circle/arc radius, and
last-resort Fix are considered on a temporary sketch copy. Only a
compatible candidate that reduces the selected group's estimated DOF,
keeps its residuals satisfied and does not increase dependent-equation
count is offered. Add is an explicit normal undoable document edit; no
dimension is invented or automatically applied. Review and suggestions
are tied to the session, active sketch and revision; further edits or
Undo expire them. Drag ghosts omit the old group markers. Unsupported
numerical cases or sketches beyond the existing dense budget are not
marked as solved. Larger sketches, pair suggestions and per-entity
mobility within groups are still open.

## Implemented: reviewed pair constraints

In Sketch Workbench choose entities A and B, and their exact point
anchors, then use **Constraint coworker → Preview pair constraints**.
For lines already satisfying the relation the coworker considers
parallel, perpendicular and equal length; it also offers the measured
unsigned included angle away from singular 0°/180° orientations. For
valid selected point anchors it considers coincidence, measured distance,
and signed horizontal/vertical offsets. Invalid point anchors never
invent a location, though line orientation may still be reviewed.
No geometry is moved to make a candidate satisfied.

When two independent groups are joined, the before-DOF is the sum
of the two groups; when they are already connected it is counted
once. Each candidate is evaluated in a temporary copy at the current
authored geometry. Only a satisfied candidate lowering affected group
DOF without introducing dependent equations or changing unrelated
group diagnostics is offered. Existing violated groups are excluded,
and explicit Add uses the existing revision-checked undoable constraint
command. Changing A/B anchor, selected entity, sketch or revision
invalidates a candidate. This does not solve conflicting geometry or
infer desired manufacturing dimensions.
