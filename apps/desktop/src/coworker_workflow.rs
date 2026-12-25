//! Local workflow ranker. The model chooses a reviewed template, never
//! generates commands. Preview rows explicitly open existing workbenches.
use crate::coworker_completion::{Command, Context, feats, normalize};
use eframe::egui;
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, io::Write, path::Path};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Workflow {
    FitReview,
    RobotDescription,
    JointMotion,
    MovementDataset,
    SolidFromSketch,
    MotionReview,
}

const WORKFLOWS: [Workflow; 6] = [
    Workflow::FitReview,
    Workflow::RobotDescription,
    Workflow::JointMotion,
    Workflow::MovementDataset,
    Workflow::SolidFromSketch,
    Workflow::MotionReview,
];

#[derive(Clone, Copy)]
struct Step {
    command: Command,
    instruction: &'static str,
}
const fn step(command: Command, instruction: &'static str) -> Step {
    Step {
        command,
        instruction,
    }
}

impl Workflow {
    fn label(self) -> &'static str {
        match self {
            Self::FitReview => "CAD fit review",
            Self::RobotDescription => "Robot description export",
            Self::JointMotion => "Joint motion setup",
            Self::MovementDataset => "Movement dataset and model",
            Self::SolidFromSketch => "Sketch to solid",
            Self::MotionReview => "Linkage motion review",
        }
    }
    fn steps(self) -> [Step; 3] {
        use Command as C;
        match self {
            Self::FitReview => [
                step(
                    C::Measure,
                    "Inspect actual selected part dimensions and positions.",
                ),
                step(
                    C::Clearance,
                    "Save the assembly, choose two distinct groups and review the gap.",
                ),
                step(
                    C::Validation,
                    "Review assembly integrity; conservative bounds are not exact fit certification.",
                ),
            ],
            Self::RobotDescription => [
                step(
                    C::Assembly,
                    "Review the links, joint types, axes and frames.",
                ),
                step(
                    C::Validation,
                    "Check connectivity and constraints; correct issues before saving.",
                ),
                step(
                    C::Urdf,
                    "Review export eligibility and choose a new output file.",
                ),
            ],
            Self::JointMotion => [
                step(C::Assembly, "Set up the intended joints and their limits."),
                step(C::Validation, "Inspect topology and mating frames."),
                step(
                    C::AssemblyPhysics,
                    "Review the solver setup and rehearse targets in simulation.",
                ),
            ],
            Self::MovementDataset => [
                step(C::Validation, "Review assembly topology before recording."),
                step(
                    C::AssemblyPhysics,
                    "Configure virtual sensors, save a timeline and generate training recordings.",
                ),
                step(
                    C::MovementTraining,
                    "Choose the dataset, train locally and compare held-out results.",
                ),
            ],
            Self::SolidFromSketch => [
                step(
                    C::Sketch,
                    "Create or select a closed profile with explicit dimensions.",
                ),
                step(
                    C::Extrude,
                    "Choose the profile, inspect the preview and apply the intended feature.",
                ),
                step(
                    C::Measure,
                    "Review resulting dimensions; no guessed dimensions are inserted.",
                ),
            ],
            Self::MotionReview => [
                step(
                    C::SavedMotion,
                    "Choose four authored revolute joints from the saved mechanism and preview its motion.",
                ),
                step(
                    C::Kinematics,
                    "Set matching four-bar dimensions in the analytical tool and compare motion.",
                ),
                step(
                    C::AssemblyPhysics,
                    "If supported, compare the simulated tracking and contacts.",
                ),
            ],
        }
    }
    fn training(self) -> &'static [&'static str] {
        match self {
            Self::FitReview => &[
                "check physical fit and interference",
                "review enclosure clearance",
                "measure parts before fabrication",
                "inspect component gaps and overlaps",
                "assembly packaging fit audit",
                "check clearance around a PCB in a housing",
                "compare mechanical dimensions for a cover and mounting bracket",
                "check space for fasteners and sockets",
            ],
            Self::RobotDescription => &[
                "prepare a URDF robot description",
                "export links and joints for ROS",
                "validate robot frames then export XML",
                "prepare robot model interoperability",
                "generate robot description file",
                "prepare URDF for a robot arm and visualizer",
                "ROS compatible robot model from CAD",
                "convert a mechanical robot assembly for robot state publisher",
            ],
            Self::JointMotion => &[
                "set up joints and simulate movement",
                "configure joint limits and test dynamics",
                "validate mating frames before physics",
                "rehearse a mechanism with motor targets",
                "assemble moving links and run contacts",
                "simulate hinge rotation and slider travel",
                "check articulated mechanism against joint stops",
                "configure and test a motorized linkage",
            ],
            Self::MovementDataset => &[
                "record sensors to train a movement model",
                "generate encoder dataset and train predictor",
                "collect simulation training data",
                "fit model from IMU recordings",
                "learn motion prediction from simulated episodes",
                "export training observations and actions from virtual sensors",
                "machine learning joint forecasting from simulation",
                "train CPU regression on robot state samples",
            ],
            Self::SolidFromSketch => &[
                "make a solid from sketch",
                "draw profile then extrude",
                "create a pocket from sketch",
                "model plate from closed contour",
                "build geometry with extrusion and measure",
                "turn a planar drawing into a three dimensional part",
                "cut material using a closed shape",
                "make a solid body from a dimensioned profile",
            ],
            Self::MotionReview => &[
                "review saved mechanism motion",
                "compare four bar trajectory and kinematics",
                "inspect saved four bar linkage",
                "preview saved linkage motion",
                "compare saved movement with analytical linkage",
                "calculate crank rocker four bar positions",
                "preview rotation through the saved mechanism",
                "evaluate linkage lengths and rocker angles",
            ],
        }
    }
    fn development(self) -> &'static [&'static str] {
        match self {
            Self::FitReview => &[
                "will the circuit board touch the case",
                "audit bracket spacing before manufacture",
                "compare dimensions of the shell and connector",
                "verify tight mechanical packaging",
            ],
            Self::RobotDescription => &[
                "convert a gripper assembly to URDF",
                "get my manipulator into ROS",
                "produce link joint robot XML",
                "prepare description for RViz",
            ],
            Self::JointMotion => &[
                "make my hinge rotate against a stop in simulation",
                "test connected arms with different target angles",
                "setup prismatic travel and physics",
                "simulate articulated bodies with constraints",
            ],
            Self::MovementDataset => &[
                "learn shoulder position from virtual encoder signals",
                "train a small predictor from recorded sensor samples",
                "collect labelled simulation transitions",
                "use simulated motion to fit ML",
            ],
            Self::SolidFromSketch => &[
                "turn a 2d drawing into a 3d part",
                "cut a recess from a profile",
                "extrude the closed polygon",
                "create a block from a dimensioned outline",
            ],
            Self::MotionReview => &[
                "inspect the saved crank rocker trajectory",
                "calculate rocker angles from linkage lengths",
                "review movement of a four bar mechanism",
                "check the saved revolute linkage path",
            ],
        }
    }
    fn heldout(self) -> &'static [&'static str] {
        match self {
            Self::FitReview => &[
                "check whether the lid has sufficient room for the header",
                "measure enclosure and board spacing",
                "audit part interference on the cabinet",
                "compare mount clearance around a battery",
            ],
            Self::RobotDescription => &[
                "export an arm for robot state publisher",
                "make a robot description with frames",
                "take my CAD joints into a ROS model",
                "prepare the manipulator URDF file",
            ],
            Self::JointMotion => &[
                "exercise a motorized hinge with limits",
                "simulate a moving slider under contact",
                "check servo targets on an articulated assembly",
                "set up and test linked joint dynamics",
            ],
            Self::MovementDataset => &[
                "fit a movement estimator using sensor telemetry",
                "export observations for machine learning",
                "generate training episodes with virtual IMU",
                "train joint prediction on a simulation dataset",
            ],
            Self::SolidFromSketch => &[
                "create a three dimensional plate from a drawing",
                "extrude a rectangular profile",
                "subtract material with a closed sketch",
                "build the body from a planar outline",
            ],
            Self::MotionReview => &[
                "review the saved crank and rocker motion",
                "solve linkage positions at several crank angles",
                "inspect an authored four bar's kinematics",
                "compare saved linkage trajectory with analytical geometry",
            ],
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct WorkflowContext {
    pub commands: Context,
    pub saved_clean: bool,
    pub component_count: usize,
}
impl WorkflowContext {
    pub(crate) fn blocked(self, command: Command) -> Option<&'static str> {
        if self.commands.locked {
            return Some("Wait for the current document operation.");
        }
        if command == Command::Clearance && self.component_count < 2 {
            return Some("Requires two distinct component occurrences.");
        }
        if matches!(
            command,
            Command::Clearance | Command::Urdf | Command::SavedMotion | Command::MovementTraining
        ) && !self.saved_clean
        {
            return Some("Save the current document first.");
        }
        if !command.eligible(self.commands) {
            return Some(match command {
                Command::Extrude => "Create or select a sketch first.",
                Command::AssemblyPhysics | Command::MovementTraining if !self.commands.physics => {
                    "Physics support is unavailable in this build."
                }
                _ => "Requires the relevant assembly or project content.",
            });
        }
        None
    }
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct WorkflowClass {
    workflow: Workflow,
    weights: BTreeMap<String, f64>,
}
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct WorkflowModel {
    format: String,
    idf: BTreeMap<String, f64>,
    classes: Vec<WorkflowClass>,
}
impl WorkflowModel {
    fn train() -> Self {
        let mut counts = Vec::new();
        let mut df = BTreeMap::<String, usize>::new();
        for workflow in WORKFLOWS {
            let mut v = BTreeMap::new();
            for example in workflow.training() {
                for (f, w) in feats(example) {
                    *v.entry(f).or_insert(0.0) += w;
                }
            }
            for key in v.keys() {
                *df.entry(key.clone()).or_default() += 1;
            }
            counts.push((workflow, v));
        }
        let idf = df
            .into_iter()
            .map(|(k, d)| {
                (
                    k,
                    1.0 + ((WORKFLOWS.len() + 1) as f64 / (d + 1) as f64).ln(),
                )
            })
            .collect::<BTreeMap<_, _>>();
        let classes = counts
            .into_iter()
            .map(|(workflow, mut weights)| {
                for (key, w) in &mut weights {
                    *w = (*w).sqrt() * idf[key];
                }
                normalize(&mut weights);
                WorkflowClass { workflow, weights }
            })
            .collect();
        Self {
            format: "mechalab_coworker_workflow_v1".into(),
            idf,
            classes,
        }
    }
    fn suggest(&self, query: &str) -> Vec<(Workflow, f64)> {
        let q = query.trim().to_ascii_lowercase();
        if q.len() < 2 || q.len() > 256 {
            return vec![];
        }
        let mut v = feats(&q);
        for (key, w) in &mut v {
            *w = (*w).sqrt() * self.idf.get(key).copied().unwrap_or(2.0);
        }
        normalize(&mut v);
        let mut scored = self
            .classes
            .iter()
            .map(|c| {
                let similarity = v
                    .iter()
                    .map(|(k, w)| w * c.weights.get(k).copied().unwrap_or(0.0))
                    .sum::<f64>();
                let prefix = c.workflow.label().to_ascii_lowercase().starts_with(&q);
                (c.workflow, similarity + if prefix { 0.4 } else { 0.0 })
            })
            .filter(|(_, s)| *s >= 0.13)
            .collect::<Vec<_>>();
        scored.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
        scored.truncate(3);
        scored
    }
    fn benchmark(&self) -> serde_json::Value {
        let mut top1 = 0;
        let mut top3 = 0;
        let mut prefix1 = 0;
        let mut results = Vec::new();
        for workflow in WORKFLOWS {
            for phrase in workflow.heldout() {
                let ranked = self.suggest(phrase);
                top1 += usize::from(ranked.first().is_some_and(|x| x.0 == workflow));
                top3 += usize::from(ranked.iter().any(|x| x.0 == workflow));
                let q = phrase.to_ascii_lowercase();
                prefix1 += usize::from(
                    WORKFLOWS
                        .iter()
                        .find(|w| w.label().to_ascii_lowercase().starts_with(&q))
                        == Some(&workflow),
                );
                results
                    .push(serde_json::json!({"query":phrase,"expected":workflow,"ranked":ranked}));
            }
        }
        let development_top1 = WORKFLOWS
            .iter()
            .map(|&w| {
                w.development()
                    .iter()
                    .filter(|q| self.suggest(q).first().is_some_and(|x| x.0 == w))
                    .count()
            })
            .sum::<usize>();
        let unknown = [
            "book a flight",
            "send an email",
            "buy a shirt",
            "delete everything",
            "play a song",
            "what is the weather",
            "hello",
            "zzzzzz",
        ];
        let unknown_results = unknown
            .iter()
            .map(|q| serde_json::json!({"query":q,"ranked":self.suggest(q)}))
            .collect::<Vec<_>>();
        let unknown_abstained = unknown_results
            .iter()
            .filter(|v| v["ranked"].as_array().unwrap().is_empty())
            .count();
        serde_json::json!({"format":"mechalab_coworker_workflow_benchmark_v1","training_examples":WORKFLOWS.iter().map(|&w|w.training().len()).sum::<usize>(),"development_examples":24,"development_top1":development_top1,"heldout_examples":results.len(),"top1":top1,"top3":top3,"prefix_top1":prefix1,"unknown_examples":unknown.len(),"unknown_abstained":unknown_abstained,"model_bytes":serde_json::to_vec(self).unwrap().len(),"results":results,"unknown":unknown_results,"scope":"Synthetic held-out task descriptions for six known workflow families, not unseen workflows or real-user performance. Preview only."})
    }
}

pub(crate) fn train_workflows(model: &Path, report: &Path) -> Result<serde_json::Value, String> {
    if model == report || model.exists() || report.exists() {
        return Err("Choose distinct new model and report files".into());
    }
    let m = WorkflowModel::train();
    let bytes = serde_json::to_vec(&m).map_err(|e| e.to_string())?;
    if bytes.len() > 1024 * 1024 {
        return Err("Workflow model exceeds one MiB".into());
    }
    let r = m.benchmark();
    let report_bytes = serde_json::to_vec_pretty(&r).map_err(|e| e.to_string())?;
    let write = |path: &Path, bytes: &[u8]| -> std::io::Result<()> {
        std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)?
            .write_all(bytes)
    };
    write(model, &bytes).map_err(|e| e.to_string())?;
    if let Err(e) = write(report, &report_bytes) {
        let _ = std::fs::remove_file(model);
        return Err(e.to_string());
    }
    Ok(r)
}

#[derive(Default)]
pub(crate) struct WorkflowPanel {
    query: String,
    model: Option<WorkflowModel>,
    preview: Option<Workflow>,
    progress: crate::coworker_review::Progress,
}
impl WorkflowPanel {
    pub(crate) fn draw(
        &mut self,
        ui: &mut egui::Ui,
        context: WorkflowContext,
        session: &mecha_application::DocumentSession,
        snapshot: &crate::coworker_review::Snapshot,
    ) -> Option<Command> {
        let mut open = None;
        let response=ui.collapsing("Engineering coworker • workflow suggestions", |ui|{
            ui.weak("Review a sequence of existing workbenches. Each step is optional and opens its own tool; nothing runs automatically.");
            if self.model.is_none() { self.model=Some(WorkflowModel::train()); }
            if ui.add(egui::TextEdit::singleline(&mut self.query).hint_text("Describe your engineering goal…").char_limit(256)).changed() {
                self.preview=None;
                self.progress.reset();
            }
            let suggestions=self.model.as_ref().unwrap().suggest(&self.query);
            if suggestions.is_empty()&&!self.query.trim().is_empty() { ui.weak("No confident workflow. Try a more specific engineering goal."); }
            for (workflow,_) in suggestions {
                if ui.selectable_label(self.preview==Some(workflow),workflow.label()).clicked() {
                    if self.preview!=Some(workflow) {
                        self.preview=Some(workflow);
                        self.progress.reset();
                    }
                }
            }
            if let Some(workflow)=self.preview {
                ui.separator();
                ui.strong(workflow.label());
                let steps=workflow.steps();
                if self.progress.synchronize(session,steps.map(|s|s.command),snapshot) {
                    ui.weak("Document changed. Review these steps again for its current revision.");
                }
                ui.label(format!("{} / 3 reviewed for revision {}",self.progress.count(),session.revision()));
                ui.weak("Reviewed means you acknowledged a result or manually reviewed a tool; it is not a pass or certification.");
                for (i,step) in steps.iter().enumerate() {
                    let blocked=context.blocked(step.command);
                    let evidence=snapshot.evidence(step.command);
                    let needs_report=crate::coworker_review::Snapshot::requires_report(step.command);
                    let reviewed=self.progress.reviewed(i);
                    ui.horizontal_wrapped(|ui|{
                        ui.strong(format!("{}. {}",i+1,step.command.label()));
                        if ui.add_enabled(blocked.is_none(),egui::Button::new("Open")).clicked() {
                            open=Some(step.command);
                        }
                        if reviewed {
                            ui.strong("Reviewed");
                            if ui.small_button("Clear review").clicked() { self.progress.clear(i); }
                        } else if ui.add_enabled(blocked.is_none()&&(!needs_report||evidence.is_some()),
                            egui::Button::new(if needs_report {"Mark report reviewed"} else {"Mark manually reviewed"})).clicked(){
                            self.progress.mark(i,step.command,snapshot,blocked.is_none());
                        }
                    });
                    ui.label(step.instruction);
                    if let Some(reason)=blocked { ui.weak(format!("Unavailable: {reason}")); }
                    if let Some(report)=evidence { ui.label(&report.summary); }
                    else if needs_report { ui.weak("Run the workbench to obtain a current report."); }
                }
            }
        });
        if response.body_returned.is_none() {
            self.model = None;
        }
        open
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn workflow_ranker_is_small_deterministic_and_evaluated() {
        let m = WorkflowModel::train();
        let bytes = serde_json::to_vec(&m).unwrap();
        assert_eq!(bytes, serde_json::to_vec(&WorkflowModel::train()).unwrap());
        let report = m.benchmark();
        println!("WORKFLOW_BENCHMARK {report}");
        assert!(bytes.len() < 256 * 1024);
        assert!(report["top1"].as_u64().unwrap() > report["prefix_top1"].as_u64().unwrap());
        assert!(report["top3"].as_u64().unwrap() >= 18);
        let loaded: WorkflowModel = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(report, loaded.benchmark());
        for w in WORKFLOWS {
            assert!(
                w.heldout()
                    .iter()
                    .all(|q| WORKFLOWS.iter().all(|t| !t.training().contains(q)))
            );
            assert!((2..=4).contains(&w.steps().len()));
        }
        assert!(m.suggest("zzzzzz").is_empty());
    }
    #[test]
    fn workflow_preflight_checks_each_step_against_current_state() {
        let mut c = WorkflowContext {
            commands: Context {
                locked: false,
                saved: false,
                components: false,
                sketches: false,
                physics: false,
            },
            saved_clean: false,
            component_count: 0,
        };
        assert!(c.blocked(Command::Sketch).is_none());
        assert!(c.blocked(Command::Extrude).is_some());
        assert!(c.blocked(Command::Clearance).is_some());
        c.commands.components = true;
        c.component_count = 2;
        c.commands.saved = true;
        assert!(c.blocked(Command::Clearance).is_some());
        c.saved_clean = true;
        assert!(c.blocked(Command::Clearance).is_none());
        assert!(c.blocked(Command::Urdf).is_none());
        assert!(c.blocked(Command::MovementTraining).is_some());
        c.commands.physics = true;
        assert!(c.blocked(Command::MovementTraining).is_none());
        c.commands.locked = true;
        for w in WORKFLOWS {
            assert!(w.steps().iter().all(|s| c.blocked(s.command).is_some()));
        }
    }
    #[test]
    fn workflow_export_roundtrip_refuses_overwrite() {
        let dir = std::env::temp_dir().join(format!("mecha-workflow-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&dir).unwrap();
        let model = dir.join("workflow.json");
        let report = dir.join("report.json");
        let r = train_workflows(&model, &report).unwrap();
        let bytes = std::fs::read(&model).unwrap();
        assert_eq!(
            serde_json::from_slice::<WorkflowModel>(&bytes)
                .unwrap()
                .benchmark(),
            r
        );
        assert!(train_workflows(&model, &report).is_err());
        assert_eq!(std::fs::read(&model).unwrap(), bytes);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
