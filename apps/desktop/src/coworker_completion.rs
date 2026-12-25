//! Small local supervised command-completion model. Suggestions may open
//! existing workbenches only; never execute document edits or arbitrary code.
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, io::Write as _, path::Path};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum Command {
    Measure,
    Clearance,
    Validation,
    Assembly,
    Sketch,
    Extrude,
    Urdf,
    MotionRehearsal,
    AssemblyPhysics,
    MovementTraining,
    Kinematics,
    SavedMotion,
}
const COMMANDS: [Command; 12] = [
    Command::Measure,
    Command::Clearance,
    Command::Validation,
    Command::Assembly,
    Command::Sketch,
    Command::Extrude,
    Command::Urdf,
    Command::MotionRehearsal,
    Command::AssemblyPhysics,
    Command::MovementTraining,
    Command::Kinematics,
    Command::SavedMotion,
];
impl Command {
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Measure => "Measure",
            Self::Clearance => "Clearance",
            Self::Validation => "Validation",
            Self::Assembly => "Assembly",
            Self::Sketch => "Sketch",
            Self::Extrude => "Extrude",
            Self::Urdf => "URDF export",
            Self::MotionRehearsal => "Motion Rehearsal",
            Self::AssemblyPhysics => "Assembly Physics",
            Self::MovementTraining => "Movement Training",
            Self::Kinematics => "Kinematics",
            Self::SavedMotion => "Saved Motion",
        }
    }
    fn detail(self) -> &'static str {
        match self {
            Self::Measure => "Inspect part dimensions and distances.",
            Self::Clearance => "Review gaps and possible interference.",
            Self::Validation => "Check assembly integrity and constraints.",
            Self::Assembly => "Open assembly and joint editing tools.",
            Self::Sketch => "Open the sketch editor.",
            Self::Extrude => "Open extrusion or pocket preview tools.",
            Self::Urdf => "Review robot description export.",
            Self::MotionRehearsal => "Open poses and motion rehearsal.",
            Self::AssemblyPhysics => "Open simulated assembly physics.",
            Self::MovementTraining => "Open movement-model training.",
            Self::Kinematics => "Open the four-bar kinematic mechanism tool.",
            Self::SavedMotion => "Open saved mechanism motion review.",
        }
    }
    pub(crate) fn eligible(self, c: Context) -> bool {
        if c.locked {
            return false;
        }
        match self {
            Self::Measure | Self::Clearance | Self::Validation | Self::Assembly => c.components,
            Self::Extrude => c.sketches,
            Self::Urdf => c.saved && c.components,
            Self::SavedMotion => c.saved && c.components,
            Self::AssemblyPhysics => c.physics,
            Self::MovementTraining => c.physics && c.saved && c.components,
            _ => true,
        }
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Context {
    pub locked: bool,
    pub saved: bool,
    pub components: bool,
    pub sketches: bool,
    pub physics: bool,
}
impl Context {
    fn full() -> Self {
        Self {
            locked: false,
            saved: true,
            components: true,
            sketches: true,
            physics: true,
        }
    }
}

// Hand-authored, transparent synthetic corpus. Test phrases are separate
// from training phrases, not random token splits of the same sentences.
fn training(c: Command) -> &'static [&'static str] {
    match c {
        Command::Measure => &[
            "measure part size",
            "component dimensions width height length",
            "distance between two parts",
            "measure bounding box",
            "check origin offset",
        ],
        Command::Clearance => &[
            "clearance between components",
            "check collision interference",
            "minimum gap between parts",
            "does connector touch enclosure",
            "check physical fit overlap",
        ],
        Command::Validation => &[
            "validate assembly integrity",
            "check broken joints and connectivity",
            "engineering validation report",
            "check grounded body and constraints",
            "review invalid assembly geometry",
        ],
        Command::Assembly => &[
            "assembly edit joints",
            "mate two bodies",
            "create reference frame",
            "connect parts with revolute joint",
            "assembly constraints and grounding",
        ],
        Command::Sketch => &[
            "sketch draw circle line",
            "create two dimensional profile",
            "add sketch geometry entities",
            "draw constrained rectangle",
            "edit sketch plane",
        ],
        Command::Extrude => &[
            "extrude sketch into solid",
            "make a pocket cut",
            "push profile into volume",
            "extrusion depth preview",
            "cut hole from sketch",
        ],
        Command::Urdf => &[
            "URDF export robot description",
            "export links joints XML",
            "save URDF for ROS",
            "robot model description file",
            "export kinematic tree",
        ],
        Command::MotionRehearsal => &[
            "motion rehearsal poses",
            "rehearse arm wave",
            "edit motion pose keyframes",
            "preview servo gesture timeline",
            "play animated joint poses",
        ],
        Command::AssemblyPhysics => &[
            "assembly physics simulation",
            "simulate CAD with gravity",
            "run physics and contacts",
            "motor joint simulation",
            "simulate dynamics and sensors",
        ],
        Command::MovementTraining => &[
            "movement training model",
            "train encoder predictor",
            "fit sensor forecast on CPU",
            "generate training episodes",
            "train movement learning",
        ],
        Command::Kinematics => &[
            "kinematics four bar",
            "calculate four link mechanism",
            "four bar linkage angles",
            "kinematic loop solver",
            "analyze linkage rotation",
        ],
        Command::SavedMotion => &[
            "saved motion review",
            "replay saved mechanism motion",
            "load saved motion trace",
            "inspect previous CAD movement",
            "review existing motion recording",
        ],
    }
}
fn heldout(c: Command) -> &'static [&'static str] {
    match c {
        Command::Measure => &[
            "mea",
            "what are the dimensions of this component",
            "find the distance from part A to part B",
        ],
        Command::Clearance => &[
            "clea",
            "will these parts intersect",
            "how much gap is left near the connector",
        ],
        Command::Validation => &[
            "vali",
            "is the assembly structurally connected",
            "check whether the constraints are valid",
        ],
        Command::Assembly => &[
            "assemb",
            "attach bodies using a joint",
            "define a mating reference frame",
        ],
        Command::Sketch => &[
            "sket",
            "draw a 2d circle on a plane",
            "make a constrained profile",
        ],
        Command::Extrude => &[
            "extr",
            "turn the profile into a solid",
            "remove material with a pocket",
        ],
        Command::Urdf => &[
            "urd",
            "produce robot links XML",
            "make the ROS robot description",
        ],
        Command::MotionRehearsal => &[
            "motion re",
            "try different arm gestures",
            "preview a wave using poses",
        ],
        Command::AssemblyPhysics => &[
            "assembly ph",
            "see contacts and gravity in dynamics",
            "run the mechanical simulation",
        ],
        Command::MovementTraining => &[
            "movement tr",
            "learn a forecast from encoder samples",
            "fit a small movement predictor",
        ],
        Command::Kinematics => &[
            "kinem",
            "solve four-bar rotation",
            "calculate linkage angles",
        ],
        Command::SavedMotion => &[
            "saved mo",
            "inspect an earlier movement trace",
            "load a recording of the mechanism",
        ],
    }
}
const UNKNOWN: [&str; 8] = [
    "weather tomorrow",
    "send email",
    "buy a shirt",
    "delete everything",
    "hello",
    "play a song",
    "zzzzzz",
    "transfer money",
];
fn tokens(text: &str) -> Vec<String> {
    text.split(|c: char| !c.is_ascii_alphanumeric())
        .filter(|x| !x.is_empty())
        .map(str::to_ascii_lowercase)
        .filter(|x| {
            ![
                "a", "an", "the", "please", "can", "i", "need", "want", "to", "open", "show", "me",
                "how", "do", "of", "for", "with", "in", "at", "is", "are", "this", "from", "and",
                "using", "into", "what",
            ]
            .contains(&x.as_str())
        })
        .collect()
}
pub(crate) fn feats(text: &str) -> BTreeMap<String, f64> {
    let mut out = BTreeMap::new();
    for w in tokens(text) {
        *out.entry(format!("w:{w}")).or_insert(0.) += 2.;
        let marked = format!("^{w}$");
        for tri in marked.as_bytes().windows(3) {
            *out.entry(format!("c:{}", std::str::from_utf8(tri).unwrap()))
                .or_insert(0.) += 1.;
        }
        for n in 2..=w.len().min(5) {
            *out.entry(format!("p:{}", &w[..n])).or_insert(0.) += 0.7;
        }
    }
    out
}
pub(crate) fn normalize(v: &mut BTreeMap<String, f64>) {
    let n = v.values().map(|x| x * x).sum::<f64>().sqrt();
    if n > 0. {
        for x in v.values_mut() {
            *x /= n;
        }
    }
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Class {
    command: Command,
    weights: BTreeMap<String, f64>,
}
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct CompletionModel {
    format: String,
    idf: BTreeMap<String, f64>,
    classes: Vec<Class>,
}
#[derive(Clone, Copy)]
pub(crate) struct Suggestion {
    pub command: Command,
    pub score: f64,
}
impl CompletionModel {
    pub(crate) fn train() -> Self {
        let mut counts = Vec::new();
        let mut df = BTreeMap::<String, usize>::new();
        for c in COMMANDS {
            let mut v = BTreeMap::new();
            for phrase in training(c) {
                for (f, w) in feats(phrase) {
                    *v.entry(f).or_insert(0.) += w;
                }
            }
            for f in v.keys() {
                *df.entry(f.clone()).or_default() += 1;
            }
            counts.push((c, v));
        }
        let idf = df
            .into_iter()
            .map(|(f, d)| (f, 1. + ((COMMANDS.len() + 1) as f64 / (d + 1) as f64).ln()))
            .collect::<BTreeMap<_, _>>();
        let classes = counts
            .into_iter()
            .map(|(command, mut weights)| {
                for (key, w) in &mut weights {
                    *w = (*w).sqrt() * idf[key];
                }
                normalize(&mut weights);
                Class { command, weights }
            })
            .collect();
        Self {
            format: "mechalab_coworker_completion_v1".into(),
            idf,
            classes,
        }
    }
    pub(crate) fn suggest(&self, text: &str, context: Context) -> Vec<Suggestion> {
        let q = text.trim().to_ascii_lowercase();
        if q.len() < 2 || q.len() > 256 {
            return vec![];
        }
        let mut v = feats(&q);
        // Unknown tokens contribute to normalization rather than creating
        // spurious confidence from one accidental matching substring.
        for (key, w) in &mut v {
            *w = (*w).sqrt() * self.idf.get(key).copied().unwrap_or(2.);
        }
        normalize(&mut v);
        let mut scored = self
            .classes
            .iter()
            .filter(|c| c.command.eligible(context))
            .map(|c| {
                let cosine = v
                    .iter()
                    .map(|(k, w)| w * c.weights.get(k).copied().unwrap_or(0.))
                    .sum::<f64>();
                let prefix = c.command.label().to_ascii_lowercase().starts_with(&q);
                Suggestion {
                    command: c.command,
                    score: cosine + if prefix { 0.4 } else { 0. },
                }
            })
            .filter(|s| s.score >= 0.15)
            .collect::<Vec<_>>();
        scored.sort_by(|a, b| b.score.total_cmp(&a.score).then(a.command.cmp(&b.command)));
        scored.truncate(3);
        scored
    }
    fn bytes(&self) -> Result<Vec<u8>, String> {
        serde_json::to_vec(self).map_err(|e| e.to_string())
    }
    fn benchmark(&self) -> serde_json::Value {
        let mut top1 = 0;
        let mut top3 = 0;
        let mut abstained = 0;
        let mut prefix1 = 0;
        let mut prefix3 = 0;
        let mut results = Vec::new();
        for c in COMMANDS {
            for phrase in heldout(c) {
                let s = self.suggest(phrase, Context::full());
                let q = phrase.to_ascii_lowercase();
                let p = COMMANDS
                    .iter()
                    .filter(|k| k.label().to_ascii_lowercase().starts_with(&q))
                    .collect::<Vec<_>>();
                top1 += usize::from(s.first().is_some_and(|s| s.command == c));
                top3 += usize::from(s.iter().any(|s| s.command == c));
                abstained += usize::from(s.is_empty());
                prefix1 += usize::from(p.first() == Some(&&c));
                prefix3 += usize::from(p.iter().take(3).any(|x| **x == c));
                results.push(serde_json::json!({"phrase":phrase,"expected":c,"suggestions":s.iter().map(|x|serde_json::json!({"command":x.command,"score":x.score})).collect::<Vec<_>>()}));
            }
        }
        let unknown=UNKNOWN.iter().map(|q|serde_json::json!({"phrase":q,"suggestions":self.suggest(q,Context::full()).iter().map(|s|s.command).collect::<Vec<_>>() })).collect::<Vec<_>>();
        let unknown_abstained = unknown
            .iter()
            .filter(|x| x["suggestions"].as_array().unwrap().is_empty())
            .count();
        serde_json::json!({"format":"mechalab_coworker_completion_benchmark_v1","training_examples":COMMANDS.iter().map(|&c|training(c).len()).sum::<usize>(),
            "heldout_examples":results.len(),"top1":top1,"top3":top3,"abstained":abstained,"prefix_top1":prefix1,"prefix_top3":prefix3,
            "unknown_abstained":unknown_abstained,"unknown_examples":UNKNOWN.len(),"model_bytes":self.bytes().map_or(0,|x|x.len()),"results":results,"unknown":unknown,
            "scope":"Hand-authored English command phrases only, offline synthetic benchmark. Scores are similarity ranks, not calibrated probabilities. Opens workbenches only."})
    }
}

pub(crate) fn train_completion(model: &Path, report: &Path) -> Result<serde_json::Value, String> {
    if model == report || model.exists() || report.exists() {
        return Err("Choose distinct new model and report files".into());
    }
    let m = CompletionModel::train();
    let bytes = m.bytes()?;
    if bytes.len() > 1024 * 1024 {
        return Err("Completion model exceeds one MiB".into());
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
pub(crate) struct CompletionPanel {
    query: String,
    model: Option<CompletionModel>,
    parameters: crate::coworker_parameters::ParameterPanel,
    feedback: crate::coworker_feedback::FeedbackModel,
    teach_command: Option<Command>,
    feedback_status: Option<String>,
}
pub(crate) enum CompletionAction {
    Open(Command),
    Pair(crate::coworker_parameters::PairDraft),
}
impl CompletionPanel {
    pub(crate) fn draw(
        &mut self,
        ui: &mut eframe::egui::Ui,
        context: Context,
        session: &mecha_application::DocumentSession,
        selected: Option<uuid::Uuid>,
        saved_clean: bool,
    ) -> Option<CompletionAction> {
        let mut chosen = None;
        let response=ui.collapsing("Engineering coworker • command autocomplete",|ui|{
            ui.weak("Small local classifier. Suggestions open existing workbenches; no document edits or automatic tool execution.");
            if self.model.is_none(){self.model=Some(CompletionModel::train());}
            ui.add(eframe::egui::TextEdit::singleline(&mut self.query).hint_text("Type a command or describe a task…").char_limit(256));
            let suggestions=self.feedback.rank(&self.query,context,self.model.as_ref().unwrap().suggest(&self.query,context));
            if suggestions.is_empty()&&!self.query.trim().is_empty(){ui.weak("No confident available command. Try a workbench name or a more specific task.");}
            for s in suggestions{
                ui.horizontal_wrapped(|ui|{
                    ui.strong(s.command.label());
                    if ui.small_button("Complete").clicked(){self.query=s.command.label().into();}
                    if ui.small_button("Open").clicked(){chosen=Some(CompletionAction::Open(s.command));}
                    if matches!(s.command, Command::Measure | Command::Clearance)
                        && ui.small_button("Suggest parts").clicked(){
                        self.parameters.begin(s.command,session);
                    }
                    ui.weak(s.command.detail());
                });
            }
            ui.collapsing("Teach a completion (local, optional)",|ui|{
                ui.weak("Only Teach records the current phrase and chosen command. Regular typing/Open is never recorded. No network or automatic profile writes.");
                let eligible=COMMANDS.iter().copied().filter(|c|c.eligible(context)).collect::<Vec<_>>();
                if self.teach_command.is_none_or(|c|!eligible.contains(&c)){self.teach_command=eligible.first().copied();}
                eframe::egui::ComboBox::from_id_salt("coworker_teach_command").selected_text(self.teach_command.map(Command::label).unwrap_or("No available command")).show_ui(ui,|ui|{
                    for c in eligible{ui.selectable_value(&mut self.teach_command,Some(c),c.label());}
                });
                if ui.add_enabled(self.teach_command.is_some()&&!self.query.trim().is_empty(),eframe::egui::Button::new("Teach this phrase")).clicked(){
                    if let Some(c)=self.teach_command {
                        self.feedback_status=Some(match self.feedback.teach(&self.query,c,context){Ok(())=>"Learned locally. Try the phrase again.".into(),Err(e)=>e});
                    }
                }
                ui.label(format!("{} / 64 learned phrases (current app session)",self.feedback.len()));
                let mut forget=None;
                eframe::egui::ScrollArea::vertical().id_salt("coworker_feedback_list").max_height(120.).show(ui,|ui|{
                    for (i,(phrase,c)) in self.feedback.examples().enumerate(){
                        ui.push_id(i,|ui|{ui.horizontal_wrapped(|ui|{ui.label(format!("{phrase} → {}",c.label()));if ui.small_button("Forget").clicked(){forget=Some(i);}});});
                    }
                });
                if let Some(i)=forget{self.feedback.forget(i);}
                if ui.add_enabled(self.feedback.len()>0,eframe::egui::Button::new("Clear session examples")).clicked(){self.feedback.clear();self.feedback_status=Some("Session examples cleared; saved files unchanged.".into());}
                ui.weak("Optional profile files contain the phrases you explicitly teach. Keep sensitive text out of them. Loading replaces session examples; saving creates a new file.");
                ui.horizontal_wrapped(|ui|{
                    if ui.add_enabled(self.feedback.len()>0,eframe::egui::Button::new("Save new profile…")).clicked()
                        && let Some(path)=rfd::FileDialog::new().add_filter("JSON",&["json"]).set_file_name("mechalab-feedback.json").save_file(){
                        self.feedback_status=Some(match self.feedback.save_new(&path){Ok(())=>"Profile saved locally.".into(),Err(e)=>e});
                    }
                    if ui.button("Load profile (replace)…").clicked() && let Some(path)=rfd::FileDialog::new().add_filter("JSON",&["json"]).pick_file(){
                        self.feedback_status=Some(match crate::coworker_feedback::FeedbackModel::load(&path){
                            Ok(profile)=>{self.feedback=profile;"Local profile loaded.".into()},Err(e)=>e});
                    }
                });
                if let Some(message)=&self.feedback_status{ui.label(message);}
            });
            if chosen.is_none() && let Some(draft)=self.parameters.draw(ui,session,context,selected,saved_clean){
                chosen=Some(CompletionAction::Pair(draft));
            }
        });
        if response.body_returned.is_none() {
            self.model = None;
            self.parameters.clear();
        }
        if chosen.is_some() {
            self.query.clear();
            self.parameters.clear();
        }
        chosen
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;
    #[test]
    fn trained_ranker_is_small_reproducible_and_beats_prefix() {
        let m = CompletionModel::train();
        assert_eq!(
            m.bytes().unwrap(),
            CompletionModel::train().bytes().unwrap()
        );
        let r = m.benchmark();
        println!("COWORKER_COMPLETION {}", r);
        assert!(r["model_bytes"].as_u64().unwrap() < 1_048_576);
        assert!(r["top1"].as_u64().unwrap() > r["prefix_top1"].as_u64().unwrap());
        assert!(r["top3"].as_u64().unwrap() >= 25);
        let train_set = COMMANDS
            .iter()
            .flat_map(|&c| training(c).iter().map(|s| s.to_ascii_lowercase()))
            .collect::<BTreeSet<_>>();
        assert!(COMMANDS.iter().all(|&c| {
            heldout(c)
                .iter()
                .all(|s| !train_set.contains(&s.to_ascii_lowercase()))
        }));
    }
    #[test]
    fn model_export_is_repeatable_and_refuses_overwrite() {
        let dir = std::env::temp_dir().join(format!("mecha-completion-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&dir).unwrap();
        let model = dir.join("model.json");
        let report = dir.join("report.json");
        let r = train_completion(&model, &report).unwrap();
        let bytes = std::fs::read(&model).unwrap();
        let loaded: CompletionModel = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(loaded.benchmark(), r);
        assert!(train_completion(&model, &report).is_err());
        assert_eq!(std::fs::read(&model).unwrap(), bytes);
        std::fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn taught_preference_improves_known_ambiguous_completion_without_other_changes() {
        let base = CompletionModel::train();
        let context = Context::full();
        let phrase = "is the assembly structurally connected";
        assert_eq!(base.suggest(phrase, context)[0].command, Command::Assembly);
        let mut feedback = crate::coworker_feedback::FeedbackModel::default();
        feedback
            .teach(
                "is the assembly structurally connected?",
                Command::Validation,
                context,
            )
            .unwrap();
        let improved = feedback.rank(phrase, context, base.suggest(phrase, context));
        assert_eq!(improved[0].command, Command::Validation);
        let mut before = 0;
        let mut after = 0;
        for command in COMMANDS {
            for query in heldout(command) {
                let suggestions = base.suggest(query, context);
                let original = suggestions.first().map(|s| s.command);
                let adapted = feedback.rank(query, context, suggestions);
                let next = adapted.first().map(|s| s.command);
                before += usize::from(original == Some(command));
                after += usize::from(next == Some(command));
                if *query != phrase {
                    assert_eq!(original, next, "{query}");
                }
            }
        }
        for q in UNKNOWN {
            let original = base.suggest(q, context);
            let adapted = feedback.rank(q, context, original.clone());
            assert_eq!(
                original.iter().map(|s| s.command).collect::<Vec<_>>(),
                adapted.iter().map(|s| s.command).collect::<Vec<_>>()
            );
        }
        println!(
            "LOCAL_FEEDBACK known_command_prompts=36 before_top1={before} after_top1={after} unrelated_unchanged=8"
        );
        assert_eq!(after, before + 1);
    }

    #[test]
    fn context_filter_and_explicit_workbench_scope() {
        let m = CompletionModel::train();
        let mut c = Context::full();
        assert_eq!(m.suggest("URDF", c)[0].command, Command::Urdf);
        c.saved = false;
        assert!(
            !m.suggest("URDF", c)
                .iter()
                .any(|s| s.command == Command::Urdf)
        );
        c.physics = false;
        assert!(
            !m.suggest("assembly physics", c)
                .iter()
                .any(|s| s.command == Command::AssemblyPhysics)
        );
        c.locked = true;
        assert!(m.suggest("measure", c).is_empty());
        assert!(m.suggest("zzzzzz", Context::full()).is_empty());
    }
}
