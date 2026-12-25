//! Explicit, local few-shot completion feedback. No implicit command logging,
//! project identifiers, automatic persistence, network access or execution.
use crate::coworker_completion::{Command, Context, Suggestion, feats, normalize};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    io::{Read, Write},
    path::Path,
};

const FORMAT: &str = "mechalab_coworker_feedback_v1";
const MAX_EXAMPLES: usize = 64;
const MAX_BYTES: usize = 64 * 1024;
const NEAR_THRESHOLD: f64 = 0.84;
const NEAR_MARGIN: f64 = 0.08;

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
struct Example {
    phrase: String,
    command: Command,
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Profile {
    format: String,
    examples: Vec<Example>,
}

struct Learned {
    example: Example,
    features: BTreeMap<String, f64>,
}

#[derive(Default)]
pub(crate) struct FeedbackModel {
    learned: Vec<Learned>,
}

fn canonical(text: &str) -> Option<String> {
    if text.len() > 256 || text.chars().any(char::is_control) {
        return None;
    }
    let phrase = text
        .split_whitespace()
        .collect::<Vec<_>>()
        .join(" ")
        .to_ascii_lowercase();
    if phrase.len() < 2 || feats(&phrase).is_empty() {
        return None;
    }
    Some(phrase)
}
fn vector(phrase: &str) -> BTreeMap<String, f64> {
    let mut v = feats(phrase);
    for weight in v.values_mut() {
        *weight = weight.sqrt();
    }
    normalize(&mut v);
    v
}

impl FeedbackModel {
    pub(crate) fn len(&self) -> usize {
        self.learned.len()
    }
    pub(crate) fn clear(&mut self) {
        self.learned.clear();
    }
    pub(crate) fn teach(
        &mut self,
        phrase: &str,
        command: Command,
        context: Context,
    ) -> Result<(), String> {
        if !command.eligible(context) {
            return Err("Choose an available workbench.".into());
        }
        let phrase = canonical(phrase)
            .ok_or("Enter a useful phrase of 2–256 bytes without control characters.")?;
        if let Some(old) = self.learned.iter_mut().find(|e| e.example.phrase == phrase) {
            old.example.command = command;
            return Ok(());
        }
        if self.learned.len() >= MAX_EXAMPLES {
            return Err(
                "64 learned phrases already present. Forget one before teaching more.".into(),
            );
        }
        self.learned.push(Learned {
            features: vector(&phrase),
            example: Example { phrase, command },
        });
        Ok(())
    }

    /// Exact, explicitly taught aliases may recover a previously abstained
    /// query. Near matches can only reorder the existing eligible top three,
    /// never expand weak or unknown results or override a close conflicting
    /// label. No model output invokes a workbench.
    pub(crate) fn rank(
        &self,
        phrase: &str,
        context: Context,
        mut base: Vec<Suggestion>,
    ) -> Vec<Suggestion> {
        if self.learned.is_empty() {
            return base;
        }
        let Some(phrase) = canonical(phrase) else {
            return base;
        };
        if let Some(exact) = self.learned.iter().find(|e| e.example.phrase == phrase) {
            let command = exact.example.command;
            if !command.eligible(context) {
                return vec![];
            }
            base.retain(|s| s.command != command);
            base.insert(
                0,
                Suggestion {
                    command,
                    score: 1.0,
                },
            );
            base.truncate(3);
            return base;
        }
        if base.is_empty() {
            return base;
        }
        let q = vector(&phrase);
        let mut scores = BTreeMap::<Command, f64>::new();
        for entry in &self.learned {
            let similarity = q
                .iter()
                .map(|(f, w)| w * entry.features.get(f).copied().unwrap_or(0.))
                .sum::<f64>();
            scores
                .entry(entry.example.command)
                .and_modify(|s| *s = s.max(similarity))
                .or_insert(similarity);
        }
        let mut scores = scores.into_iter().collect::<Vec<_>>();
        scores.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
        let Some(&(best, score)) = scores.first() else {
            return base;
        };
        let runner = scores.get(1).map_or(0., |s| s.1);
        if score >= NEAR_THRESHOLD
            && score - runner >= NEAR_MARGIN
            && best.eligible(context)
            && let Some(index) = base.iter().position(|s| s.command == best)
        {
            let chosen = base.remove(index);
            base.insert(0, chosen);
        }
        base
    }

    fn profile(&self) -> Profile {
        Profile {
            format: FORMAT.into(),
            examples: self.learned.iter().map(|e| e.example.clone()).collect(),
        }
    }
    fn decode(bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() > MAX_BYTES {
            return Err("Feedback profile exceeds 64 KiB.".into());
        }
        let profile: Profile = serde_json::from_slice(bytes).map_err(|e| e.to_string())?;
        if profile.format != FORMAT || profile.examples.len() > MAX_EXAMPLES {
            return Err("Unsupported or oversized feedback profile.".into());
        }
        let mut learned = Vec::<Learned>::new();
        for example in profile.examples {
            if canonical(&example.phrase).as_deref() != Some(example.phrase.as_str())
                || learned.iter().any(|e| e.example.phrase == example.phrase)
            {
                return Err("Invalid or duplicate feedback phrase.".into());
            }
            learned.push(Learned {
                features: vector(&example.phrase),
                example,
            });
        }
        Ok(Self { learned })
    }
    pub(crate) fn save_new(&self, path: &Path) -> Result<(), String> {
        let bytes = serde_json::to_vec_pretty(&self.profile()).map_err(|e| e.to_string())?;
        if bytes.len() > MAX_BYTES {
            return Err("Feedback profile exceeds 64 KiB.".into());
        }
        let mut file = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)
            .map_err(|e| e.to_string())?;
        if let Err(e) = file.write_all(&bytes).and_then(|_| file.sync_all()) {
            drop(file);
            let _ = std::fs::remove_file(path);
            return Err(e.to_string());
        }
        Ok(())
    }
    pub(crate) fn load(path: &Path) -> Result<Self, String> {
        let file = std::fs::File::open(path).map_err(|e| e.to_string())?;
        if !file.metadata().map_err(|e| e.to_string())?.is_file() {
            return Err("Choose a regular profile file.".into());
        }
        let mut bytes = Vec::new();
        file.take(MAX_BYTES as u64 + 1)
            .read_to_end(&mut bytes)
            .map_err(|e| e.to_string())?;
        Self::decode(&bytes)
    }
    pub(crate) fn examples(&self) -> impl Iterator<Item = (&str, Command)> {
        self.learned
            .iter()
            .map(|e| (e.example.phrase.as_str(), e.example.command))
    }
    pub(crate) fn forget(&mut self, index: usize) {
        if index < self.learned.len() {
            self.learned.remove(index);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::coworker_completion::CompletionModel;
    fn context() -> Context {
        Context {
            locked: false,
            saved: true,
            components: true,
            sketches: true,
            physics: true,
        }
    }
    fn cmds(s: Vec<Suggestion>) -> Vec<Command> {
        s.into_iter().map(|s| s.command).collect()
    }
    #[test]
    fn explicit_alias_corrects_base_abstention_and_conflicting_label() {
        let base = CompletionModel::train();
        let c = context();
        let mut feedback = FeedbackModel::default();
        assert!(base.suggest("zzzzzz", c).is_empty());
        feedback.teach("  zzzzzz  ", Command::Clearance, c).unwrap();
        assert_eq!(
            cmds(feedback.rank("ZZZZZZ", c, base.suggest("ZZZZZZ", c))),
            vec![Command::Clearance]
        );
        feedback.teach("zzzzzz", Command::Measure, c).unwrap();
        assert_eq!(feedback.len(), 1);
        assert_eq!(
            feedback.rank("zzzzzz", c, vec![])[0].command,
            Command::Measure
        );
        let mut locked = c;
        locked.locked = true;
        assert!(feedback.rank("zzzzzz", locked, vec![]).is_empty());
        assert!(
            feedback
                .teach("new alias", Command::Measure, locked)
                .is_err()
        );
        feedback.forget(0);
        assert!(feedback.rank("zzzzzz", c, vec![]).is_empty());
    }
    #[test]
    fn near_match_only_reranks_eligible_existing_options_and_abstains_on_conflict() {
        let mut f = FeedbackModel::default();
        let c = context();
        let phrase = "check assembly structural connectivity";
        f.teach(phrase, Command::Validation, c).unwrap();
        let near = "check assembly structural connectivities";
        let options = vec![
            Suggestion {
                command: Command::Assembly,
                score: 0.5,
            },
            Suggestion {
                command: Command::Validation,
                score: 0.4,
            },
        ];
        assert_eq!(
            f.rank(near, c, options.clone())[0].command,
            Command::Validation
        );
        assert!(f.rank(near, c, vec![]).is_empty());
        assert_eq!(
            f.rank("weather tomorrow", c, options.clone())[0].command,
            Command::Assembly
        );
        f.teach(
            "check assembly structural connectivitie",
            Command::Assembly,
            c,
        )
        .unwrap();
        assert_eq!(
            f.rank(near, c, options.clone())[0].command,
            Command::Assembly
        );
        let mut unavailable = c;
        unavailable.components = false;
        assert!(f.rank(phrase, unavailable, vec![]).is_empty());
    }
    #[test]
    fn explicit_profile_round_trip_and_bounds() {
        let dir = std::env::temp_dir().join(format!("mecha-feedback-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("profile.json");
        let mut f = FeedbackModel::default();
        for i in 0..MAX_EXAMPLES {
            f.teach(&format!("my alias {i}"), Command::Sketch, context())
                .unwrap();
        }
        assert!(f.teach("extra alias", Command::Sketch, context()).is_err());
        assert!(f.teach("bad\nphrase", Command::Sketch, context()).is_err());
        f.save_new(&path).unwrap();
        let bytes = std::fs::read(&path).unwrap();
        assert!(bytes.len() < MAX_BYTES);
        assert!(f.save_new(&path).is_err());
        let loaded = FeedbackModel::load(&path).unwrap();
        assert_eq!(
            loaded.examples().collect::<Vec<_>>(),
            f.examples().collect::<Vec<_>>()
        );
        assert_eq!(
            loaded.rank("my alias 42", context(), vec![])[0].command,
            Command::Sketch
        );
        assert!(FeedbackModel::decode(&vec![b' '; MAX_BYTES + 1]).is_err());
        let duplicate = Profile {
            format: FORMAT.into(),
            examples: vec![f.learned[0].example.clone(), f.learned[0].example.clone()],
        };
        assert!(FeedbackModel::decode(&serde_json::to_vec(&duplicate).unwrap()).is_err());
        assert_eq!(std::fs::read(&path).unwrap(), bytes);
        f.clear();
        assert_eq!(f.len(), 0);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
