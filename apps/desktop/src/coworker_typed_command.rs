//! Small deterministic grammar for explicitly named CAD command parameters.
//! A draft identifies exact current occurrences; no document edits or tools run.
use crate::coworker_completion::Command;
use crate::coworker_parameters::PairDraft;
use mecha_application::DocumentSession;
use uuid::Uuid;

#[derive(Debug, PartialEq)]
enum Token {
    Word(String),
    Name(String),
}

fn tokenize(text: &str) -> Result<Vec<Token>, String> {
    let mut chars = text.chars().peekable();
    let mut tokens = Vec::new();
    while let Some(c) = chars.next() {
        if c.is_whitespace() {
            continue;
        }
        if c == '"' {
            let mut name = String::new();
            let mut closed = false;
            while let Some(c) = chars.next() {
                match c {
                    '"' => {
                        closed = true;
                        break;
                    }
                    '\\' => match chars.next() {
                        Some(c @ ('"' | '\\')) => name.push(c),
                        _ => {
                            return Err(
                                "Only escaped quote and backslash are supported in part names."
                                    .into(),
                            );
                        }
                    },
                    c => name.push(c),
                }
            }
            if !closed {
                return Err("Close the quoted part name.".into());
            }
            if name.is_empty() {
                return Err("Part name cannot be empty.".into());
            }
            if chars.peek().is_some_and(|c| !c.is_whitespace()) {
                return Err("Separate the quoted name and next argument by a space.".into());
            }
            tokens.push(Token::Name(name));
        } else {
            let mut word = String::from(c);
            while chars.peek().is_some_and(|c| !c.is_whitespace()) {
                let c = chars.next().unwrap();
                if c == '"' {
                    return Err("Separate a quoted part name with a space.".into());
                }
                word.push(c);
            }
            tokens.push(Token::Word(word));
        }
    }
    Ok(tokens)
}
fn keyword(token: Option<&Token>, expected: &str) -> bool {
    matches!(token,Some(Token::Word(word)) if word.eq_ignore_ascii_case(expected))
}
fn resolve(token: Option<&Token>, session: &DocumentSession) -> Result<Uuid, String> {
    let components = &session.document().components;
    match token {
        Some(Token::Name(name)) => {
            let folded = name.to_lowercase();
            let mut ids = components
                .iter()
                .filter(|c| c.name.to_lowercase() == folded)
                .map(|c| c.id);
            let id = ids.next().ok_or_else(|| {
                format!("No exact part named \"{name}\". Use its full name or @UUID.")
            })?;
            if ids.next().is_some() {
                return Err(format!(
                    "More than one part is named \"{name}\". Use @UUID or Suggest parts to distinguish them."
                ));
            }
            Ok(id)
        }
        Some(Token::Word(word)) if word.starts_with('@') => {
            let id = Uuid::parse_str(&word[1..]).map_err(|_| "Enter a complete @UUID.")?;
            if !components.iter().any(|c| c.id == id) {
                return Err("No occurrence with that UUID in this project.".into());
            }
            Ok(id)
        }
        _ => Err("Use a quoted exact part name or @UUID.".into()),
    }
}

fn gap_mm(tokens: &[Token]) -> Result<f64, String> {
    let (number, unit) = match tokens {
        [Token::Word(value), Token::Word(unit)] => (value.as_str(), unit.as_str()),
        [Token::Word(value)] => {
            let i = value
                .find(|c: char| c.is_ascii_alphabetic())
                .ok_or("Specify a gap unit: mm, cm, m or in.")?;
            value.split_at(i)
        }
        _ => return Err("Use a gap value followed by mm, cm, m or in.".into()),
    };
    // No exponents, signs, separators, fractions, implicit units or NaN.
    if number.is_empty()
        || !number.bytes().all(|c| c.is_ascii_digit() || c == b'.')
        || !number.bytes().any(|c| c.is_ascii_digit())
    {
        return Err("Enter a non-negative decimal clearance.".into());
    }
    let value = number
        .parse::<f64>()
        .map_err(|_| "Invalid decimal clearance.")?;
    let factor = match unit.to_ascii_lowercase().as_str() {
        "mm" => 1.,
        "cm" => 10.,
        "m" => 1000.,
        "in" => 25.4,
        _ => return Err("Supported gap units: mm, cm, m, in.".into()),
    };
    let mm = value * factor;
    if !(0.0..=10_000.0).contains(&mm) {
        return Err("Clearance must be between 0 and 10,000 mm.".into());
    }
    Ok(mm)
}

/// Only enter the typed grammar when the user opens a quoted name or @UUID
/// immediately after measure/clearance. Ordinary free text stays with the
/// classifier. Once recognized, malformed typed syntax never falls back to
/// the classifier or silently drops a gap argument.
pub(crate) fn parse(text: &str, session: &DocumentSession) -> Option<Result<PairDraft, String>> {
    let text = text.trim();
    let (verb, rest) = text.split_once(char::is_whitespace)?;
    let command = if verb.eq_ignore_ascii_case("measure") {
        Command::Measure
    } else if verb.eq_ignore_ascii_case("clearance") {
        Command::Clearance
    } else {
        return None;
    };
    let rest = rest.trim_start();
    if !rest.starts_with('"') && !rest.starts_with('@') {
        return None;
    }
    Some((|| {
        if text.len() > 256 || text.chars().any(char::is_control) {
            return Err(
                "Typed command must be at most 256 bytes with no control characters.".into(),
            );
        }
        let tokens = tokenize(rest)?;
        let a = resolve(tokens.first(), session)?;
        let mut b = None;
        let mut cursor = 1;
        if keyword(tokens.get(cursor), "to") {
            b = Some(resolve(tokens.get(cursor + 1), session)?);
            cursor += 2;
        }
        if b == Some(a) {
            return Err("Choose two distinct occurrences.".into());
        }
        let gap_mm = if command == Command::Clearance {
            if b.is_none() || !keyword(tokens.get(cursor), "gap") {
                return Err("Use clearance \"Part A\" to \"Part B\" gap 2 mm.".into());
            }
            Some(gap_mm(&tokens[cursor + 1..])?)
        } else {
            if cursor != tokens.len() {
                return Err("Use measure \"Part A\" or measure \"Part A\" to \"Part B\".".into());
            }
            None
        };
        Ok(PairDraft {
            command,
            session: session.session_id(),
            revision: session.revision(),
            parts: [Some(a), b],
            gap_mm,
        })
    })())
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{Component, ProjectDocument};
    fn fixture() -> DocumentSession {
        let mut doc = ProjectDocument::new("Typed parameters");
        doc.components = vec![
            Component::placeholder("Camera board"),
            Component::placeholder("Front windshield"),
            Component::placeholder("Clip \"A\""),
            Component::placeholder("Bolt"),
            Component::placeholder("bolt"),
        ];
        DocumentSession::new_clean(doc).unwrap()
    }
    #[test]
    fn exact_names_uuids_and_units_are_resolved_without_edits() {
        let s = fixture();
        let before = s.document().clone();
        let a = before.components[0].id;
        let b = before.components[1].id;
        for (suffix, mm) in [
            ("2 mm", 2.),
            ("0.2cm", 2.),
            ("0.002 m", 2.),
            ("0.1in", 2.54),
            ("0 mm", 0.),
        ] {
            let draft = parse(
                &format!("clearance \"Camera board\" to @{b} gap {suffix}"),
                &s,
            )
            .unwrap()
            .unwrap();
            assert_eq!(draft.parts, [Some(a), Some(b)]);
            assert!((draft.gap_mm.unwrap() - mm).abs() < 1e-12);
        }
        let measure = parse("MEASURE \"Clip \\\"A\\\"\"", &s).unwrap().unwrap();
        assert_eq!(measure.parts, [Some(before.components[2].id), None]);
        assert_eq!(measure.gap_mm, None);
        assert_eq!(s.document(), &before);
        assert!(!s.is_dirty());
    }
    #[test]
    fn malformed_or_ambiguous_arguments_do_not_fall_back_or_guess() {
        let s = fixture();
        for q in [
            "measure \"Bolt\"",
            "measure \"Camera\"",
            "measure \"Camera board",
            "measure @not-a-uuid",
            "measure \"Camera board\" to \"Camera board\"",
            "measure \"Camera board\" gap 1 mm",
            "clearance \"Camera board\"",
            "clearance \"Camera board\" to \"Front windshield\" gap 2",
            "clearance \"Camera board\" to \"Front windshield\" gap -2 mm",
            "clearance \"Camera board\" to \"Front windshield\" gap 1e3 mm",
            "clearance \"Camera board\" to \"Front windshield\" gap 11 m",
            "clearance \"Camera board\" to \"Front windshield\" gap 0.1 feet",
            "clearance \"Camera board\" to \"Front windshield\" gap 2 mm extra",
        ] {
            assert!(parse(q, &s).unwrap().is_err(), "{q}");
        }
        assert!(parse("measure the board size", &s).is_none());
        assert!(parse("clearance", &s).is_none());
        let id = s.document().components[3].id;
        assert_eq!(
            parse(&format!("measure @{id}"), &s).unwrap().unwrap().parts[0],
            Some(id)
        );
    }
}
