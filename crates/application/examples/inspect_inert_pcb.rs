//! Verify the recorded inert board's source/STEP identity and exercise the
//! actual MechaLab native STEP importer. This does not check electrical safety.
use std::{error::Error, fs, path::PathBuf};

use mecha_import::{ImportOptions, import_file_with_assembly};
use mecha_project::sha256_hex;
use serde_json::{Value, json};

const USAGE: &str = "usage: inspect_inert_pcb FIXTURE_DIRECTORY";
const MAX_FILE_BYTES: u64 = 4 * 1024 * 1024;

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args_os().skip(1);
    let folder = PathBuf::from(args.next().ok_or(USAGE)?);
    if args.next().is_some() {
        return Err(USAGE.into());
    }
    let read = |name: &str| -> Result<Vec<u8>, Box<dyn Error>> {
        use std::io::Read;
        let path = folder.join(name);
        let mut bytes = Vec::new();
        fs::File::open(path)?
            .take(MAX_FILE_BYTES + 1)
            .read_to_end(&mut bytes)?;
        if bytes.len() as u64 > MAX_FILE_BYTES {
            return Err(format!("oversized PCB file {name}").into());
        }
        Ok(bytes)
    };
    let board_sha = sha256_hex(&read("inert-rover-board.kicad_pcb")?);
    let step_sha = sha256_hex(&read("inert-rover-board.step")?);
    let meta: Value = serde_json::from_slice(&read("inert-rover-metadata.json")?)?;
    let provenance: Value = serde_json::from_slice(&read("inert-rover-step-provenance.json")?)?;
    if meta["source"]["boardSha256"].as_str() != Some(board_sha.as_str())
        || provenance["sourceBoardSha256"].as_str() != Some(board_sha.as_str())
        || provenance["geometrySha256"].as_str() != Some(step_sha.as_str())
        || meta["geometry"]["outline"]["kind"].as_str() != Some("source-edge-cuts-bounds-only")
    {
        return Err("board, STEP, and metadata provenance do not match".into());
    }
    let (imported, assembly) = import_file_with_assembly(
        &folder.join("inert-rover-board.step"),
        ImportOptions::default(),
    )?;
    if imported.parts.is_empty() || assembly.is_none() || imported.source_sha256 != step_sha {
        return Err("expected verified native STEP geometry with assembly metadata".into());
    }
    println!(
        "{}",
        serde_json::to_string_pretty(&json!({
            "schema": "mechalab.inert-pcb-inspection.v1",
            "board_sha256": board_sha,
            "step_sha256": step_sha,
            "native_geometry_imported": true,
            "visual_part_count": imported.parts.len(),
            "board_outline_bounds": meta["geometry"]["outline"],
            "assigned_pad_nets": meta["connectivity"],
            "limits": "substrate mesh import and recorded pad-net labels only; no schematic, continuity, certification or assembly placement"
        }))?
    );
    Ok(())
}
