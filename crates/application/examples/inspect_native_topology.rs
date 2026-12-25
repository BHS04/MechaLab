//! Inspect a saved native feature result without a GUI or mesh reconstruction.
//! cargo run -p mecha-application --features truck-kernel --example inspect_native_topology -- PROJECT.json FEATURE_UUID

use mecha_application::{TruckKernel, native_topology::NativeTopologyReview};
use mecha_geometry::topology::{TopologyAddress, TopologyKind};
use std::{error::Error, path::PathBuf};
use uuid::Uuid;

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args_os().skip(1);
    let path = PathBuf::from(args.next().ok_or("expected project manifest path")?);
    let id = args.next().ok_or("expected feature UUID")?;
    let id = Uuid::parse_str(id.to_str().ok_or("feature UUID must be UTF-8")?)?;
    if args.next().is_some() {
        return Err("unexpected argument".into());
    }
    let document = mecha_project::load_project(&path)?;
    let asset_id = document
        .extrude_features
        .iter()
        .find(|f| f.id == id)
        .and_then(|f| f.result_geometry_asset_id)
        .ok_or("no result asset for feature")?;
    let (_, object) = mecha_project::load_project_generated_geometry_brep(&path, asset_id)?;
    let kernel = TruckKernel::new();
    let review = NativeTopologyReview::inspect(&document, id, &object, &kernel)?;
    for (shell_index, shell) in review.catalog().shells.iter().enumerate() {
        println!(
            "Shell {shell_index}: {} vertices, {} edges, {} faces",
            shell.vertices_m.len(),
            shell.edges.len(),
            shell.faces.len()
        );
        for (index, face) in shell.faces.iter().enumerate() {
            let reference = review.reference(
                &document,
                TopologyAddress {
                    shell: u32::try_from(shell_index)?,
                    kind: TopologyKind::Face,
                    index: u32::try_from(index)?,
                },
            )?;
            println!(
                "  Face {index}: {:?}, {} wires, {}",
                face.surface,
                face.wires.len(),
                serde_json::to_string(&reference)?
            );
        }
    }
    Ok(())
}
