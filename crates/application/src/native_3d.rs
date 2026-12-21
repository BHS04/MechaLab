//! Build a native simulation snapshot from explicitly chosen saved bodies.
use mecha_domain::ProjectDocument;
use mecha_simulation::native_3d::{Setup, World};

use crate::{
    saved_rover_bench::{RoverBodies, SavedRoverBenchPlan, SimplifiedRoverMassAndShape},
    sketch_placement::resolve_rigid_component_transform,
};

/// Uses the saved axle locations and validates endpoint/frame identity. Mass,
/// tyre shape, chassis collision envelope and circuit are explicit assumptions.
pub fn bind_saved(
    document: &ProjectDocument,
    ids: RoverBodies,
    mut setup: Setup,
) -> Result<World, String> {
    let plan = SavedRoverBenchPlan::bind(
        document,
        ids,
        SimplifiedRoverMassAndShape {
            chassis_mass_kg: setup.chassis_kg,
            chassis_half_length_m: setup.chassis_half_m[0],
            chassis_half_height_m: setup.chassis_half_m[2],
            wheel_mass_kg: setup.wheel_kg,
            wheel_radius_m: setup.wheel_radius_m,
            friction: setup.friction,
        },
    )
    .map_err(|err| format!("Unsupported CAD binding: {err}"))?;
    let body = document
        .bodies
        .iter()
        .find(|entry| entry.id == ids.chassis_body)
        .ok_or("selected chassis not found")?;
    setup.start_m = resolve_rigid_component_transform(document, body.component_id)
        .map_err(|err| err.to_string())?
        .translation_m;
    let span = plan.config.axle_half_spacing_m;
    let drop = plan.config.axle_drop_m;
    setup.axles_m = [[-span, 0.0, -drop], [span, 0.0, -drop]];
    World::new(setup).map_err(str::to_owned)
}
