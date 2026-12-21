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

/// Dimension collision proxies from verified, version-matched CAD sidecars.
/// Mesh bounds do not establish rigid material or exact self-interference.
pub fn bind_verified_meshes(
    path: &std::path::Path,
    document: &ProjectDocument,
    ids: RoverBodies,
    mut setup: Setup,
) -> Result<World, String> {
    use mecha_geometry::canonical_mesh::{MeshDecodeLimits, decode_canonical_mesh};
    use std::collections::BTreeSet;

    let (saved, sha) = mecha_project::load_project_with_fingerprint(path)
        .map_err(|error| format!("Cannot verify saved geometry: {error}"))?;
    if saved != *document {
        return Err(
            "The open CAD document differs from disk. Save or reopen it before binding geometry."
                .into(),
        );
    }
    let component = |body_id| {
        document
            .bodies
            .iter()
            .find(|b| b.id == body_id)
            .and_then(|body| {
                document
                    .components
                    .iter()
                    .find(|c| c.id == body.component_id)
            })
            .ok_or_else(|| format!("Body {body_id} has no saved CAD component."))
    };
    let chassis = component(ids.chassis_body)?;
    let rear = component(ids.rear_wheel_body)?;
    let front = component(ids.front_wheel_body)?;
    for wheel in [rear, front] {
        let rigid = resolve_rigid_component_transform(document, wheel.id)
            .map_err(|error| error.to_string())?;
        let [x, y, z] = rigid.transform_vector([0.0, 1.0, 0.0]);
        if x.abs() > 1.0e-6 || z.abs() > 1.0e-6 || (y.abs() - 1.0).abs() > 1.0e-6 {
            return Err(
                "A wheel's local Y must align with the saved axle to infer its cylinder.".into(),
            );
        }
    }
    let asset = |component: &mecha_domain::Component| {
        component.geometry_asset_id.ok_or_else(|| {
            format!(
                "{} has no saved mesh for collision dimensions.",
                component.name
            )
        })
    };
    let [c_asset, r_asset, f_asset] = [asset(chassis)?, asset(rear)?, asset(front)?];
    let keys: Vec<_> = [c_asset, r_asset, f_asset]
        .into_iter()
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    let meshes = mecha_project::load_selected_mesh_snapshot(path, &sha, &keys, 8 * 1024 * 1024)
        .map_err(|error| format!("Cannot verify the selected collision meshes: {error}"))?;
    let limits = MeshDecodeLimits {
        vertices: 150_000,
        indices: 750_000,
    };
    let mut chassis_half = None;
    let mut rear_shape = None;
    let mut front_shape = None;
    for (asset, object) in keys.into_iter().zip(meshes) {
        let mesh =
            decode_canonical_mesh(&object.object.bytes, limits).map_err(|err| err.to_string())?;
        if mesh.positions_m.len() as u64 != object.vertex_count
            || mesh.indices.len() as u64 != object.index_count
        {
            return Err("Verified mesh counts do not match the saved asset.".into());
        }
        let [a, b, c] = mesh
            .positions_m
            .iter()
            .fold([0.0_f64; 3], |[a, b, c], &[x, y, z]| {
                [
                    a.max(f64::from(x).abs()),
                    b.max(f64::from(y).abs()),
                    c.max(f64::from(z).abs()),
                ]
            });
        if asset == c_asset {
            chassis_half = Some([a, b, c]);
        }
        if asset == r_asset || asset == f_asset {
            let radius = mesh
                .positions_m
                .iter()
                .map(|&[x, _, z]| f64::from(x).hypot(f64::from(z)))
                .fold(0.0_f64, f64::max);
            let shape = [radius, b];
            if asset == r_asset {
                rear_shape = Some(shape);
            }
            if asset == f_asset {
                front_shape = Some(shape);
            }
        }
    }
    setup.chassis_half_m = chassis_half.ok_or("chassis dimensions missing")?;
    let [r, w] = rear_shape.ok_or("rear dimensions missing")?;
    let [fr, fw] = front_shape.ok_or("front dimensions missing")?;
    if (r - fr).abs() > 1.0e-5 || (w - fw).abs() > 1.0e-5 {
        return Err(
            "This native scene requires both wheel collision envelopes to be the same size.".into(),
        );
    }
    setup.wheel_radius_m = r.max(fr);
    setup.wheel_half_width_m = w.max(fw);
    bind_saved(document, ids, setup)
}
