//! Author a saved copy of the bounded planar demo from local OBJ primitives,
//! reopen its verified sidecars, and qualify its native physics.
use std::{error::Error, fmt::Write as _, fs, path::PathBuf};

use mecha_application::native_assembly::{
    AssemblySettings, CollisionMode, check_four_bar_fixture, four_bar_demo, read_saved,
};
use mecha_domain::{
    AssemblyBody, AssemblyJoint, Component, ComponentKind, GeometryAsset, JointType, LengthUnit,
    ProjectDocument, ReferenceFrame, Transform, UpAxis,
};
use mecha_import::{ImportOptions, import_file};
use mecha_project::{AssetObject, ManifestExpectation, save_project_with_assets_from_checked};
use mecha_simulation::{assembly_3d::BoxProxy, native_3d::Pose};
use uuid::Uuid;

const fn fixture_id(tag: u128) -> Uuid {
    Uuid::from_u128(0x4d43_484c_3442_4000_8000_0000_0000_0000 | tag)
}

fn transform(pose: Pose) -> Transform {
    Transform {
        position_m: pose.position_m,
        rotation_xyzw: pose.rotation_xyzw,
        ..Transform::identity()
    }
}

fn box_obj(b: BoxProxy) -> String {
    let mut out = String::from("o Link\n");
    for i in 0..8 {
        let [x, y, z] = std::array::from_fn(|axis| {
            b.center_m[axis]
                + if i & (1 << axis) == 0 {
                    -b.half_m[axis]
                } else {
                    b.half_m[axis]
                }
        });
        writeln!(out, "v {x:.9} {y:.9} {z:.9}").expect("string write");
    }
    for [a, b, c] in [
        [1, 3, 4],
        [1, 4, 2],
        [5, 6, 8],
        [5, 8, 7],
        [1, 2, 6],
        [1, 6, 5],
        [3, 7, 8],
        [3, 8, 4],
        [1, 5, 7],
        [1, 7, 3],
        [2, 4, 8],
        [2, 8, 6],
    ] {
        writeln!(out, "f {a} {b} {c}").expect("string write");
    }
    out
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args_os().skip(1);
    let directory = PathBuf::from(args.next().ok_or("usage: four_bar_fixture NEW_DIRECTORY")?);
    if args.next().is_some() {
        return Err("usage: four_bar_fixture NEW_DIRECTORY".into());
    }
    // Never overwrite an existing user file or directory.
    fs::create_dir(&directory)?;
    let src = directory.join("source");
    fs::create_dir(&src)?;
    let path = directory.join("planar-four-bar.json");
    let demo = four_bar_demo();
    let mut project = ProjectDocument::new("Planar four-bar");
    project.project_id = fixture_id(1);
    project.created_at_unix_ms = 1_700_000_000_000;
    let mut objects = Vec::new();
    for (i, body) in demo.bodies.iter().enumerate() {
        let id = i as u128;
        let filename = format!("link-{i}.obj");
        let from = src.join(&filename);
        fs::write(
            &from,
            box_obj(body.input.collider.ok_or("demo needs a box")?),
        )?;
        let mut imported = import_file(
            &from,
            ImportOptions {
                source_unit: LengthUnit::Meter,
                source_up_axis: UpAxis::Z,
            },
        )?;
        if imported.parts.len() != 1 {
            return Err("expected one part per four-bar OBJ".into());
        }
        let part = imported.parts.pop().ok_or("missing OBJ mesh")?;
        if part.transform != Transform::identity()
            || part.vertex_count != 8
            || part.index_count != 36
        {
            return Err("the OBJ did not retain the expected box mesh and local frame".into());
        }
        let source = AssetObject::from_bytes(imported.source_bytes);
        let mesh = AssetObject::from_bytes(part.mesh_bytes);
        project.geometry_assets.push(GeometryAsset {
            id: fixture_id(10 + id),
            name: body.name.clone(),
            source_file_name: filename,
            source_format: imported.format,
            source_sha256: source.sha256.clone(),
            source_byte_length: source.bytes.len() as u64,
            mesh_sha256: mesh.sha256.clone(),
            mesh_byte_length: mesh.bytes.len() as u64,
            brep_sha256: None,
            brep_byte_length: None,
            brep_kernel_id: None,
            brep_format: None,
            brep_kernel_version: None,
            vertex_count: part.vertex_count,
            index_count: part.index_count,
            source_unit: imported.source_unit,
            source_up_axis: imported.source_up_axis,
            importer: imported.importer,
            importer_version: imported.importer_version,
            warnings: imported.warnings.into_iter().chain(part.warnings).collect(),
            face_appearances: part.face_appearances,
            cylindrical_features: Vec::new(),
        });
        objects.extend([source, mesh]);
        let mut component = Component::placeholder(body.name.clone());
        component.id = fixture_id(20 + id);
        component.kind = ComponentKind::Part;
        component.transform = transform(body.input.pose);
        component.geometry_asset_id = Some(fixture_id(10 + id));
        let mut member = AssemblyBody::new(
            body.name.clone(),
            component.id,
            body.input.mass_kg.is_none(),
        );
        member.id = fixture_id(30 + id);
        project.components.push(component);
        project.bodies.push(member);
    }
    for (i, (label, joint)) in demo.joints.iter().enumerate() {
        let mut frames = std::array::from_fn::<_, 2, _>(|e| {
            let member = &project.bodies[joint.endpoints[e]];
            ReferenceFrame::new(
                format!("{label} – {}", member.name),
                member.id,
                transform(joint.frames[e]),
            )
        });
        for (e, frame) in frames.iter_mut().enumerate() {
            frame.id = fixture_id(40 + (2 * i + e) as u128);
        }
        let [a, b] = frames;
        let mut j = AssemblyJoint::new(
            label.clone(),
            JointType::Revolute,
            a.body_id,
            b.body_id,
            a.id,
            b.id,
        );
        j.id = fixture_id(50 + i as u128);
        project.joints.push(j);
        project.reference_frames.extend([a, b]);
    }
    save_project_with_assets_from_checked(
        &path,
        &project,
        &objects,
        None,
        ManifestExpectation::Missing,
    )?;
    let report = check_four_bar_fixture(&path)?;
    println!(
        "MECHALAB_SAVED_FOUR_BAR result=ok max_pin_error_m={:.9} max_rocker_error_rad={:.9} max_hinge_gap_m={:.9} max_off_plane_m={:.9}",
        report.max_pin_error_m,
        report.max_rocker_error_rad,
        report.max_anchor_gap_m,
        report.max_off_plane_m
    );
    // Verify different assumed masses on a real, reopened CAD snapshot.
    // This must not change persisted geometry, body identity or the manifest.
    let (before, fingerprint) = mecha_project::load_project_with_fingerprint(&path)?;
    let input = read_saved(&path, Some(&before), 0.5)?;
    if input.bodies.iter().any(|body| {
        body.preview
            .as_ref()
            .is_none_or(|mesh| mesh.source_triangles != 12 || mesh.sampled())
    }) {
        return Err("verified saved CAD mesh preview was not retained".into());
    }
    let mut masses: Vec<_> = input.bodies.iter().map(|body| body.input.mass_kg).collect();
    masses[2] = Some(0.75);
    let revised = input.with_body_masses(&masses)?;
    if revised.saved_sha256.as_deref() != Some(fingerprint.as_str())
        || revised.bodies[2].input.mass_kg != Some(0.75)
        || input.bodies[2].input.mass_kg != Some(0.5)
        || revised
            .bodies
            .iter()
            .zip(&input.bodies)
            .any(|(a, b)| a.id != b.id)
    {
        return Err("mass override did not preserve saved snapshot identity".into());
    }
    let mut world = revised.start(true, 0.6)?;
    for _ in 0..24 {
        world.step()?;
    }
    // Save a reusable settings file, reload the CAD with a deliberately
    // different default mass, and verify that the applied setup reproduces
    // the original simulation. The drive is explicitly selected anew.
    let settings_path = directory.join("assembly-settings.json");
    let settings = AssemblySettings::from_snapshot(&revised, true, 0.42)?;
    settings.save_new(&settings_path)?;
    let restored = AssemblySettings::load(&settings_path)?;
    let reopened = read_saved(&path, Some(&before), 1.0)?;
    let restored_input = restored.apply_to(&reopened)?;
    let mut first_run = revised.start(settings.floor, settings.friction)?;
    let mut second_run = restored_input.start(restored.floor, restored.friction)?;
    first_run.configure_drive(Some(0), 2.0)?;
    second_run.configure_drive(Some(0), 2.0)?;
    for _ in 0..120 {
        first_run.step()?;
        second_run.step()?;
        if first_run.frame() != second_run.frame() {
            return Err("loaded settings did not reproduce the original trace".into());
        }
    }
    println!("MECHALAB_SAVED_SETTINGS result=ok equal_ticks=120");
    println!("MECHALAB_SAVED_CAD_PREVIEW result=ok bodies=4 triangles=48");
    // A separate opt-in hull run uses the complete verified saved vertices.
    // It is not equivalent to a box run and gets its own setup file.
    let hull_input = revised.with_convex_hulls(true)?;
    let hull_settings_path = directory.join("assembly-hull-settings.json");
    AssemblySettings::from_snapshot(&hull_input, true, 0.42)?.save_new(&hull_settings_path)?;
    let hull_settings = AssemblySettings::load(&hull_settings_path)?;
    let restored_hull = hull_settings.apply_to(&reopened)?;
    if !restored_hull.convex_hulls || restored_input.convex_hulls {
        return Err("hull/box collision mode was not preserved by settings".into());
    }
    let mut a = hull_input.start(true, 0.42)?;
    let mut b = restored_hull.start(hull_settings.floor, hull_settings.friction)?;
    a.configure_drive(Some(0), 2.0)?;
    b.configure_drive(Some(0), 2.0)?;
    for _ in 0..120 {
        a.step()?;
        b.step()?;
        if a.frame() != b.frame() {
            return Err("hull settings replay differed".into());
        }
    }
    println!("MECHALAB_SAVED_HULL_SETTINGS result=ok equal_ticks=120");
    // Grounded triangle geometry is retained from the verified sidecar, while
    // moving bodies still use convex hulls. Preserve the mixed mode on replay.
    let fixed_mesh = revised.with_collision_mode(CollisionMode::FixedMeshes)?;
    let fixed_setup_path = directory.join("assembly-fixed-mesh-settings.json");
    AssemblySettings::from_snapshot(&fixed_mesh, true, 0.42)?.save_new(&fixed_setup_path)?;
    let fixed_settings = AssemblySettings::load(&fixed_setup_path)?;
    let restored_fixed = fixed_settings.apply_to(&reopened)?;
    if restored_fixed.collision_mode() != CollisionMode::FixedMeshes
        || restored_hull.collision_mode() != CollisionMode::ConvexHulls
        || restored_input.collision_mode() != CollisionMode::Boxes
    {
        return Err("fixed mesh mode was not preserved independently of legacy settings".into());
    }
    let mut a = fixed_mesh.start(true, 0.42)?;
    let mut b = restored_fixed.start(fixed_settings.floor, fixed_settings.friction)?;
    a.configure_drive(Some(0), 2.0)?;
    b.configure_drive(Some(0), 2.0)?;
    for _ in 0..120 {
        a.step()?;
        b.step()?;
        if a.frame() != b.frame() {
            return Err("fixed mesh settings replay differed".into());
        }
    }
    println!("MECHALAB_SAVED_FIXED_MESH_SETTINGS result=ok equal_ticks=120");
    let compound = revised.with_collision_mode(CollisionMode::MovingCompounds)?;
    let compound_path = directory.join("assembly-compound-settings.json");
    AssemblySettings::from_snapshot(&compound, true, 0.42)?.save_new(&compound_path)?;
    let compound_settings = AssemblySettings::load(&compound_path)?;
    let restored = compound_settings.apply_to(&reopened)?;
    if restored.collision_mode() != CollisionMode::MovingCompounds {
        return Err("compound mode not preserved".into());
    }
    let mut a = compound.start(true, 0.42)?;
    let mut b = restored.start(compound_settings.floor, compound_settings.friction)?;
    a.configure_drive(Some(0), 2.0)?;
    b.configure_drive(Some(0), 2.0)?;
    for _ in 0..120 {
        a.step()?;
        b.step()?;
        if a.frame() != b.frame() {
            return Err("compound settings replay differed".into());
        }
    }
    println!("MECHALAB_SAVED_COMPOUND_SETTINGS result=ok equal_ticks=120");
    let decomposed = revised.with_collision_mode(CollisionMode::ApproximateDecomposition)?;
    let decomp_path = directory.join("assembly-decomposition-settings.json");
    AssemblySettings::from_snapshot(&decomposed, true, 0.42)?.save_new(&decomp_path)?;
    let decomp_settings = AssemblySettings::load(&decomp_path)?;
    let restored = decomp_settings.apply_to(&reopened)?;
    if restored.collision_mode() != CollisionMode::ApproximateDecomposition {
        return Err("decomposition mode not preserved".into());
    }
    let mut a = decomposed.start(true, 0.42)?;
    let mut b = restored.start(decomp_settings.floor, decomp_settings.friction)?;
    a.configure_drive(Some(0), 2.0)?;
    b.configure_drive(Some(0), 2.0)?;
    for _ in 0..120 {
        a.step()?;
        b.step()?;
        if a.frame() != b.frame() {
            return Err("decomposition settings replay differed".into());
        }
    }
    println!("MECHALAB_SAVED_DECOMPOSITION_SETTINGS result=ok equal_ticks=120");
    let orthogonal = revised.with_collision_mode(CollisionMode::OrthogonalCells)?;
    let ortho_path = directory.join("assembly-orthogonal-settings.json");
    AssemblySettings::from_snapshot(&orthogonal, true, 0.42)?.save_new(&ortho_path)?;
    let ortho_settings = AssemblySettings::load(&ortho_path)?;
    let restored = ortho_settings.apply_to(&reopened)?;
    if restored.collision_mode() != CollisionMode::OrthogonalCells {
        return Err("orthogonal mode not preserved".into());
    }
    let mut a = orthogonal.start(true, 0.42)?;
    let mut b = restored.start(ortho_settings.floor, ortho_settings.friction)?;
    a.configure_drive(Some(0), 2.0)?;
    b.configure_drive(Some(0), 2.0)?;
    for _ in 0..120 {
        a.step()?;
        b.step()?;
        if a.frame() != b.frame() {
            return Err("orthogonal settings replay differed".into());
        }
    }
    println!("MECHALAB_SAVED_ORTHOGONAL_SETTINGS result=ok equal_ticks=120");
    for snapshot in [
        &revised,
        &hull_input,
        &fixed_mesh,
        &compound,
        &decomposed,
        &orthogonal,
    ] {
        let mut first = snapshot.start(true, 0.42)?;
        let initial = first.frame();
        first.configure_drive(Some(0), 2.0)?;
        let mut trace = Vec::new();
        for _ in 0..24 {
            first.step()?;
            trace.push(first.frame());
        }
        let masses: Vec<_> = snapshot
            .bodies
            .iter()
            .map(|body| body.input.mass_kg)
            .collect();
        let mut replay = first.restart(&masses, true, 0.42)?;
        if replay.frame() != initial {
            return Err("cached restart retained prior state".into());
        }
        replay.configure_drive(Some(0), 2.0)?;
        for sample in trace {
            replay.step()?;
            if replay.frame() != sample {
                return Err("cached restart replay differed".into());
            }
        }
        if first.frame() != replay.frame() {
            return Err("cached restart modified original world".into());
        }
    }
    println!("MECHALAB_SAVED_CACHED_RESTART result=ok modes=6 equal_ticks=24");
    let (after, after_fingerprint) = mecha_project::load_project_with_fingerprint(&path)?;
    if before != after || fingerprint != after_fingerprint {
        return Err("simulation unexpectedly changed the saved assembly".into());
    }
    println!(
        "MECHALAB_SAVED_MASS result=ok coupler_kg=0.75 ticks={} source_unchanged=true",
        world.frame().ticks
    );
    Ok(())
}
