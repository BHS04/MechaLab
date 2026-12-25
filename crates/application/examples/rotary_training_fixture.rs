//! Generate a saved benchtop hinge or coupled serial arm for rotary training.
use std::{error::Error, fmt::Write as _, fs, path::PathBuf};

use mecha_application::native_assembly::{AssemblySettings, read_saved};
use mecha_domain::{
    AssemblyBody, AssemblyJoint, Component, ComponentKind, GeometryAsset, JointLimits, JointType,
    LengthUnit, ProjectDocument, ReferenceFrame, Transform, UpAxis,
};
use mecha_import::{ImportOptions, import_file};
use mecha_project::{AssetObject, ManifestExpectation, save_project_with_assets_from_checked};

use uuid::Uuid;

const fn fixture_id(tag: u128) -> Uuid {
    Uuid::from_u128(0x4d43_484c_4849_4000_8000_0000_0000_0000 | tag)
}

fn obj(points: &[[f32; 3]], faces: &[[u32; 3]]) -> String {
    let mut out = String::from("o Fixture\n");
    for &[x, y, z] in points {
        let (x, y) = (f64::from(x), f64::from(y));
        writeln!(out, "v {x:.10} {y:.10} {z:.10}").unwrap();
    }
    for &[a, b, c] in faces {
        writeln!(out, "f {} {} {}", a + 1, b + 1, c + 1).unwrap();
    }
    out
}

struct Placement {
    pose: Transform,
    grounded: bool,
}

fn add_part(
    project: &mut ProjectDocument,
    objects: &mut Vec<AssetObject>,
    directory: &std::path::Path,
    id: u128,
    name: &str,
    source_obj: String,
    placement: Placement,
) -> Result<(), Box<dyn Error>> {
    let filename = format!("part-{id}.obj");
    let from = directory.join(&filename);
    fs::write(&from, source_obj)?;
    let mut imported = import_file(
        &from,
        ImportOptions {
            source_unit: LengthUnit::Meter,
            source_up_axis: UpAxis::Z,
        },
    )?;
    if imported.parts.len() != 1 {
        return Err("expected one part per fixture OBJ".into());
    }
    let part = imported.parts.pop().ok_or("missing OBJ mesh")?;
    if part.transform != Transform::identity() {
        return Err("the OBJ did not retain its local frame".into());
    }
    let source = AssetObject::from_bytes(imported.source_bytes);
    let mesh = AssetObject::from_bytes(part.mesh_bytes);
    project.geometry_assets.push(GeometryAsset {
        id: fixture_id(10 + id),
        name: name.to_owned(),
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
    let mut component = Component::placeholder(name.to_owned());
    component.id = fixture_id(20 + id);
    component.kind = ComponentKind::Part;
    component.transform = placement.pose;
    component.geometry_asset_id = Some(fixture_id(10 + id));
    let mut member = AssemblyBody::new(name.to_owned(), component.id, placement.grounded);
    member.id = fixture_id(30 + id);

    project.components.push(component);
    project.bodies.push(member);
    Ok(())
}

fn block(min: [f32; 3], max: [f32; 3]) -> String {
    let points: [[f32; 3]; 8] = std::array::from_fn(|i| {
        std::array::from_fn(|a| if i & (1 << a) == 0 { min[a] } else { max[a] })
    });
    let faces = [
        [0, 2, 3],
        [0, 3, 1],
        [4, 5, 7],
        [4, 7, 6],
        [0, 1, 5],
        [0, 5, 4],
        [2, 6, 7],
        [2, 7, 3],
        [0, 4, 6],
        [0, 6, 2],
        [1, 3, 7],
        [1, 7, 5],
    ];
    obj(&points, &faces)
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args_os().skip(1);
    let dir = PathBuf::from(
        args.next()
            .ok_or("usage: rotary_training_fixture NEW_DIRECTORY [--coupled|--urdf-mixed]")?,
    );
    let (coupled, mixed) = match args.next() {
        None => (false, false),
        Some(v) if v == "--coupled" => (true, false),
        Some(v) if v == "--urdf-mixed" => (true, true),
        _ => return Err("Expected optional --coupled or --urdf-mixed".into()),
    };
    if args.next().is_some() {
        return Err("Unexpected arguments".into());
    }
    fs::create_dir(&dir)?;
    let mut project = ProjectDocument::new(if mixed {
        "Benchtop reversed hinge and slide fixture"
    } else if coupled {
        "Benchtop coupled rotary training arm"
    } else {
        "Benchtop rotary training hinge"
    });
    let mut objects = Vec::new();
    add_part(
        &mut project,
        &mut objects,
        &dir,
        0,
        "Fixed base",
        block([-0.04, -0.04, -0.02], [0.04, 0.04, 0.02]),
        Placement {
            pose: Transform::identity(),
            grounded: true,
        },
    )?;
    add_part(
        &mut project,
        &mut objects,
        &dir,
        1,
        "Rotating arm",
        block([0., -0.012, -0.008], [0.12, 0.012, 0.008]),
        Placement {
            pose: Transform {
                position_m: [0., 0., 0.08],
                ..Transform::identity()
            },
            grounded: false,
        },
    )?;
    let a = ReferenceFrame::new(
        "Base pivot",
        project.bodies[0].id,
        Transform {
            position_m: [0., 0., 0.08],
            ..Transform::identity()
        },
    );
    let b = ReferenceFrame::new("Arm pivot", project.bodies[1].id, Transform::identity());
    project.joints.push(AssemblyJoint::new(
        "Bench hinge",
        JointType::Revolute,
        a.body_id,
        b.body_id,
        a.id,
        b.id,
    ));
    project.reference_frames.extend([a, b]);
    if coupled {
        add_part(
            &mut project,
            &mut objects,
            &dir,
            2,
            "Second arm",
            block([-0.012, 0.018, -0.008], [0.012, 0.16, 0.008]),
            Placement {
                pose: Transform {
                    position_m: [0.12, 0., 0.105],
                    ..Transform::identity()
                },
                grounded: false,
            },
        )?;
        let a = ReferenceFrame::new(
            "Distal pivot",
            project.bodies[1].id,
            Transform {
                position_m: [0.12, 0., 0.025],
                ..Transform::identity()
            },
        );
        let b = ReferenceFrame::new(
            "Second arm pivot",
            project.bodies[2].id,
            Transform::identity(),
        );
        project.joints.push(AssemblyJoint::new(
            "Distal hinge",
            JointType::Revolute,
            a.body_id,
            b.body_id,
            a.id,
            b.id,
        ));
        project.reference_frames.extend([a, b]);
    }
    if mixed {
        // Distal carriage slides in the arm's local X direction, safely above
        // the first arm. Reverse both authored edges to exercise URDF sign.
        let rotation = [
            0.,
            std::f64::consts::FRAC_1_SQRT_2,
            0.,
            std::f64::consts::FRAC_1_SQRT_2,
        ];
        project.reference_frames[2].transform.rotation_xyzw = rotation;
        project.reference_frames[3].transform.rotation_xyzw = rotation;
        project.joints[1].kind = JointType::Prismatic;
        project.joints[1].name = "Distal slide".into();
        project.joints[1].limits = Some(JointLimits {
            minimum: -0.03,
            maximum: 0.03,
        });
        for j in &mut project.joints {
            std::mem::swap(&mut j.body_a_id, &mut j.body_b_id);
            std::mem::swap(&mut j.frame_a_id, &mut j.frame_b_id);
        }
    }
    let path = dir.join("assembly.json");
    save_project_with_assets_from_checked(
        &path,
        &project,
        &objects,
        None,
        ManifestExpectation::Missing,
    )?;
    let snapshot = read_saved(&path, None, 0.1)?;
    AssemblySettings::from_snapshot(&snapshot, false, 0.4)?.save_new(&dir.join("settings.json"))?;
    println!("Saved rotary training fixture: {}", path.display());
    Ok(())
}
