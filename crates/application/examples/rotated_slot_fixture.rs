//! A repeatable imported, saved, rotated moving-plate contact qualification.
//! No existing project is changed.
use std::{error::Error, fmt::Write as _, fs, path::PathBuf};

use mecha_application::native_assembly::{AssemblySettings, CollisionMode, read_saved};
use mecha_domain::{
    AssemblyBody, AssemblyJoint, Component, ComponentKind, GeometryAsset, JointType, LengthUnit,
    ProjectDocument, ReferenceFrame, Transform, UpAxis,
};
use mecha_import::{ImportOptions, import_file};
use mecha_project::{AssetObject, ManifestExpectation, save_project_with_assets_from_checked};

use uuid::Uuid;

const fn fixture_id(tag: u128) -> Uuid {
    Uuid::from_u128(0x4d43_484c_534c_4000_8000_0000_0000_0000 | tag)
}

fn slotted_plate() -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
    use std::collections::BTreeMap;
    let x = [-0.05, 0.026, 0.034, 0.05];
    let y = [-0.05, -0.045, 0.005, 0.05];
    let z = [0.0, 0.01];
    let mut vertices = Vec::new();
    let mut indices = BTreeMap::new();
    let mut faces = Vec::new();
    let occupied = |i: i32, j: i32, k: i32| {
        k == 0 && (0..3).contains(&i) && (0..3).contains(&j) && (i != 1 || j != 1)
    };
    for i in 0..3i32 {
        for j in 0..3i32 {
            if !occupied(i, j, 0) {
                continue;
            }
            let corners: [[i32; 3]; 8] = std::array::from_fn(|v| {
                [
                    i + (v & 1) as i32,
                    j + ((v >> 1) & 1) as i32,
                    ((v >> 2) & 1) as i32,
                ]
            });
            for (di, dj, dk, quad) in [
                (-1, 0, 0, [0, 4, 6, 2]),
                (1, 0, 0, [1, 3, 7, 5]),
                (0, -1, 0, [0, 1, 5, 4]),
                (0, 1, 0, [2, 6, 7, 3]),
                (0, 0, -1, [0, 2, 3, 1]),
                (0, 0, 1, [4, 5, 7, 6]),
            ] {
                if occupied(i + di, j + dj, dk) {
                    continue;
                }
                let q = quad.map(|v| {
                    *indices.entry(corners[v]).or_insert_with(|| {
                        let [a, b, c] = corners[v].map(|v| v as usize);
                        let idx = vertices.len() as u32;
                        vertices.push([x[a], y[b], z[c]]);
                        idx
                    })
                });
                faces.extend([[q[0], q[1], q[2]], [q[0], q[2], q[3]]]);
            }
        }
    }
    (vertices, faces)
}

fn obj(points: &[[f32; 3]], faces: &[[u32; 3]], baked: bool) -> String {
    let mut out = String::from("o Fixture\n");
    let (s, c) = (std::f64::consts::PI / 6.0).sin_cos();
    for &[x, y, z] in points {
        let (x, y) = (f64::from(x), f64::from(y));
        let (x, y) = if baked {
            (c * x - s * y, s * x + c * y)
        } else {
            (x, y)
        };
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

fn make_fixture(
    directory: &std::path::Path,
    solid: bool,
    baked: bool,
) -> Result<PathBuf, Box<dyn Error>> {
    fs::create_dir(directory)?;
    let mut project = ProjectDocument::new("Rotated slotted plate");
    let (s, c) = (std::f64::consts::PI / 6.0).sin_cos();
    let (x, y) = if solid { (-0.03, 0.02) } else { (0.03, -0.02) };
    let post_pose = Transform {
        position_m: [0.4 + c * x - s * y, -0.2 + s * x + c * y, 0.0],
        ..Transform::identity()
    };
    let plate_pose = Transform {
        position_m: [0.4, -0.2, 0.12],
        rotation_xyzw: if baked {
            [0., 0., 0., 1.]
        } else {
            [
                0.,
                0.,
                (std::f64::consts::PI / 12.).sin(),
                (std::f64::consts::PI / 12.).cos(),
            ]
        },
        ..Transform::identity()
    };
    let post: [[f32; 3]; 8] = std::array::from_fn(|i| {
        [
            if i & 1 == 0 { -0.001 } else { 0.001 },
            if i & 2 == 0 { -0.001 } else { 0.001 },
            if i & 4 == 0 { 0.0 } else { 0.05 },
        ]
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
    let (points, plate_faces) = slotted_plate();
    let mut objects = Vec::new();
    add_part(
        &mut project,
        &mut objects,
        directory,
        0,
        "Post",
        obj(&post, &faces, false),
        Placement {
            pose: post_pose.clone(),
            grounded: true,
        },
    )?;
    add_part(
        &mut project,
        &mut objects,
        directory,
        1,
        "Slotted plate",
        obj(&points, &plate_faces, baked),
        Placement {
            pose: plate_pose.clone(),
            grounded: false,
        },
    )?;
    // A fixed intermediate guide keeps the plate's vertical slide independent
    // of the probe's contacts (joint endpoints themselves do not collide).
    let guide = post.map(|p| [p[0] + 0.2, p[1], p[2]]);
    add_part(
        &mut project,
        &mut objects,
        directory,
        2,
        "Slide guide",
        obj(&guide, &faces, false),
        Placement {
            pose: plate_pose.clone(),
            grounded: false,
        },
    )?;
    let a = ReferenceFrame::new(
        "Probe guide mount",
        project.bodies[0].id,
        Transform {
            position_m: std::array::from_fn(|i| plate_pose.position_m[i] - post_pose.position_m[i]),
            rotation_xyzw: plate_pose.rotation_xyzw,
            ..Transform::identity()
        },
    );
    let b = ReferenceFrame::new("Fixed guide", project.bodies[2].id, Transform::identity());
    project.joints.push(AssemblyJoint::new(
        "Fixed guide mount",
        JointType::Fixed,
        a.body_id,
        b.body_id,
        a.id,
        b.id,
    ));
    project.reference_frames.extend([a, b]);
    let a = ReferenceFrame::new("Anchor", project.bodies[2].id, Transform::identity());
    let b = ReferenceFrame::new("Slide", project.bodies[1].id, Transform::identity());
    project.joints.push(AssemblyJoint::new(
        "Vertical slide",
        JointType::Prismatic,
        a.body_id,
        b.body_id,
        a.id,
        b.id,
    ));
    project.reference_frames.extend([a, b]);
    let path = directory.join("assembly.json");
    save_project_with_assets_from_checked(
        &path,
        &project,
        &objects,
        None,
        ManifestExpectation::Missing,
    )?;
    Ok(path)
}

fn qualify(path: &std::path::Path, solid: bool) -> Result<(), Box<dyn Error>> {
    let (before, fingerprint) = mecha_project::load_project_with_fingerprint(path)?;
    let snapshot = read_saved(path, Some(&before), 0.1)?
        .with_collision_mode(CollisionMode::OrthogonalCells)?;
    let settings = AssemblySettings::from_snapshot(&snapshot, true, 0.4)?;
    let setup = path.with_file_name("settings.json");
    settings.save_new(&setup)?;
    let restored = AssemblySettings::load(&setup)?;
    let reopened = restored.apply_to(&read_saved(path, Some(&before), 0.2)?)?;
    assert_eq!(reopened.collision_mode(), CollisionMode::OrthogonalCells);
    let mut a = snapshot.start(true, 0.4)?;
    let mut b = reopened.start(restored.floor, restored.friction)?;
    for _ in 0..480 {
        a.step()?;
        b.step()?;
        assert_eq!(a.frame(), b.frame());
    }
    let z = a.frame().bodies[1].position_m[2];
    println!("saved rotated plate solid={solid} settled_z_m={z:.6} replay_ticks=480");
    if solid {
        assert!((0.045..0.055).contains(&z));
    } else {
        assert!((-0.005..0.005).contains(&z));
    }
    // An effort-limited slide target below the solid probe must not
    // teleport the saved plate through it. The clear opening can reach it.
    let mut controlled = reopened.start(restored.floor, restored.friction)?;
    let slide = mecha_simulation::assembly_3d::PositionDrive {
        target: -0.1,
        stiffness: 8000.0,
        damping: 40.0,
        max_effort: 30.0,
    };
    controlled.configure_position_drives(&[None, Some(slide)])?;
    for _ in 0..480 {
        controlled.step()?;
    }
    let frame = controlled.frame();
    let controlled_z = frame.bodies[1].position_m[2];
    let actual = frame.joint_coordinate[1];
    println!(
        "saved position controlled solid={solid} z_m={controlled_z:.6} actual_slide_m={actual:.6} contacts={} motor={:?}",
        frame.active_contacts, frame.position_drives[1]
    );
    if solid {
        assert!((0.04..0.06).contains(&controlled_z));
        assert!((actual - slide.target).abs() > 0.02);
    } else {
        assert!((0.015..0.025).contains(&controlled_z));
        assert!((actual - slide.target).abs() < 0.005);
    }
    // A timeline saved separately from CAD must reproduce the commanded
    // movement through the same verified geometry and collision mode.
    let mut timeline = mecha_application::position_timeline::PositionTimeline::new(
        &snapshot,
        &[
            None,
            Some(mecha_simulation::assembly_3d::PositionDrive {
                target: 0.0,
                ..slide
            }),
        ],
    )?;
    timeline.append(
        &snapshot,
        120,
        &[
            None,
            Some(mecha_simulation::assembly_3d::PositionDrive {
                target: -0.04,
                ..slide
            }),
        ],
    )?;
    timeline.append(&snapshot, 360, &[None, Some(slide)])?;
    timeline.append(&snapshot, 480, &[None, Some(slide)])?;
    let timeline_path = path.with_file_name("position-timeline.json");
    timeline.save_new(&snapshot, &timeline_path)?;
    let loaded =
        mecha_application::position_timeline::PositionTimeline::load(&reopened, &timeline_path)?;
    let mut a = snapshot.start(true, 0.4)?;
    let mut b = reopened.start(restored.floor, restored.friction)?;
    a.configure_position_drives(&timeline.sample_at(&snapshot, 0)?)?;
    b.configure_position_drives(&loaded.sample_at(&reopened, 0)?)?;
    let mount = mecha_simulation::virtual_imu::ImuMount::from_euler_degrees(
        1,
        [0.02, 0., 0.],
        [0., 90., 0.],
    )?;
    let mut imu_a = mecha_simulation::virtual_imu::IdealImu::new(mount)?;
    let mut imu_b = mecha_simulation::virtual_imu::IdealImu::new(mount)?;
    assert!(
        imu_a
            .observe(&a.frame())?
            .specific_force_sensor_m_s2
            .is_none()
    );
    assert!(
        imu_b
            .observe(&b.frame())?
            .specific_force_sensor_m_s2
            .is_none()
    );
    for tick in 1..=timeline.last_tick() {
        a.configure_position_drives(&timeline.sample_at(&snapshot, tick)?)?;
        b.configure_position_drives(&loaded.sample_at(&reopened, tick)?)?;
        a.step()?;
        b.step()?;
        let (af, bf) = (a.frame(), b.frame());
        assert_eq!(af, bf);
        let observed = imu_a.observe(&af)?;
        assert!(observed.specific_force_sensor_m_s2.is_some());
        assert_eq!(observed, imu_b.observe(&bf)?);
    }
    println!("saved IMU timeline solid={solid} equal_sensor_ticks=480");
    let timeline_z = a.frame().bodies[1].position_m[2];
    println!("saved timeline solid={solid} z_m={timeline_z:.6} equal_ticks=480");
    if solid {
        assert!((0.04..0.06).contains(&timeline_z));
    } else {
        assert!((0.01..0.035).contains(&timeline_z));
    }
    assert_eq!(
        mecha_project::load_project_with_fingerprint(path)?,
        (before, fingerprint)
    );
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args_os().skip(1);
    let root = PathBuf::from(
        args.next()
            .ok_or("usage: rotated_slot_fixture NEW_DIRECTORY")?,
    );
    if args.next().is_some() {
        return Err("usage: rotated_slot_fixture NEW_DIRECTORY".into());
    }
    fs::create_dir(&root)?;
    qualify(&make_fixture(&root.join("gap"), false, false)?, false)?;
    qualify(&make_fixture(&root.join("solid"), true, false)?, true)?;
    let baked = make_fixture(&root.join("baked"), false, true)?;
    let input =
        read_saved(&baked, None, 0.1)?.with_collision_mode(CollisionMode::OrthogonalCells)?;
    match input.start(true, 0.4) {
        Ok(_) => return Err("baked non-axis-aligned mesh was silently accepted".into()),
        Err(e) => {
            assert!(e.contains("non-axis-aligned triangle"), "{e}");
            println!("baked rotated mesh rejected: {e}");
        }
    }
    // It is still a valid saved assembly for an explicitly chosen hull run.
    input
        .with_collision_mode(CollisionMode::ConvexHulls)?
        .start(true, 0.4)?;
    Ok(())
}
