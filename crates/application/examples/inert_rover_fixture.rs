//! Generate a reproducible unarmed, inert two-wheel rover project fixture.
//!
//! Workspace usage after copying into crates/application/examples:
//! cargo run -p mecha-application --example inert_rover_fixture -- OUTPUT_DIR
//!
//! OUTPUT_DIR must not exist. Its parent must exist. The result contains
//! inert-rover.json, its .assets directory, and the original authored OBJ
//! inputs under source/. No existing project is modified. The original OBJ
//! sources remain available for inspection; the verified sidecar is
//! sufficient for reopening, independent of those extra copies.
//!
//! The geometry is purely visual: an open channel chassis and reused solid
//! wheel preview mesh. It adds no controls, collision/contact constraints,
//! actuation, drive signals, tools, or external connections.

use mecha_application::validate_project_mating_frames;
use mecha_domain::{
    AssemblyBody, AssemblyJoint, Component, ComponentAppearance, ComponentKind, GeometryAsset,
    JointType, LengthUnit, ProjectDocument, ReferenceFrame, Transform, UpAxis,
};
use mecha_import::{ImportOptions, import_file};
use mecha_kinematics::MatingFrameTolerance;
use mecha_project::{
    AssetObject, ManifestExpectation, load_project, load_project_geometry_mesh,
    save_project_with_assets_from_checked, validate_project,
};
use std::error::Error;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use uuid::Uuid;

type FixtureError = Box<dyn Error>;

const MANIFEST_NAME: &str = "inert-rover.json";
const FIXTURE_CREATED_UNIX_MS: u64 = 1_700_000_000_000;
const CHASSIS_HEIGHT_M: f64 = 0.25;
const AXLE_HALF_SPACING_M: f64 = 0.20;
const AXLE_DROP_M: f64 = 0.08;

const fn id(tag: u128) -> Uuid {
    Uuid::from_u128(0x4d4c_524f_5645_4000_8000_0000_0000_0000 | tag)
}

pub const PROJECT_ID: Uuid = id(1);
pub const CHASSIS_COMPONENT: Uuid = id(2);
pub const FRONT_WHEEL_COMPONENT: Uuid = id(3);
pub const REAR_WHEEL_COMPONENT: Uuid = id(4);
pub const GROUND_COMPONENT: Uuid = id(5);
pub const CHASSIS_MESH: Uuid = id(10);
pub const WHEEL_MESH: Uuid = id(11);
pub const CHASSIS_BODY: Uuid = id(20);
pub const FRONT_WHEEL_BODY: Uuid = id(21);
pub const REAR_WHEEL_BODY: Uuid = id(22);
pub const GROUND_BODY: Uuid = id(23);
pub const FRONT_AXLE_JOINT: Uuid = id(40);
pub const REAR_AXLE_JOINT: Uuid = id(41);

#[derive(Default)]
struct ObjMesh {
    /// Integer micrometers, so authored OBJ values do not depend on
    /// transcendental approximations or floating-point print rounding.
    points: Vec<[i32; 3]>,
    triangles: Vec<[usize; 3]>,
}

impl ObjMesh {
    fn append_box(&mut self, min: [i32; 3], max: [i32; 3]) {
        let [x0, y0, z0] = min;
        let [x1, y1, z1] = max;
        let base = self.points.len();
        self.points.extend([
            [x0, y0, z0],
            [x1, y0, z0],
            [x1, y1, z0],
            [x0, y1, z0],
            [x0, y0, z1],
            [x1, y0, z1],
            [x1, y1, z1],
            [x0, y1, z1],
        ]);
        self.triangles.extend(
            [
                [0, 2, 1],
                [0, 3, 2],
                [4, 5, 6],
                [4, 6, 7],
                [0, 1, 5],
                [0, 5, 4],
                [1, 2, 6],
                [1, 6, 5],
                [2, 3, 7],
                [2, 7, 6],
                [3, 0, 4],
                [3, 4, 7],
            ]
            .map(|triangle| triangle.map(|corner| base + corner)),
        );
    }

    fn chassis() -> Self {
        let mut mesh = Self::default();
        // Full length 0.56 m; the raised deck and off-center rails leave a
        // clearance pocket for both centered wheels. These are visual meshes.
        mesh.append_box([-280_000, -140_000, 48_000], [280_000, 140_000, 60_000]);
        mesh.append_box([-280_000, -140_000, -60_000], [280_000, -85_000, 48_000]);
        mesh.append_box([-280_000, 85_000, -60_000], [280_000, 140_000, 48_000]);
        mesh
    }

    fn wheel() -> Self {
        // One regular 16-sided approximation to a 120 mm radius cylinder.
        // The two occurrences reuse it, with local axle along +Y.
        const RING: [[i32; 2]; 16] = [
            [120_000, 0],
            [110_866, 45_922],
            [84_853, 84_853],
            [45_922, 110_866],
            [0, 120_000],
            [-45_922, 110_866],
            [-84_853, 84_853],
            [-110_866, 45_922],
            [-120_000, 0],
            [-110_866, -45_922],
            [-84_853, -84_853],
            [-45_922, -110_866],
            [0, -120_000],
            [45_922, -110_866],
            [84_853, -84_853],
            [110_866, -45_922],
        ];
        let mut mesh = Self::default();
        let count = RING.len();
        for y in [-30_000, 30_000] {
            mesh.points.extend(RING.map(|[x, z]| [x, y, z]));
        }
        let front_cap = mesh.points.len();
        mesh.points.extend([[0, -30_000, 0], [0, 30_000, 0]]);
        for i in 0..count {
            let j = (i + 1) % count;
            mesh.triangles.extend([
                [front_cap, i, j],
                [front_cap + 1, count + j, count + i],
                [i, count + i, count + j],
                [i, count + j, j],
            ]);
        }
        mesh
    }

    fn to_obj(&self, name: &str) -> String {
        fn metres(micrometres: i32) -> String {
            let sign = if micrometres < 0 { "-" } else { "" };
            let absolute = micrometres.unsigned_abs();
            format!("{sign}{}.{:06}", absolute / 1_000_000, absolute % 1_000_000)
        }
        let mut source = format!("# MechaLab inert visual fixture, metres, +Z up\no {name}\n");
        for &[x, y, z] in &self.points {
            writeln!(source, "v {} {} {}", metres(x), metres(y), metres(z)).unwrap();
        }
        for &[a, b, c] in &self.triangles {
            writeln!(source, "f {} {} {}", a + 1, b + 1, c + 1).unwrap();
        }
        source
    }
}

fn stage_mesh(
    source_path: &Path,
    asset_id: Uuid,
    mesh: ObjMesh,
    name: &str,
) -> Result<(GeometryAsset, [AssetObject; 2]), FixtureError> {
    fs::write(source_path, mesh.to_obj(name))?;
    let mut imported = import_file(
        source_path,
        ImportOptions {
            source_unit: LengthUnit::Meter,
            source_up_axis: UpAxis::Z,
        },
    )?;
    if imported.parts.len() != 1
        || imported.source_unit != LengthUnit::Meter
        || imported.source_up_axis != UpAxis::Z
    {
        return Err("authored fixture source did not import as one Z-up SI visual part".into());
    }
    let part = imported.parts.pop().expect("verified one part");
    if part.transform != Transform::identity()
        || part.index_count as usize != mesh.triangles.len() * 3
    {
        return Err("fixture source import changed the coordinate frame or triangle count".into());
    }
    let source = AssetObject::from_bytes(imported.source_bytes);
    if source.sha256 != imported.source_sha256 {
        return Err("fixture source digest disagrees with import result".into());
    }
    let object = AssetObject::from_bytes(part.mesh_bytes);
    let asset = GeometryAsset {
        id: asset_id,
        name: name.to_owned(),
        source_file_name: source_path
            .file_name()
            .and_then(|v| v.to_str())
            .ok_or("fixture OBJ filename must be UTF-8")?
            .to_owned(),
        source_format: imported.format,
        source_sha256: source.sha256.clone(),
        source_byte_length: source.bytes.len() as u64,
        mesh_sha256: object.sha256.clone(),
        mesh_byte_length: object.bytes.len() as u64,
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
    };
    Ok((asset, [source, object]))
}

const fn translated(position_m: [f64; 3]) -> Transform {
    Transform {
        position_m,
        ..Transform::identity()
    }
}

fn axle_frame(id: Uuid, name: &str, body_id: Uuid, position_m: [f64; 3]) -> ReferenceFrame {
    let h = std::f64::consts::FRAC_1_SQRT_2;
    ReferenceFrame {
        id,
        name: name.to_owned(),
        body_id,
        // MechaLab revolute spin is frame-local +Z; rotate it to project +Y.
        transform: Transform {
            position_m,
            rotation_xyzw: [-h, 0.0, 0.0, h],
            ..Transform::identity()
        },
    }
}

fn author_assembly(meshes: Vec<GeometryAsset>) -> ProjectDocument {
    let mut project = ProjectDocument::new("Inert rover fixture");
    project.project_id = PROJECT_ID;
    project.created_at_unix_ms = FIXTURE_CREATED_UNIX_MS;
    project.geometry_assets = meshes;

    project.components.push(Component {
        id: CHASSIS_COMPONENT,
        name: "Chassis assembly".to_owned(),
        kind: ComponentKind::Assembly,
        transform: translated([0.0, 0.0, CHASSIS_HEIGHT_M]),
        parent_component_id: None,
        geometry_asset_id: Some(CHASSIS_MESH),
        appearance: Some(ComponentAppearance {
            base_color_srgba: [0.20, 0.54, 0.70, 1.0],
        }),
    });
    project.bodies.push(AssemblyBody {
        id: CHASSIS_BODY,
        name: "Chassis".to_owned(),
        component_id: CHASSIS_COMPONENT,
        grounded: false,
    });
    project.components.push(Component {
        id: GROUND_COMPONENT,
        name: "Ground datum (no visual mesh)".to_owned(),
        kind: ComponentKind::Reference,
        transform: Transform::identity(),
        parent_component_id: None,
        geometry_asset_id: None,
        appearance: None,
    });
    project.bodies.push(AssemblyBody {
        id: GROUND_BODY,
        name: "Ground datum".to_owned(),
        component_id: GROUND_COMPONENT,
        grounded: true,
    });
    project.reference_frames.push(ReferenceFrame {
        id: id(34),
        name: "Project Z=0 reference".to_owned(),
        body_id: GROUND_BODY,
        transform: Transform::identity(),
    });
    // No fixed or artificial kinematic joint ties the chassis to the ground.
    for (side, index, component_id, body_id, joint_id, x) in [
        (
            "Front",
            0_u128,
            FRONT_WHEEL_COMPONENT,
            FRONT_WHEEL_BODY,
            FRONT_AXLE_JOINT,
            AXLE_HALF_SPACING_M,
        ),
        (
            "Rear",
            1_u128,
            REAR_WHEEL_COMPONENT,
            REAR_WHEEL_BODY,
            REAR_AXLE_JOINT,
            -AXLE_HALF_SPACING_M,
        ),
    ] {
        let axle_position = [x, 0.0, -AXLE_DROP_M];
        project.components.push(Component {
            id: component_id,
            name: format!("{side} wheel"),
            kind: ComponentKind::Part,
            transform: translated(axle_position),
            parent_component_id: Some(CHASSIS_COMPONENT),
            geometry_asset_id: Some(WHEEL_MESH),
            appearance: Some(ComponentAppearance {
                base_color_srgba: [0.18, 0.19, 0.22, 1.0],
            }),
        });
        project.bodies.push(AssemblyBody {
            id: body_id,
            name: format!("{side} wheel"),
            component_id,
            grounded: false,
        });
        let chassis_frame = id(30 + index * 2);
        let wheel_frame = id(31 + index * 2);
        project.reference_frames.extend([
            axle_frame(
                chassis_frame,
                &format!("{side} axle on chassis"),
                CHASSIS_BODY,
                axle_position,
            ),
            axle_frame(
                wheel_frame,
                &format!("{side} axle on wheel"),
                body_id,
                [0.0; 3],
            ),
        ]);
        project.joints.push(AssemblyJoint {
            id: joint_id,
            name: format!("{side} axle"),
            kind: JointType::Revolute,
            body_a_id: CHASSIS_BODY,
            body_b_id: body_id,
            frame_a_id: chassis_frame,
            frame_b_id: wheel_frame,
            limits: None,
        });
    }
    project
}

fn verify_mating_frames(project: &ProjectDocument) -> Result<(), FixtureError> {
    let frames =
        validate_project_mating_frames(project, MatingFrameTolerance::new(1.0e-8, 1.0e-8))?;
    if frames.len() != 2 || frames.iter().any(|frame| !frame.report.is_compatible()) {
        return Err("fixture axle mating frames do not coincide and align".into());
    }
    Ok(())
}

pub fn write_fixture(output_dir: &Path) -> Result<PathBuf, FixtureError> {
    // Refuse to replace an existing project or follow an existing output link.
    fs::create_dir(output_dir)?;
    let source_dir = output_dir.join("source");
    fs::create_dir(&source_dir)?;
    let (chassis_mesh, [chassis_source, chassis_object]) = stage_mesh(
        &source_dir.join("chassis.obj"),
        CHASSIS_MESH,
        ObjMesh::chassis(),
        "Chassis",
    )?;
    let (wheel_mesh, [wheel_source, wheel_object]) = stage_mesh(
        &source_dir.join("wheel.obj"),
        WHEEL_MESH,
        ObjMesh::wheel(),
        "Wheel",
    )?;
    let project = author_assembly(vec![chassis_mesh, wheel_mesh]);
    validate_project(&project)?;
    verify_mating_frames(&project)?;
    let manifest = output_dir.join(MANIFEST_NAME);
    let objects = [chassis_source, chassis_object, wheel_source, wheel_object];
    save_project_with_assets_from_checked(
        &manifest,
        &project,
        &objects,
        None,
        ManifestExpectation::Missing,
    )?;

    // Reopen from disk and check the authored identity graph and both
    // independently verified display objects. Source and mesh SHA-256/size
    // checks are part of the public project loader.
    let reopened = load_project(&manifest)?;
    let component_links = |document: &ProjectDocument| {
        document
            .components
            .iter()
            .map(|c| (c.id, c.parent_component_id, c.geometry_asset_id))
            .collect::<Vec<_>>()
    };
    if reopened.project_id != project.project_id
        || reopened.created_at_unix_ms != FIXTURE_CREATED_UNIX_MS
        || reopened.geometry_assets != project.geometry_assets
        || reopened.bodies != project.bodies
        || reopened.joints != project.joints
        || component_links(&reopened) != component_links(&project)
    {
        return Err("fixture identity, asset, or joint graph changed after reopen".into());
    }
    verify_mating_frames(&reopened)?;
    for (asset, object) in [(CHASSIS_MESH, &objects[1]), (WHEEL_MESH, &objects[3])] {
        if load_project_geometry_mesh(&manifest, asset)?.1 != *object {
            return Err("fixture mesh differs from the saved sidecar after reopen".into());
        }
    }
    Ok(manifest)
}

fn main() -> Result<(), FixtureError> {
    let mut args = std::env::args_os().skip(1);
    let output_dir = PathBuf::from(args.next().ok_or("usage: inert_rover_fixture OUTPUT_DIR")?);
    if args.next().is_some() {
        return Err("usage: inert_rover_fixture OUTPUT_DIR".into());
    }
    let manifest = write_fixture(&output_dir)?;
    println!("Wrote and reopened {}", manifest.display());
    println!(
        "Visual: chassis root {CHASSIS_COMPONENT}; front {FRONT_WHEEL_COMPONENT}; rear {REAR_WHEEL_COMPONENT}"
    );
    println!(
        "Bodies: chassis {CHASSIS_BODY}; front {FRONT_WHEEL_BODY}; rear {REAR_WHEEL_BODY}; ground {GROUND_BODY}"
    );
    println!("Revolute axles: front {FRONT_AXLE_JOINT}; rear {REAR_AXLE_JOINT}");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    struct TempDir(PathBuf);

    impl TempDir {
        fn new() -> Self {
            let path = std::env::temp_dir().join(format!("mecha-inert-fixture-{}", Uuid::new_v4()));
            fs::create_dir(&path).unwrap();
            Self(path)
        }
    }

    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn two_independent_saves_are_byte_reproducible_and_have_verified_meshes() {
        let temp = TempDir::new();
        let one = write_fixture(&temp.0.join("first")).unwrap();
        let two = write_fixture(&temp.0.join("second")).unwrap();
        assert_eq!(fs::read(&one).unwrap(), fs::read(&two).unwrap());
        for mesh_id in [CHASSIS_MESH, WHEEL_MESH] {
            assert_eq!(
                load_project_geometry_mesh(&one, mesh_id).unwrap().1,
                load_project_geometry_mesh(&two, mesh_id).unwrap().1,
            );
        }
        let project = load_project(&one).unwrap();
        assert_eq!(
            project
                .bodies
                .iter()
                .filter(|b| b.grounded)
                .map(|b| b.id)
                .collect::<Vec<_>>(),
            [GROUND_BODY]
        );
        assert_eq!(
            project.joints.iter().map(|j| j.kind).collect::<Vec<_>>(),
            [JointType::Revolute; 2]
        );
        assert!(
            project
                .joints
                .iter()
                .all(|j| j.body_a_id == CHASSIS_BODY && j.body_b_id != GROUND_BODY)
        );
    }

    #[test]
    fn refuses_to_overwrite_existing_output_directory() {
        let temp = TempDir::new();
        let directory = temp.0.join("mine");
        fs::create_dir(&directory).unwrap();
        fs::write(directory.join(MANIFEST_NAME), "old data").unwrap();
        assert!(write_fixture(&directory).is_err());
        assert_eq!(
            fs::read_to_string(directory.join(MANIFEST_NAME)).unwrap(),
            "old data"
        );
    }
}
