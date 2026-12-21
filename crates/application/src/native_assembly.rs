//! Verified CAD-to-native-assembly snapshot. This does not write to the CAD model.
use std::{
    collections::{BTreeSet, HashMap},
    path::Path,
};

use mecha_domain::{JointType, ProjectDocument, Transform};
use mecha_geometry::canonical_mesh::{MeshDecodeLimits, decode_canonical_mesh};
use mecha_simulation::{
    assembly_3d::{AssemblyWorld, Body, BoxProxy, Joint, JointKind, MAX_BODIES, MAX_JOINTS},
    native_3d::Pose,
};

use crate::sketch_placement::{RigidTransform, resolve_rigid_component_transform};

#[derive(Clone, Debug)]
pub struct NamedBody {
    pub name: String,
    pub id: Option<uuid::Uuid>,
    pub input: Body,
}

#[derive(Clone, Debug)]
pub struct AssemblySnapshot {
    pub bodies: Vec<NamedBody>,
    pub joints: Vec<(String, Joint)>,
    pub saved_sha256: Option<String>,
}

impl AssemblySnapshot {
    pub fn start(&self, floor: bool, friction: f64) -> Result<AssemblyWorld, String> {
        let bodies: Vec<_> = self.bodies.iter().map(|body| body.input).collect();
        let joints: Vec<_> = self.joints.iter().map(|(_, input)| *input).collect();
        AssemblyWorld::new(&bodies, &joints, floor, friction)
    }
}

fn sim_pose(t: RigidTransform) -> Pose {
    Pose {
        position_m: t.translation_m,
        rotation_xyzw: t.rotation_xyzw,
    }
}

pub fn read_saved(
    path: &Path,
    expected: Option<&ProjectDocument>,
    moving_mass_kg: f64,
) -> Result<AssemblySnapshot, String> {
    if !(0.025..=250.0).contains(&moving_mass_kg) {
        return Err("Specify a mass between 0.025 and 250 kg per moving body.".into());
    }
    let (doc, sha) = mecha_project::load_project_with_fingerprint(path)
        .map_err(|err| format!("Cannot load the saved assembly: {err}"))?;
    if expected.is_some_and(|other| *other != doc) {
        return Err("Save or reopen the current CAD before creating a physics snapshot.".into());
    }
    if doc.bodies.is_empty() || doc.bodies.len() > MAX_BODIES || doc.joints.len() > MAX_JOINTS {
        return Err(format!(
            "Native assembly preview supports 1–{MAX_BODIES} bodies and at most {MAX_JOINTS} joints."
        ));
    }
    let components: HashMap<_, _> = doc.components.iter().map(|c| (c.id, c)).collect();
    let body_indices: HashMap<_, _> = doc
        .bodies
        .iter()
        .enumerate()
        .map(|(i, b)| (b.id, i))
        .collect();
    let frames: HashMap<_, _> = doc.reference_frames.iter().map(|f| (f.id, f)).collect();
    let bindings = doc
        .bodies
        .iter()
        .map(|body| {
            let component = components
                .get(&body.component_id)
                .ok_or("missing body component")?;
            if !body.grounded && component.geometry_asset_id.is_none() {
                return Err(format!(
                    "Moving body {} needs a saved mesh for its collision bounds.",
                    body.name
                ));
            }
            Ok(component.geometry_asset_id)
        })
        .collect::<Result<Vec<_>, String>>()?;
    let keys: Vec<_> = bindings
        .iter()
        .flatten()
        .copied()
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    let mesh_data = mecha_project::load_selected_mesh_snapshot(path, &sha, &keys, 12 * 1024 * 1024)
        .map_err(|err| format!("Cannot verify assembly collision meshes: {err}"))?;
    let mut proxies = HashMap::new();
    for (key, asset) in keys.into_iter().zip(mesh_data) {
        let caps = MeshDecodeLimits {
            vertices: 180_000,
            indices: 900_000,
        };
        let mesh =
            decode_canonical_mesh(&asset.object.bytes, caps).map_err(|err| err.to_string())?;
        if mesh.positions_m.len() as u64 != asset.vertex_count
            || mesh.indices.len() as u64 != asset.index_count
        {
            return Err(format!(
                "Saved mesh metadata disagrees with the asset {key}."
            ));
        }
        let (mut min, mut max) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for point in mesh.positions_m {
            for axis in 0..3 {
                let v = f64::from(point[axis]);
                min[axis] = min[axis].min(v);
                max[axis] = max[axis].max(v);
            }
        }
        if (0..3).any(|axis| {
            !min[axis].is_finite() || !max[axis].is_finite() || max[axis] - min[axis] < 0.001
        }) {
            return Err(format!(
                "Asset {key} needs verified 3D bounds with at least 1 mm thickness on each axis."
            ));
        }
        proxies.insert(
            key,
            BoxProxy {
                center_m: std::array::from_fn(|i| (min[i] + max[i]) / 2.0),
                half_m: std::array::from_fn(|i| (max[i] - min[i]) / 2.0),
            },
        );
    }
    let mut bodies = Vec::with_capacity(doc.bodies.len());
    for (b, key) in doc.bodies.iter().zip(bindings) {
        let placement = resolve_rigid_component_transform(&doc, b.component_id)
            .map_err(|err| err.to_string())?;
        bodies.push(NamedBody {
            id: Some(b.id),
            name: b.name.clone(),
            input: Body {
                pose: sim_pose(placement),
                mass_kg: (!b.grounded).then_some(moving_mass_kg),
                collider: key.map(|id| proxies[&id]),
            },
        });
    }
    let mut joints = Vec::with_capacity(doc.joints.len());
    for j in doc.joints {
        let limits = j.limits.as_ref().map(|v| [v.minimum, v.maximum]);
        let kind = match j.kind {
            JointType::Fixed => JointKind::Fixed,
            JointType::Revolute => JointKind::Revolute { radians: limits },
            JointType::Prismatic => JointKind::Prismatic { metres: limits },
            other => {
                return Err(format!(
                    "{} uses {other:?}; native assembly preview only handles fixed, revolute and prismatic joints.",
                    j.name
                ));
            }
        };
        let frame = |id, body| {
            let f = frames.get(&id).ok_or("missing joint frame")?;
            if f.body_id != body {
                return Err("joint frame belongs to a different body");
            }
            RigidTransform::from_transform(&f.transform)
                .map(sim_pose)
                .map_err(|_| "invalid rigid joint frame")
        };
        joints.push((
            j.name,
            Joint {
                endpoints: [body_indices[&j.body_a_id], body_indices[&j.body_b_id]],
                frames: [
                    frame(j.frame_a_id, j.body_a_id)?,
                    frame(j.frame_b_id, j.body_b_id)?,
                ],
                kind,
            },
        ));
    }
    Ok(AssemblySnapshot {
        bodies,
        joints,
        saved_sha256: Some(sha),
    })
}

/// A no-file, non-rover demonstration of all three supported joints.
pub fn demo() -> AssemblySnapshot {
    let pose = |position_m| {
        sim_pose(RigidTransform {
            translation_m: position_m,
            ..RigidTransform::IDENTITY
        })
    };
    let box_ = |name: &str, position_m, mass_kg, half_m| NamedBody {
        name: name.into(),
        id: None,
        input: Body {
            pose: pose(position_m),
            mass_kg,
            collider: Some(BoxProxy {
                center_m: [0.0; 3],
                half_m,
            }),
        },
    };
    let hinge = |position_m| {
        sim_pose(
            RigidTransform::from_transform(&Transform {
                position_m,
                rotation_xyzw: [
                    -std::f64::consts::FRAC_1_SQRT_2,
                    0.0,
                    0.0,
                    std::f64::consts::FRAC_1_SQRT_2,
                ],
                scale: [1.0; 3],
            })
            .expect("constant normalized hinge"),
        )
    };
    let slider = |position_m| {
        sim_pose(RigidTransform {
            translation_m: position_m,
            rotation_xyzw: [
                0.0,
                std::f64::consts::FRAC_1_SQRT_2,
                0.0,
                std::f64::consts::FRAC_1_SQRT_2,
            ],
        })
    };
    AssemblySnapshot {
        bodies: vec![
            box_(
                "Grounded beam",
                [0.0, 0.0, 0.85],
                None,
                [0.62, 0.045, 0.055],
            ),
            box_(
                "Fixed bracket",
                [0.0, 0.0, 0.68],
                Some(1.0),
                [0.065, 0.07, 0.09],
            ),
            box_(
                "Revolute arm",
                [0.21, 0.0, 0.51],
                Some(0.8),
                [0.17, 0.045, 0.045],
            ),
            box_(
                "Prismatic slide",
                [-0.32, 0.0, 0.99],
                Some(0.4),
                [0.07, 0.04, 0.04],
            ),
        ],
        joints: vec![
            (
                "Bracket mount".into(),
                Joint {
                    endpoints: [0, 1],
                    frames: [pose([0.0, 0.0, -0.09]), pose([0.0, 0.0, 0.08])],
                    kind: JointKind::Fixed,
                },
            ),
            (
                "Arm hinge".into(),
                Joint {
                    endpoints: [1, 2],
                    frames: [hinge([0.05, 0.0, -0.17]), hinge([-0.16, 0.0, 0.0])],
                    kind: JointKind::Revolute {
                        radians: Some([-1.0, 1.2]),
                    },
                },
            ),
            (
                "Slide travel".into(),
                Joint {
                    endpoints: [0, 3],
                    frames: [slider([-0.32, 0.0, 0.14]), slider([0.0; 3])],
                    kind: JointKind::Prismatic {
                        metres: Some([-0.18, 0.18]),
                    },
                },
            ),
        ],
        saved_sha256: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn non_rover_assembly_honours_fixed_hinge_and_slide_constraints() {
        let fixture = demo();
        let run = || {
            let mut world = fixture.start(true, 0.6).unwrap();
            world.impulse(3, [0.7, 0.0, 0.0]).unwrap();
            for _ in 0..360 {
                world.step().unwrap();
            }
            world.frame()
        };
        let result = run();
        assert_eq!(result, run());
        assert!((result.bodies[1].position_m[2] - 0.68).abs() < 0.002);
        assert!(
            result.joint_coordinate[1] > 0.2 && result.joint_coordinate[1] < 1.23,
            "{result:?}"
        );
        assert!(
            (0.15..=0.185).contains(&result.joint_coordinate[2]),
            "{result:?}"
        );
        assert!((result.bodies[3].position_m[2] - 0.99).abs() < 0.003);
    }

    #[test]
    fn the_native_circuit_can_drive_a_non_rover_hinge_in_both_directions() {
        let mut fixture = demo();
        fixture.bodies[2].input.mass_kg = Some(0.05);
        let run = |volts| {
            let mut world = fixture.start(true, 0.6).unwrap();
            assert!(world.configure_drive(Some(2), volts).is_err());
            world.configure_drive(Some(1), volts).unwrap();
            for _ in 0..60 {
                world.step().unwrap();
            }
            world.frame()
        };
        let plus = run(8.0);
        let minus = run(-8.0);
        assert!(
            plus.joint_coordinate[1] > 0.2 && minus.joint_coordinate[1] < -0.2,
            "{plus:?}, {minus:?}"
        );
        assert!(plus.drive.unwrap().current_a > 0.0 && minus.drive.unwrap().current_a < 0.0);
    }

    #[test]
    fn incompatible_frames_and_repeated_joint_constraints_fail_closed() {
        let mut fixture = demo();
        fixture.joints.push(fixture.joints[0].clone());
        assert!(
            fixture
                .start(true, 0.6)
                .err()
                .unwrap()
                .contains("closed loops")
        );
        fixture.joints.pop();
        fixture.joints[0].1.frames[0].position_m[1] += 0.04;
        assert!(
            fixture
                .start(true, 0.6)
                .err()
                .unwrap()
                .contains("do not agree")
        );
    }
}
