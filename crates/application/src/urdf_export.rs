//! First-stage kinematic-only URDF export. No visual, collision, inertial,
//! transmissions, controller configuration or hardware commands are produced.
//! Closed loops, unsupported joints, nonrigid transforms and ambiguous authored
//! zero positions must be reviewed rather than approximated.
use crate::sketch_placement::{RigidTransform, resolve_rigid_component_transform};
use mecha_domain::{JointType, ProjectDocument};
use std::collections::{HashMap, HashSet, VecDeque};
use std::fmt::Write as _;
use uuid::Uuid;

pub const MAX_URDF_BODIES: usize = 128;
const ZERO_POSITION_TOLERANCE_M: f64 = 1.0e-6;
const ZERO_ANGLE_TOLERANCE_RAD: f64 = 1.0e-6;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct UrdfMotionLimits {
    pub rotary_effort_nm: f64,
    pub rotary_velocity_rad_s: f64,
    pub linear_effort_n: f64,
    pub linear_velocity_m_s: f64,
}
#[derive(Debug, Clone, PartialEq)]
pub struct KinematicUrdf {
    pub xml: String,
    pub body_count: usize,
    pub joint_count: usize,
    pub reversed_joint_count: usize,
    pub root_body_id: Uuid,
}
fn link(id: Uuid) -> String {
    format!("body_{}", id.simple())
}
fn positive(v: f64) -> bool {
    v.is_finite() && v > 0.0 && v <= 1.0e9
}
fn normalized(t: RigidTransform) -> Result<RigidTransform, String> {
    let n = t.rotation_xyzw.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !n.is_finite()
        || (n - 1.).abs() > 1.0e-5
        || t.translation_m
            .iter()
            .any(|v| !v.is_finite() || v.abs() > 1.0e9)
    {
        return Err("Rigid pose is non-finite, non-unit or outside the supported range.".into());
    }
    Ok(RigidTransform {
        rotation_xyzw: t.rotation_xyzw.map(|v| v / n),
        ..t
    })
}
fn rpy(t: RigidTransform) -> [f64; 3] {
    // URDF uses fixed-axis roll, pitch, yaw: Rz(yaw) Ry(pitch) Rx(roll).
    let x = t.transform_vector([1., 0., 0.]);
    let y = t.transform_vector([0., 1., 0.]);
    let z = t.transform_vector([0., 0., 1.]);
    let horizontal = x[0].hypot(x[1]);
    let pitch = (-x[2]).atan2(horizontal);
    let (roll, yaw) = if horizontal > 1.0e-12 {
        (y[2].atan2(z[2]), x[1].atan2(x[0]))
    } else {
        (0., (-y[0]).atan2(y[1]))
    };
    [roll, pitch, yaw]
}
fn origin(xml: &mut String, t: RigidTransform) -> Result<(), String> {
    let t = normalized(t)?;
    let [x, y, z] = t.translation_m;
    let [r, p, w] = rpy(t);
    writeln!(
        xml,
        "    <origin xyz=\"{x:.17e} {y:.17e} {z:.17e}\" rpy=\"{r:.17e} {p:.17e} {w:.17e}\"/>"
    )
    .unwrap();
    Ok(())
}
fn fixed(
    xml: &mut String,
    name: &str,
    parent: &str,
    child: &str,
    t: RigidTransform,
) -> Result<(), String> {
    writeln!(xml,"  <joint name=\"{name}\" type=\"fixed\">\n    <parent link=\"{parent}\"/>\n    <child link=\"{child}\"/>").unwrap();
    origin(xml, t)?;
    writeln!(xml, "  </joint>").unwrap();
    Ok(())
}
fn zero_aligned(a: RigidTransform, b: RigidTransform) -> Result<(), String> {
    let delta = normalized(a.inverse().compose(b))?;
    let distance = delta.translation_m[0]
        .hypot(delta.translation_m[1])
        .hypot(delta.translation_m[2]);
    let [x, y, z, w] = delta.rotation_xyzw;
    let angle = 2. * x.hypot(y).hypot(z).atan2(w.abs());
    if distance > ZERO_POSITION_TOLERANCE_M || angle > ZERO_ANGLE_TOLERANCE_RAD {
        return Err(format!(
            "Authored joint frames must coincide in full pose at zero; residual {:.6} mm / {:.6}°. Align the actual zero pose before export.",
            distance * 1000.,
            angle.to_degrees()
        ));
    }
    Ok(())
}

/// Root the tree in the grounded body and use an extra joint-frame link plus
/// a fixed offset to preserve every authored body coordinate system. A joint
/// traversed B-to-A gets the opposite axis but keeps its A-to-B coordinate
/// and authored limits. Explicit effort/velocity values are caller-supplied
/// simulation metadata, not inferred motor characteristics.
pub fn export_kinematic_urdf(
    doc: &ProjectDocument,
    limits: UrdfMotionLimits,
) -> Result<KinematicUrdf, String> {
    mecha_project::validate_project(doc).map_err(|e| e.to_string())?;
    let n = doc.bodies.len();
    if n == 0 || n > MAX_URDF_BODIES {
        return Err(format!(
            "Export requires 1–{MAX_URDF_BODIES} assembly bodies."
        ));
    }
    if doc.joints.len() != n - 1 {
        return Err(
            "URDF requires a connected joint tree (no closed loops or extra joints).".into(),
        );
    }
    let root = doc
        .bodies
        .iter()
        .find(|b| b.grounded)
        .ok_or("Ground a root body before export.")?;
    let bodies: HashMap<_, _> = doc.bodies.iter().map(|b| (b.id, b)).collect();
    let frames: HashMap<_, _> = doc.reference_frames.iter().map(|f| (f.id, f)).collect();
    let mut world = HashMap::new();
    for b in &doc.bodies {
        world.insert(
            b.id,
            normalized(
                resolve_rigid_component_transform(doc, b.component_id)
                    .map_err(|e| format!("{}: {e}", b.name))?,
            )?,
        );
    }
    let mut adjacency: HashMap<Uuid, Vec<usize>> = HashMap::new();
    for (i, j) in doc.joints.iter().enumerate() {
        adjacency.entry(j.body_a_id).or_default().push(i);
        adjacency.entry(j.body_b_id).or_default().push(i);
    }
    let mut seen = HashSet::from([root.id]);
    let mut used = HashSet::new();
    let mut pending = VecDeque::from([root.id]);
    let mut ordered = Vec::new();
    while let Some(parent) = pending.pop_front() {
        for &i in adjacency.get(&parent).into_iter().flatten() {
            if !used.insert(i) {
                continue;
            }
            let j = &doc.joints[i];
            let reverse = j.body_b_id == parent;
            let child = if reverse { j.body_a_id } else { j.body_b_id };
            if !seen.insert(child) {
                return Err("Joint graph contains a cycle or repeated connection.".into());
            }
            ordered.push((i, parent, child, reverse));
            pending.push_back(child);
        }
    }
    if seen.len() != n {
        return Err("Joint tree is disconnected from the grounded root.".into());
    }
    let mut xml = String::new();
    writeln!(xml,"<?xml version=\"1.0\"?>\n<!-- MechaLab kinematic-only export. No geometry, inertia, collision or controller data. Effort and velocity are caller-supplied; not hardware ratings. -->\n<robot name=\"mechalab_{}\">",doc.project_id.simple()).unwrap();
    writeln!(xml, "  <link name=\"mecha_world\"/>").unwrap();
    for b in &doc.bodies {
        writeln!(xml, "  <link name=\"{}\"/>", link(b.id)).unwrap();
    }
    fixed(
        &mut xml,
        "root_pose",
        "mecha_world",
        &link(root.id),
        world[&root.id],
    )?;
    let mut reversed = 0;
    for (i, parent, child, reverse) in ordered {
        let j = &doc.joints[i];
        reversed += usize::from(reverse);
        let a = normalized(
            RigidTransform::from_transform(&frames[&j.frame_a_id].transform)
                .map_err(|e| format!("{}: {e}", j.name))?,
        )?;
        let b = normalized(
            RigidTransform::from_transform(&frames[&j.frame_b_id].transform)
                .map_err(|e| format!("{}: {e}", j.name))?,
        )?;
        zero_aligned(
            world[&j.body_a_id].compose(a),
            world[&j.body_b_id].compose(b),
        )
        .map_err(|e| format!("{}: {e}", j.name))?;
        let (parent_mate, child_mate) = if reverse { (b, a) } else { (a, b) };
        let carrier = format!("joint_frame_{}", j.id.simple());
        let joint_name = format!("joint_{}", j.id.simple());
        let (kind, effort, velocity) = match j.kind {
            JointType::Fixed => ("fixed", 0., 0.),
            JointType::Revolute => (
                if j.limits.is_some() {
                    "revolute"
                } else {
                    "continuous"
                },
                limits.rotary_effort_nm,
                limits.rotary_velocity_rad_s,
            ),
            JointType::Prismatic => (
                "prismatic",
                limits.linear_effort_n,
                limits.linear_velocity_m_s,
            ),
            other => return Err(format!("{} uses unsupported {other:?} joint.", j.name)),
        };
        if j.kind == JointType::Fixed && j.limits.is_some() {
            return Err(format!(
                "{} has limits on a fixed joint; review before export.",
                j.name
            ));
        }
        if j.kind == JointType::Prismatic && j.limits.is_none() {
            return Err(format!(
                "{} requires authored prismatic travel limits.",
                j.name
            ));
        }
        if kind != "fixed" && (!positive(effort) || !positive(velocity)) {
            return Err(format!(
                "{} requires explicit positive, finite effort and velocity metadata.",
                j.name
            ));
        }
        if let Some(l) = &j.limits {
            if l.minimum > 0. || l.maximum < 0. {
                return Err(format!(
                    "{} limits must contain the authored zero pose.",
                    j.name
                ));
            }
        }
        writeln!(xml,"  <link name=\"{carrier}\"/>\n  <joint name=\"{joint_name}\" type=\"{kind}\">\n    <parent link=\"{}\"/>\n    <child link=\"{carrier}\"/>",link(parent)).unwrap();
        origin(&mut xml, parent_mate)?;
        if kind != "fixed" {
            let z = if reverse { -1 } else { 1 };
            writeln!(xml, "    <axis xyz=\"0 0 {z}\"/>").unwrap();
            if let Some(l) = &j.limits {
                writeln!(xml,"    <limit lower=\"{:.17e}\" upper=\"{:.17e}\" effort=\"{effort:.17e}\" velocity=\"{velocity:.17e}\"/>",l.minimum,l.maximum).unwrap();
            } else {
                writeln!(
                    xml,
                    "    <limit effort=\"{effort:.17e}\" velocity=\"{velocity:.17e}\"/>"
                )
                .unwrap();
            }
        }
        writeln!(xml, "  </joint>").unwrap();
        fixed(
            &mut xml,
            &format!("body_offset_{}", j.id.simple()),
            &carrier,
            &link(child),
            child_mate.inverse(),
        )?;
        // The body lookup is explicit, and no synthetic link replaces a body.
        debug_assert!(bodies.contains_key(&child));
    }
    xml.push_str("</robot>\n");
    Ok(KinematicUrdf {
        xml,
        body_count: n,
        joint_count: doc.joints.len(),
        reversed_joint_count: reversed,
        root_body_id: root.id,
    })
}

/// Create a new file only; never overwrite another robot description.
pub fn write_new_urdf(path: &std::path::Path, export: &KinematicUrdf) -> std::io::Result<()> {
    use std::io::Write;
    let mut file = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)?;
    file.write_all(export.xml.as_bytes())?;
    file.sync_all()
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{
        AssemblyBody, AssemblyJoint, Component, JointLimits, ReferenceFrame, Transform,
    };
    fn fixture() -> ProjectDocument {
        let mut doc = ProjectDocument::new("Test");
        let mut base = Component::placeholder("Base");
        base.transform.position_m = [0.1, 0.2, 0.3];
        let mut arm = Component::placeholder("Arm");
        arm.transform.position_m = [0.1, 0.2, 0.4];
        let b = AssemblyBody::new("Base", base.id, true);
        let a = AssemblyBody::new("Arm", arm.id, false);
        let mut local = Transform::identity();
        local.position_m = [0., 0., 0.1];
        let fb = ReferenceFrame::new("Base pivot", b.id, local);
        let fa = ReferenceFrame::new("Arm pivot", a.id, Transform::identity());
        // Intentionally authored in B-to-A direction from the grounded root.
        let mut j = AssemblyJoint::new("Hinge", JointType::Revolute, a.id, b.id, fa.id, fb.id);
        j.limits = Some(JointLimits {
            minimum: -0.5,
            maximum: 1.,
        });
        doc.components = vec![base, arm];
        doc.bodies = vec![b, a];
        doc.reference_frames = vec![fb, fa];
        doc.joints = vec![j];
        doc
    }
    fn limits() -> UrdfMotionLimits {
        UrdfMotionLimits {
            rotary_effort_nm: 1.,
            rotary_velocity_rad_s: 2.,
            linear_effort_n: 3.,
            linear_velocity_m_s: 0.1,
        }
    }
    #[test]
    fn exports_reversed_limited_joint_and_stable_body_frames() {
        let doc = fixture();
        let report = export_kinematic_urdf(&doc, limits()).unwrap();
        assert_eq!(report.body_count, 2);
        assert_eq!(report.joint_count, 1);
        assert_eq!(report.reversed_joint_count, 1);
        assert!(report.xml.contains("type=\"revolute\""));
        assert!(report.xml.contains("<axis xyz=\"0 0 -1\"/>"));
        assert!(report.xml.contains("lower=\"-5.00000000000000000e-1\""));
        assert!(report.xml.contains("body_offset_"));
        assert_eq!(report, export_kinematic_urdf(&doc, limits()).unwrap());
        assert!(!report.xml.contains("<inertial>"));
    }
    #[test]
    fn rejects_unaligned_zero_unbounded_slide_and_missing_metadata() {
        let mut doc = fixture();
        assert!(export_kinematic_urdf(&doc, UrdfMotionLimits::default()).is_err());
        doc.components[1].transform.position_m[2] += 0.01;
        assert!(
            export_kinematic_urdf(&doc, limits())
                .unwrap_err()
                .contains("zero")
        );
        let mut doc = fixture();
        doc.joints[0].kind = JointType::Prismatic;
        doc.joints[0].limits = None;
        assert!(
            export_kinematic_urdf(&doc, limits())
                .unwrap_err()
                .contains("travel")
        );
        doc.joints[0].limits = Some(JointLimits {
            minimum: -0.01,
            maximum: 0.02,
        });
        assert!(
            export_kinematic_urdf(&doc, limits())
                .unwrap()
                .xml
                .contains("type=\"prismatic\"")
        );
        doc.joints[0].kind = JointType::Spherical;
        assert!(export_kinematic_urdf(&doc, limits()).is_err());
    }
    #[test]
    fn rejects_cycle_and_scaled_ancestry() {
        let mut doc = fixture();
        let mut extra = doc.joints[0].clone();
        extra.id = Uuid::new_v4();
        doc.joints.push(extra);
        assert!(export_kinematic_urdf(&doc, limits()).is_err());
        let mut doc = fixture();
        doc.components[0].transform.scale = [2., 1., 1.];
        assert!(export_kinematic_urdf(&doc, limits()).is_err());
    }
    #[test]
    fn rpy_reconstructs_singular_pitch_and_general_rotation() {
        for (r, p, y) in [
            (0.3, 0.4, -0.7),
            (1.2, std::f64::consts::FRAC_PI_2, 0.8),
            (0.7, -std::f64::consts::FRAC_PI_2, -0.2),
        ] {
            let axis = |i: usize, a: f64| {
                let (s, c) = (a * 0.5).sin_cos();
                let mut q = [0., 0., 0., c];
                q[i] = s;
                RigidTransform {
                    rotation_xyzw: q,
                    ..RigidTransform::IDENTITY
                }
            };
            let from = |r, p, y| axis(2, y).compose(axis(1, p)).compose(axis(0, r));
            let t = from(r, p, y);
            let angles = rpy(t);
            let back = from(angles[0], angles[1], angles[2]);
            for basis in [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]] {
                assert!(
                    t.transform_vector(basis)
                        .iter()
                        .zip(back.transform_vector(basis))
                        .all(|(a, b)| (a - b).abs() < 1.0e-10)
                );
            }
        }
    }
}
