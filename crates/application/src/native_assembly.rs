//! Verified CAD-to-native-assembly snapshot. This does not write to the CAD model.
use std::{
    collections::{BTreeSet, HashMap},
    io::{Read, Write},
    path::Path,
    sync::Arc,
};

use mecha_domain::{JointType, ProjectDocument, Transform};
use mecha_geometry::canonical_mesh::{MeshDecodeLimits, decode_canonical_mesh};
use mecha_simulation::{
    assembly_3d::{
        AssemblyWorld, Body, BoxProxy, Frame, Joint, JointKind, MAX_BODIES, MAX_FIXED_TRIANGLES,
        MAX_HULL_POINTS, MAX_JOINTS,
    },
    native_3d::Pose,
};

use crate::sketch_placement::{RigidTransform, resolve_rigid_component_transform};

/// Bounded, immutable CAD wireframe display data, in the body's local metres.
/// Collision and mass properties continue to use the full mesh bounds.
pub const MAX_PREVIEW_TRIANGLES: usize = 512;

#[derive(Clone, Debug)]
pub struct PreviewMesh {
    pub triangles: Arc<[[[f32; 3]; 3]]>,
    pub source_triangles: usize,
}

impl PreviewMesh {
    // Called only after canonical mesh decoding has validated every index.
    fn from_verified_mesh(mesh: &mecha_geometry::TriangleMesh) -> Self {
        let source_triangles = mesh.indices.len() / 3;
        let count = source_triangles.min(MAX_PREVIEW_TRIANGLES);
        let triangles = (0..count)
            .map(|i| {
                let offset = (i * source_triangles / count) * 3;
                std::array::from_fn(|j| mesh.positions_m[mesh.indices[offset + j] as usize])
            })
            .collect::<Vec<_>>()
            .into();
        Self {
            triangles,
            source_triangles,
        }
    }

    pub fn sampled(&self) -> bool {
        self.triangles.len() < self.source_triangles
    }
}

#[derive(Clone, Debug)]
pub struct NamedBody {
    pub name: String,
    pub id: Option<uuid::Uuid>,
    pub input: Body,
    pub preview: Option<PreviewMesh>,
    /// Complete verified point cloud, never the sampled display mesh.
    pub hull_points: Option<Arc<[[f32; 3]]>>,
    pub mesh_faces: Option<Arc<[[u32; 3]]>>,
}

#[derive(Clone, Debug)]
pub struct AssemblySnapshot {
    pub bodies: Vec<NamedBody>,
    pub joints: Vec<(String, Joint)>,
    pub saved_sha256: Option<String>,
    pub convex_hulls: bool,
    pub fixed_mesh_contacts: bool,
    pub moving_compounds: bool,
    pub approximate_decomposition: bool,
    pub orthogonal_cells: bool,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CollisionMode {
    Boxes,
    ConvexHulls,
    FixedMeshes,
    MovingCompounds,
    ApproximateDecomposition,
    OrthogonalCells,
}

impl CollisionMode {
    pub fn csv_name(self) -> &'static str {
        match self {
            Self::Boxes => "box_proxies",
            Self::ConvexHulls => "convex_hulls",
            Self::FixedMeshes => "fixed_meshes_moving_hulls",
            Self::MovingCompounds => "fixed_meshes_moving_island_hulls",
            Self::ApproximateDecomposition => "fixed_meshes_moving_vhacd32",
            Self::OrthogonalCells => "fixed_meshes_moving_orthogonal_cells",
        }
    }
}

impl AssemblySnapshot {
    /// Clone the verified snapshot with explicit simulation-only mass overrides.
    /// The body ordering is the snapshot ordering. An immovable body must stay
    /// immovable; geometry, source fingerprint, IDs and authored poses are preserved.
    pub fn with_body_masses(&self, masses: &[Option<f64>]) -> Result<Self, String> {
        if masses.len() != self.bodies.len() {
            return Err("Mass table does not match the assembly snapshot.".into());
        }
        let mut result = self.clone();
        for (index, (body, mass)) in result.bodies.iter_mut().zip(masses).enumerate() {
            if body.input.mass_kg.is_some() != mass.is_some() {
                return Err(format!(
                    "Body {} grounding cannot be changed in the mass table.",
                    index + 1
                ));
            }
            if mass.is_some_and(|kg| !(0.025..=250.0).contains(&kg)) {
                return Err(format!(
                    "Body {} needs a mass between 0.025 and 250 kg.",
                    index + 1
                ));
            }
            body.input.mass_kg = *mass;
        }
        Ok(result)
    }

    pub fn collision_mode(&self) -> CollisionMode {
        if self.orthogonal_cells {
            CollisionMode::OrthogonalCells
        } else if self.approximate_decomposition {
            CollisionMode::ApproximateDecomposition
        } else if self.moving_compounds {
            CollisionMode::MovingCompounds
        } else if self.fixed_mesh_contacts {
            CollisionMode::FixedMeshes
        } else if self.convex_hulls {
            CollisionMode::ConvexHulls
        } else {
            CollisionMode::Boxes
        }
    }

    pub fn with_convex_hulls(&self, enabled: bool) -> Result<Self, String> {
        self.with_collision_mode(if enabled {
            CollisionMode::ConvexHulls
        } else {
            CollisionMode::Boxes
        })
    }

    pub fn with_collision_mode(&self, mode: CollisionMode) -> Result<Self, String> {
        let enabled = mode != CollisionMode::Boxes;
        if enabled
            && (self.saved_sha256.is_none()
                || self
                    .bodies
                    .iter()
                    .any(|b| b.input.collider.is_some() && b.hull_points.is_none()))
        {
            return Err(format!(
                "Convex hulls need full saved mesh points (4–{MAX_HULL_POINTS} vertices per meshed body); use boxes for larger meshes."
            ));
        }
        if mode == CollisionMode::FixedMeshes {
            let mut fixed = self
                .bodies
                .iter()
                .filter(|b| b.input.mass_kg.is_none() && b.input.collider.is_some())
                .peekable();
            if fixed.peek().is_none() || fixed.any(|b| b.mesh_faces.is_none()) {
                return Err(format!(
                    "Fixed mesh contacts need every meshed grounded body to have complete triangles (up to {MAX_FIXED_TRIANGLES}); use hulls or boxes otherwise."
                ));
            }
        }
        if matches!(
            mode,
            CollisionMode::MovingCompounds
                | CollisionMode::ApproximateDecomposition
                | CollisionMode::OrthogonalCells
        ) && self
            .bodies
            .iter()
            .any(|b| b.input.collider.is_some() && b.mesh_faces.is_none())
        {
            return Err(
                "Moving compounds need complete indexed triangles for all meshed bodies.".into(),
            );
        }
        let mut copy = self.clone();
        copy.convex_hulls = enabled;
        copy.fixed_mesh_contacts = matches!(
            mode,
            CollisionMode::FixedMeshes
                | CollisionMode::MovingCompounds
                | CollisionMode::ApproximateDecomposition
                | CollisionMode::OrthogonalCells
        );
        copy.moving_compounds = matches!(
            mode,
            CollisionMode::MovingCompounds
                | CollisionMode::ApproximateDecomposition
                | CollisionMode::OrthogonalCells
        );
        copy.approximate_decomposition = mode == CollisionMode::ApproximateDecomposition;
        copy.orthogonal_cells = mode == CollisionMode::OrthogonalCells;
        Ok(copy)
    }

    pub fn start(&self, floor: bool, friction: f64) -> Result<AssemblyWorld, String> {
        let bodies: Vec<_> = self.bodies.iter().map(|body| body.input).collect();
        let joints: Vec<_> = self.joints.iter().map(|(_, input)| *input).collect();
        if (self.fixed_mesh_contacts && !self.convex_hulls)
            || (self.moving_compounds && !self.fixed_mesh_contacts)
            || (self.approximate_decomposition && !self.moving_compounds)
            || (self.orthogonal_cells && (!self.moving_compounds || self.approximate_decomposition))
        {
            return Err("Invalid collision mode.".into());
        }
        if self.convex_hulls {
            let hulls: Vec<_> = self
                .bodies
                .iter()
                .map(|b| b.hull_points.as_deref())
                .collect();
            if self.fixed_mesh_contacts {
                let faces: Vec<_> = self
                    .bodies
                    .iter()
                    .map(|b| {
                        if self.moving_compounds || b.input.mass_kg.is_none() {
                            b.mesh_faces.as_deref()
                        } else {
                            None
                        }
                    })
                    .collect();
                if self.orthogonal_cells {
                    AssemblyWorld::new_with_orthogonal_cells(
                        &bodies, &joints, floor, friction, &hulls, &faces,
                    )
                } else if self.approximate_decomposition {
                    AssemblyWorld::new_with_decomposition(
                        &bodies, &joints, floor, friction, &hulls, &faces,
                    )
                } else if self.moving_compounds {
                    AssemblyWorld::new_with_moving_compounds(
                        &bodies, &joints, floor, friction, &hulls, &faces,
                    )
                } else {
                    AssemblyWorld::new_with_fixed_meshes(
                        &bodies, &joints, floor, friction, &hulls, &faces,
                    )
                }
            } else {
                AssemblyWorld::new_with_hulls(&bodies, &joints, floor, friction, &hulls)
            }
        } else {
            AssemblyWorld::new(&bodies, &joints, floor, friction)
        }
    }
}

/// Explicit engine selection shared by desktop and future headless replay.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum SolverProfile {
    #[default]
    #[serde(rename = "rapier3d-f64")]
    Legacy,
    #[serde(rename = "rapier3d-f64-articulated-passive-v1")]
    ArticulatedPassive,
    #[serde(rename = "rapier3d-f64-articulated-motors-v1")]
    ArticulatedMotors,
    #[serde(rename = "rapier3d-f64-articulated-floor-v1")]
    ArticulatedFloor,
    #[serde(rename = "rapier3d-f64-articulated-floor-motors-v1")]
    ArticulatedFloorMotors,
}

impl SolverProfile {
    pub fn is_legacy(self) -> bool {
        self == Self::Legacy
    }
    pub fn motors(self) -> bool {
        matches!(
            self,
            Self::Legacy | Self::ArticulatedMotors | Self::ArticulatedFloorMotors
        )
    }
    pub fn floor(self) -> bool {
        matches!(self, Self::ArticulatedFloor | Self::ArticulatedFloorMotors)
    }
    pub fn name(self) -> &'static str {
        match self {
            Self::Legacy => "Original rigid-body solver",
            Self::ArticulatedPassive => "Articulated passive",
            Self::ArticulatedMotors => "Articulated motors",
            Self::ArticulatedFloor => "Articulated floor",
            Self::ArticulatedFloorMotors => "Articulated floor + motors",
        }
    }
    pub fn engine(self) -> &'static str {
        match self {
            Self::Legacy => "rapier3d-f64",
            Self::ArticulatedPassive => "rapier3d-f64-articulated-passive-v1",
            Self::ArticulatedMotors => "rapier3d-f64-articulated-motors-v1",
            Self::ArticulatedFloor => "rapier3d-f64-articulated-floor-v1",
            Self::ArticulatedFloorMotors => "rapier3d-f64-articulated-floor-motors-v1",
        }
    }
    pub fn start(
        self,
        input: &AssemblySnapshot,
        floor: bool,
        friction: f64,
    ) -> Result<AssemblyWorld, String> {
        if !self.is_legacy()
            && (input.saved_sha256.is_none()
                || input.collision_mode() != CollisionMode::Boxes
                || floor != self.floor())
        {
            return Err("Articulated profiles require a saved CAD box-proxy assembly and their specified floor setting.".into());
        }
        let mut world = input.start(floor, friction)?;
        match self {
            Self::Legacy => {}
            Self::ArticulatedPassive => world.enable_passive_articulated_tree()?,
            Self::ArticulatedMotors => world.enable_articulated_motor_tree()?,
            Self::ArticulatedFloor => world.enable_articulated_floor_tree()?,
            Self::ArticulatedFloorMotors => world.enable_articulated_floor_motor_tree()?,
        }
        Ok(world)
    }
}

/// Separate, versioned simulation settings for an exact saved CAD snapshot.
/// Does not contain geometry, live state, or motor commands.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AssemblySettings {
    version: u32,
    source_sha256: String,
    pub floor: bool,
    pub friction: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    convex_hulls: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    fixed_mesh_contacts: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    moving_compounds: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    approximate_decomposition: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    orthogonal_cells: Option<bool>,
    bodies: Vec<BodyMass>,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct BodyMass {
    body_id: uuid::Uuid,
    // Missing is invalid rather than a silent conversion to a fixed body.
    #[serde(deserialize_with = "required_mass")]
    mass_kg: Option<f64>,
}

fn required_mass<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<Option<f64>, D::Error> {
    serde::Deserialize::deserialize(deserializer)
}

const MAX_SETTINGS_BYTES: u64 = 64 * 1024;

impl AssemblySettings {
    pub fn from_snapshot(
        snapshot: &AssemblySnapshot,
        floor: bool,
        friction: f64,
    ) -> Result<Self, String> {
        let settings = Self {
            version: match snapshot.collision_mode() {
                CollisionMode::Boxes => 1,
                CollisionMode::ConvexHulls => 2,
                CollisionMode::FixedMeshes => 3,
                CollisionMode::MovingCompounds => 4,
                CollisionMode::ApproximateDecomposition => 5,
                CollisionMode::OrthogonalCells => 6,
            },
            convex_hulls: snapshot.convex_hulls.then_some(true),
            fixed_mesh_contacts: snapshot.fixed_mesh_contacts.then_some(true),
            moving_compounds: snapshot.moving_compounds.then_some(true),
            approximate_decomposition: snapshot.approximate_decomposition.then_some(true),
            orthogonal_cells: snapshot.orthogonal_cells.then_some(true),
            source_sha256: snapshot
                .saved_sha256
                .clone()
                .ok_or("Settings require a verified saved CAD assembly.")?,
            floor,
            friction,
            bodies: snapshot
                .bodies
                .iter()
                .map(|body| {
                    Ok(BodyMass {
                        body_id: body.id.ok_or("Saved CAD body has no persistent ID.")?,
                        mass_kg: body.input.mass_kg,
                    })
                })
                .collect::<Result<_, String>>()?,
        };
        settings.apply_to(snapshot)?;
        Ok(settings)
    }

    fn validate(&self) -> Result<(), String> {
        if !matches!(
            (
                self.version,
                self.convex_hulls,
                self.fixed_mesh_contacts,
                self.moving_compounds,
                self.approximate_decomposition,
                self.orthogonal_cells
            ),
            (1, None, None, None, None, None)
                | (2, Some(true), None, None, None, None)
                | (3, Some(true), Some(true), None, None, None)
                | (4, Some(true), Some(true), Some(true), None, None)
                | (5, Some(true), Some(true), Some(true), Some(true), None)
                | (6, Some(true), Some(true), Some(true), None, Some(true))
        ) {
            return Err("Unsupported assembly settings version.".into());
        }
        if self.source_sha256.len() != 64
            || !self.source_sha256.bytes().all(|b| b.is_ascii_hexdigit())
        {
            return Err("Invalid saved CAD fingerprint.".into());
        }
        if !(0.0..=2.0).contains(&self.friction)
            || self.bodies.is_empty()
            || self.bodies.len() > MAX_BODIES
        {
            return Err("Invalid friction or body count in assembly settings.".into());
        }
        let mut ids = BTreeSet::new();
        for body in &self.bodies {
            if !ids.insert(body.body_id)
                || body
                    .mass_kg
                    .is_some_and(|mass| !(0.025..=250.0).contains(&mass))
            {
                return Err("Duplicate body ID or invalid mass in assembly settings.".into());
            }
        }
        Ok(())
    }

    /// Exact source binding is intentional: changed or unrelated CAD must not
    /// silently inherit assumptions. Match by UUID, not display name or order.
    pub fn apply_to(&self, snapshot: &AssemblySnapshot) -> Result<AssemblySnapshot, String> {
        self.validate()?;
        if snapshot.saved_sha256.as_deref() != Some(self.source_sha256.as_str()) {
            return Err("Settings refer to a different saved CAD revision. Load the original assembly or create new settings.".into());
        }
        if self.bodies.len() != snapshot.bodies.len() {
            return Err("Settings body count does not match the assembly.".into());
        }
        let by_id: HashMap<_, _> = self.bodies.iter().map(|b| (b.body_id, b.mass_kg)).collect();
        let mut used = BTreeSet::new();
        let masses = snapshot
            .bodies
            .iter()
            .map(|body| {
                let id = body.id.ok_or("Saved CAD body has no persistent ID.")?;
                if !used.insert(id) {
                    return Err("Duplicate body ID in the assembly snapshot.".to_owned());
                }
                by_id
                    .get(&id)
                    .copied()
                    .ok_or_else(|| format!("No settings for body {}.", body.name))
            })
            .collect::<Result<Vec<_>, String>>()?;
        snapshot
            .with_body_masses(&masses)?
            .with_collision_mode(match self.version {
                1 => CollisionMode::Boxes,
                2 => CollisionMode::ConvexHulls,
                3 => CollisionMode::FixedMeshes,
                4 => CollisionMode::MovingCompounds,
                5 => CollisionMode::ApproximateDecomposition,
                6 => CollisionMode::OrthogonalCells,
                _ => return Err("Unsupported assembly settings version.".into()),
            })
    }

    /// Scale one moving body's existing mass, while retaining the original
    /// saved CAD identity, pose, geometry, grounding and contact settings.
    /// This is a fixed-geometry mass study, not an added payload geometry.
    pub fn with_mass_scale(
        &self,
        snapshot: &AssemblySnapshot,
        body_id: uuid::Uuid,
        percent: u32,
    ) -> Result<Self, String> {
        self.apply_to(snapshot)?;
        if !(50..=200).contains(&percent) {
            return Err("Mass scale must be 50–200 percent.".into());
        }
        let mut result = self.clone();
        let body = result
            .bodies
            .iter_mut()
            .find(|body| body.body_id == body_id)
            .ok_or("Mass variant body is not in the saved assembly.")?;
        let mass = body.mass_kg.ok_or("Cannot vary a grounded body's mass.")?;
        if percent != 100 {
            body.mass_kg = Some(mass * (f64::from(percent) / 100.0));
        }
        result.apply_to(snapshot)?;
        Ok(result)
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let mut bytes = Vec::new();
        std::fs::File::open(path)
            .map_err(|e| e.to_string())?
            .take(MAX_SETTINGS_BYTES + 1)
            .read_to_end(&mut bytes)
            .map_err(|e| e.to_string())?;
        if bytes.len() as u64 > MAX_SETTINGS_BYTES {
            return Err("Assembly settings file exceeds 64 KiB.".into());
        }
        let settings: Self = serde_json::from_slice(&bytes)
            .map_err(|e| format!("Invalid assembly settings: {e}"))?;
        settings.validate()?;
        Ok(settings)
    }

    /// Canonical versioned settings representation used for interoperability
    /// binding. Rebuild from the applied snapshot before calling this method,
    /// so body rows follow saved CAD order and optional flags are normalized.
    pub fn binding_json(&self) -> Result<String, String> {
        self.validate()?;
        serde_json::to_string(self).map_err(|e| e.to_string())
    }

    pub fn save_new(&self, path: &Path) -> Result<(), String> {
        self.validate()?;
        let bytes = serde_json::to_vec_pretty(self).map_err(|e| e.to_string())?;
        let mut file = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)
            .map_err(|e| format!("Cannot create settings file: {e}"))?;
        file.write_all(&bytes).map_err(|e| e.to_string())?;
        file.sync_all().map_err(|e| e.to_string())
    }
}

/// Versioned envelope for non-legacy engines. The original flat settings
/// format remains unchanged and always selects the original rigid-body solver.
/// Older readers reject the envelope rather than silently using the wrong solver.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct SolverSettingsEnvelope {
    solver_settings_version: u32,
    solver_profile: SolverProfile,
    assumptions: AssemblySettings,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SolverSettings {
    profile: SolverProfile,
    assumptions: AssemblySettings,
}

impl SolverSettings {
    pub fn from_snapshot(
        snapshot: &AssemblySnapshot,
        floor: bool,
        friction: f64,
        profile: SolverProfile,
    ) -> Result<Self, String> {
        let result = Self {
            profile,
            assumptions: AssemblySettings::from_snapshot(snapshot, floor, friction)?,
        };
        result.validate()?;
        Ok(result)
    }

    pub fn profile(&self) -> SolverProfile {
        self.profile
    }

    pub fn assumptions(&self) -> &AssemblySettings {
        &self.assumptions
    }

    fn validate(&self) -> Result<(), String> {
        self.assumptions.validate()?;
        if !self.profile.is_legacy()
            && (self.assumptions.version != 1 || self.assumptions.floor != self.profile.floor())
        {
            return Err(
                "Articulated settings require box proxies and the selected solver's floor setting."
                    .into(),
            );
        }
        Ok(())
    }

    pub fn apply_to(&self, snapshot: &AssemblySnapshot) -> Result<AssemblySnapshot, String> {
        self.validate()?;
        self.assumptions.apply_to(snapshot)
    }

    fn envelope(&self) -> SolverSettingsEnvelope {
        SolverSettingsEnvelope {
            solver_settings_version: 1,
            solver_profile: self.profile,
            assumptions: self.assumptions.clone(),
        }
    }

    /// Exact engine and normalized assumptions. Rebuild from the applied
    /// snapshot to normalize saved CAD body order before binding a recording.
    pub fn binding_json(&self) -> Result<String, String> {
        self.validate()?;
        if self.profile.is_legacy() {
            self.assumptions.binding_json()
        } else {
            serde_json::to_string(&self.envelope()).map_err(|e| e.to_string())
        }
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let mut bytes = Vec::new();
        std::fs::File::open(path)
            .map_err(|e| e.to_string())?
            .take(MAX_SETTINGS_BYTES + 1)
            .read_to_end(&mut bytes)
            .map_err(|e| e.to_string())?;
        Self::from_json(&bytes)
    }

    /// Parse the same bounded, strict settings contract from an embedded record.
    pub fn from_json(bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() as u64 > MAX_SETTINGS_BYTES {
            return Err("Assembly settings file exceeds 64 KiB.".into());
        }
        // Parse directly into strict structs (including duplicate field
        // rejection), not a permissive JSON object that could hide duplicates.
        let result = match serde_json::from_slice::<AssemblySettings>(bytes) {
            Ok(assumptions) => Self {
                profile: SolverProfile::Legacy,
                assumptions,
            },
            Err(legacy_error) => {
                let envelope: SolverSettingsEnvelope =
                    serde_json::from_slice(bytes).map_err(|e| {
                        format!("Invalid solver settings: {e}; original settings: {legacy_error}")
                    })?;
                if envelope.solver_settings_version != 1 || envelope.solver_profile.is_legacy() {
                    return Err("Unsupported solver settings envelope.".into());
                }
                Self {
                    profile: envelope.solver_profile,
                    assumptions: envelope.assumptions,
                }
            }
        };
        result.validate()?;
        Ok(result)
    }

    pub fn save_new(&self, path: &Path) -> Result<(), String> {
        self.validate()?;
        if self.profile.is_legacy() {
            return self.assumptions.save_new(path);
        }
        let bytes = serde_json::to_vec_pretty(&self.envelope()).map_err(|e| e.to_string())?;
        if bytes.len() as u64 > MAX_SETTINGS_BYTES {
            return Err("Assembly settings file exceeds 64 KiB.".into());
        }
        let mut file = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)
            .map_err(|e| format!("Cannot create solver settings file: {e}"))?;
        file.write_all(&bytes).map_err(|e| e.to_string())?;
        file.sync_all().map_err(|e| e.to_string())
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
    let mut previews = HashMap::new();
    let mut hull_points = HashMap::new();
    let mut mesh_faces = HashMap::new();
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
        for point in &mesh.positions_m {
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
        previews.insert(key, PreviewMesh::from_verified_mesh(&mesh));
        if (4..=MAX_HULL_POINTS).contains(&mesh.positions_m.len()) {
            if mesh.indices.len() / 3 <= MAX_FIXED_TRIANGLES {
                mesh_faces.insert(
                    key,
                    Arc::from(
                        mesh.indices
                            .chunks_exact(3)
                            .map(|t| [t[0], t[1], t[2]])
                            .collect::<Vec<_>>(),
                    ),
                );
            }
            hull_points.insert(key, Arc::from(mesh.positions_m));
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
            preview: key.map(|id| previews[&id].clone()),
            hull_points: key.and_then(|id| hull_points.get(&id).cloned()),
            mesh_faces: key.and_then(|id| mesh_faces.get(&id).cloned()),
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
        convex_hulls: false,
        fixed_mesh_contacts: false,
        moving_compounds: false,
        approximate_decomposition: false,
        orthogonal_cells: false,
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
        preview: None,
        hull_points: None,
        mesh_faces: None,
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
        convex_hulls: false,
        fixed_mesh_contacts: false,
        moving_compounds: false,
        approximate_decomposition: false,
        orthogonal_cells: false,
    }
}

/// An elevated, nominally horizontal 4R mechanism, with the ground and
/// coupler boxes in different layers. All pin axes pass through one plane.
pub fn four_bar_demo() -> AssemblySnapshot {
    let p = [
        [-0.20, -0.11, 0.35],
        [-0.20, 0.04, 0.35],
        [0.12, 0.12, 0.35],
        [0.20, -0.11, 0.35],
    ];
    let spans = [(3, 0), (0, 1), (1, 2), (2, 3)];
    let names = ["Ground", "Crank", "Coupler", "Rocker"];
    let body: [RigidTransform; 4] = std::array::from_fn(|i| {
        let (a, b) = spans[i];
        let ([x, y, _], [u, v, _]): ([f64; 3], [f64; 3]) = (p[a], p[b]);
        let angle = (v - y).atan2(u - x);
        RigidTransform {
            translation_m: std::array::from_fn(|j| (p[a][j] + p[b][j]) / 2.0),
            rotation_xyzw: [0.0, 0.0, (angle / 2.0).sin(), (angle / 2.0).cos()],
        }
    });
    let bodies = (0..4)
        .map(|i| {
            let (a, b) = spans[i];
            let length = (p[a][0] - p[b][0]).hypot(p[a][1] - p[b][1]);
            NamedBody {
                name: names[i].into(),
                id: None,
                preview: None,
                hull_points: None,
                mesh_faces: None,
                input: Body {
                    pose: sim_pose(body[i]),
                    mass_kg: (i != 0).then_some(0.5),
                    collider: Some(BoxProxy {
                        center_m: [0.0, 0.0, [-0.035, 0.0, 0.035, 0.0][i]],
                        half_m: [length / 2.0 + 0.006, 0.018, 0.012],
                    }),
                },
            }
        })
        .collect();
    let joints = ["Drive pivot", "Crank pin", "Rocker pin", "Rocker pivot"]
        .into_iter()
        .enumerate()
        .map(|(i, label)| {
            let ends = [i, (i + 1) % 4];
            let hinge = RigidTransform {
                translation_m: p[i],
                ..RigidTransform::IDENTITY
            };
            let frames = ends.map(|b| sim_pose(body[b].inverse().compose(hinge)));
            (
                label.into(),
                Joint {
                    endpoints: ends,
                    frames,
                    kind: JointKind::Revolute { radians: None },
                },
            )
        })
        .collect();
    AssemblySnapshot {
        bodies,
        joints,
        saved_sha256: None,
        convex_hulls: false,
        fixed_mesh_contacts: false,
        moving_compounds: false,
        approximate_decomposition: false,
        orthogonal_cells: false,
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FourBarCheck {
    pub max_pin_error_m: f64,
    pub max_rocker_error_rad: f64,
    pub max_anchor_gap_m: f64,
    pub max_off_plane_m: f64,
}

fn demo_pivots(input: &AssemblySnapshot, frame: &Frame) -> [[f64; 3]; 4] {
    std::array::from_fn(|i| {
        // Measure both moving pins from the coupler and both fixed pivots
        // from ground, rather than using a solver-generated point.
        let joint = input.joints[i].1;
        // Pivot 0: endpoint 0 (ground); pivot 1: endpoint 1 (coupler);
        // pivot 2: endpoint 0 (coupler); pivot 3: endpoint 1 (ground).
        let end = usize::from(i % 2 == 1);
        let b = frame.bodies[joint.endpoints[end]];
        RigidTransform {
            translation_m: b.position_m,
            rotation_xyzw: b.rotation_xyzw,
        }
        .transform_point(joint.frames[end].position_m)
    })
}

/// Qualify the bundled geometry against the analytic solver at measured input
/// angles, not by using analytic poses to drive or correct the physics solver.
pub fn check_four_bar_demo() -> Result<FourBarCheck, String> {
    qualify_demo(&four_bar_demo())
}

/// Reopen the exact planar four-bar fixture through the saved CAD loader and
/// measure its simulated motion. This is not a verifier for arbitrary models.
pub fn check_four_bar_fixture(path: &Path) -> Result<FourBarCheck, String> {
    let input = read_saved(path, None, 0.5)?;
    let reference = four_bar_demo();
    let close_pose = |a: Pose, b: Pose| {
        a.position_m
            .into_iter()
            .zip(b.position_m)
            .chain(a.rotation_xyzw.into_iter().zip(b.rotation_xyzw))
            .all(|(a, b)| (a - b).abs() < 1.0e-10)
    };
    let close_box = |a: Option<BoxProxy>, b: Option<BoxProxy>| match (a, b) {
        (Some(a), Some(b)) => a
            .center_m
            .into_iter()
            .zip(b.center_m)
            .chain(a.half_m.into_iter().zip(b.half_m))
            .all(|(a, b)| (a - b).abs() < 1.0e-7),
        (None, None) => true,
        _ => false,
    };
    if input.bodies.len() != 4
        || input.joints.len() != 4
        || !input.bodies.iter().zip(&reference.bodies).all(|(a, b)| {
            a.input.mass_kg == b.input.mass_kg
                && close_pose(a.input.pose, b.input.pose)
                && close_box(a.input.collider, b.input.collider)
        })
        || !input
            .joints
            .iter()
            .zip(&reference.joints)
            .all(|((_, a), (_, b))| {
                a.endpoints == b.endpoints
                    && a.kind == b.kind
                    && a.frames
                        .into_iter()
                        .zip(b.frames)
                        .all(|(a, b)| close_pose(a, b))
            })
    {
        return Err("saved project does not match the authored planar fixture".into());
    }
    qualify_demo(&input)
}

fn qualify_demo(input: &AssemblySnapshot) -> Result<FourBarCheck, String> {
    use mecha_kinematics::{AssemblyBranch, FourBarDimensions, FourBarSolver};
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1]];
    let distance = |a, b| {
        let [x, y] = sub(a, b);
        x.hypot(y)
    };
    let angle = |a, b| {
        let [x, y] = sub(a, b);
        y.atan2(x)
    };
    let initial = input.start(true, 0.6)?.frame();
    let [a, b, c, d] = demo_pivots(input, &initial);
    let oracle = FourBarSolver::new(FourBarDimensions::new(
        distance(d, a),
        distance(b, a),
        distance(c, b),
        distance(c, d),
    ))
    .map_err(|e| e.to_string())?;
    let input_angle = angle(b, a);
    let branch = [
        AssemblyBranch::PositiveNormal,
        AssemblyBranch::NegativeNormal,
    ]
    .into_iter()
    .find(|&branch| {
        oracle.solve(input_angle, branch).is_ok_and(|solution| {
            let measured = sub(c, a);
            (solution.rocker_pin_m[0] - measured[0]).hypot(solution.rocker_pin_m[1] - measured[1])
                < 1.0e-8
        })
    })
    .ok_or("four-bar demo did not start on an analytic branch")?;

    let run = |volts: f64| -> Result<(Vec<Frame>, FourBarCheck), String> {
        let mut world = input.start(true, 0.6)?;
        world.configure_drive(Some(0), volts)?;
        let mut samples = Vec::new();
        let mut metrics = FourBarCheck::default();
        for _ in 0..120 {
            world.step()?;
            let sample = world.frame();
            let [a, b, c, d] = demo_pivots(input, &sample);
            let expected = oracle
                .solve(angle(b, a), branch)
                .map_err(|e| e.to_string())?;
            if expected.is_singular {
                return Err("qualification reached a singular pose".into());
            }
            for (point, predicted) in [(b, expected.crank_pin_m), (c, expected.rocker_pin_m)] {
                let [x, y] = sub(point, a);
                metrics.max_pin_error_m = metrics
                    .max_pin_error_m
                    .max((x - predicted[0]).hypot(y - predicted[1]));
            }
            let error = angle(c, d) - expected.rocker_angle_rad;
            metrics.max_rocker_error_rad = metrics
                .max_rocker_error_rad
                .max(error.sin().atan2(error.cos()).abs());
            let r = sample
                .closed_loop
                .ok_or("expected native closed-loop residuals")?;
            metrics.max_anchor_gap_m = metrics.max_anchor_gap_m.max(r.anchor_gap_m);
            metrics.max_off_plane_m = metrics.max_off_plane_m.max(r.off_plane_m);
            samples.push(sample);
        }
        let [a, b, _, _] = demo_pivots(input, samples.last().ok_or("no samples")?);
        if (angle(b, a) - input_angle) * volts.signum() < 0.035 {
            return Err(format!(
                "four-bar did not move at least 2 degrees at {volts:+} V"
            ));
        }
        if metrics.max_pin_error_m > 0.001
            || metrics.max_rocker_error_rad > 0.008
            || metrics.max_anchor_gap_m > 0.0007
            || metrics.max_off_plane_m > 0.0007
        {
            return Err(format!(
                "four-bar qualification error exceeded tolerance: {metrics:?}"
            ));
        }
        Ok((samples, metrics))
    };

    let plus = run(2.0)?;
    let minus = run(-2.0)?;
    if plus != run(2.0)? || minus != run(-2.0)? {
        return Err("four-bar reset replay differed on the same machine".into());
    }
    Ok(FourBarCheck {
        max_pin_error_m: plus.1.max_pin_error_m.max(minus.1.max_pin_error_m),
        max_rocker_error_rad: plus
            .1
            .max_rocker_error_rad
            .max(minus.1.max_rocker_error_rad),
        max_anchor_gap_m: plus.1.max_anchor_gap_m.max(minus.1.max_anchor_gap_m),
        max_off_plane_m: plus.1.max_off_plane_m.max(minus.1.max_off_plane_m),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn independent_position_motors_reach_hinge_and_slide_targets_and_reset() {
        use mecha_simulation::assembly_3d::PositionDrive;
        let snapshot = demo();
        let mut a = snapshot.start(true, 0.6).unwrap();
        let mut b = snapshot.start(true, 0.6).unwrap();
        let commands = [
            None,
            Some(PositionDrive {
                target: 0.5,
                stiffness: 120.0,
                damping: 8.0,
                max_effort: 15.0,
            }),
            Some(PositionDrive {
                target: 0.1,
                stiffness: 200.0,
                damping: 20.0,
                max_effort: 30.0,
            }),
        ];
        a.configure_position_drives(&commands).unwrap();
        b.configure_position_drives(&commands).unwrap();
        for _ in 0..480 {
            a.step().unwrap();
            b.step().unwrap();
            assert_eq!(a.frame(), b.frame());
            for motor in a.frame().position_drives.iter().flatten() {
                assert!(motor.last_solver_impulse_abs.is_finite());
                assert!(
                    motor.last_solver_impulse_abs
                        <= motor.command.max_effort * mecha_simulation::native_3d::STEP_S + 1e-8
                );
            }
        }
        let frame = a.frame();
        println!(
            "position motors hinge={:.6} rad slide={:.6} m",
            frame.joint_coordinate[1], frame.joint_coordinate[2]
        );
        assert!((frame.joint_coordinate[1] - 0.5).abs() < 0.05);
        assert!((frame.joint_coordinate[2] - 0.1).abs() < 0.005);
        assert_eq!(
            frame.position_drives[1].unwrap().command,
            commands[1].unwrap()
        );
        let mut wrong = commands;
        wrong[2].as_mut().unwrap().target = 0.3;
        assert!(a.configure_position_drives(&wrong).is_err());
        assert_eq!(a.frame(), frame);
        wrong = commands;
        wrong[1].as_mut().unwrap().max_effort = f64::NAN;
        assert!(a.configure_position_drives(&wrong).is_err());
        assert_eq!(a.frame(), frame);
        assert!(a.configure_drive(Some(1), 2.0).is_err());
        a.configure_position_drives(&[None; 3]).unwrap();
        assert!(a.frame().position_drives.iter().all(Option::is_none));
        a.configure_drive(Some(1), 2.0).unwrap();
        assert!(a.configure_position_drives(&commands).is_err());
        let restarted = b
            .restart(
                &snapshot
                    .bodies
                    .iter()
                    .map(|b| b.input.mass_kg)
                    .collect::<Vec<_>>(),
                true,
                0.6,
            )
            .unwrap();
        assert!(restarted.position_drives().iter().all(Option::is_none));
        let mut loop_world = four_bar_demo().start(true, 0.6).unwrap();
        assert!(
            loop_world
                .configure_position_drives(&[commands[1], None, None, None])
                .is_err()
        );
    }

    #[test]
    fn preview_preserves_local_vertices_and_bounds_its_sampling() {
        let mesh = mecha_geometry::TriangleMesh {
            positions_m: vec![
                [0.0, 0.1, 0.2],
                [0.3, 0.2, 0.0],
                [0.2, 0.4, 0.5],
                [0.5, 0.0, 0.1],
            ],
            indices: vec![2, 0, 3, 1, 3, 2],
        };
        let preview = PreviewMesh::from_verified_mesh(&mesh);
        assert!(!preview.sampled());
        assert_eq!(
            &*preview.triangles,
            &[
                [
                    mesh.positions_m[2],
                    mesh.positions_m[0],
                    mesh.positions_m[3]
                ],
                [
                    mesh.positions_m[1],
                    mesh.positions_m[3],
                    mesh.positions_m[2]
                ],
            ]
        );
        assert!(Arc::ptr_eq(&preview.triangles, &preview.clone().triangles));
        let larger = mecha_geometry::TriangleMesh {
            positions_m: mesh.positions_m,
            indices: mesh.indices.repeat(MAX_PREVIEW_TRIANGLES * 2),
        };
        let preview = PreviewMesh::from_verified_mesh(&larger);
        assert_eq!(preview.source_triangles, 4 * MAX_PREVIEW_TRIANGLES);
        assert_eq!(preview.triangles.len(), MAX_PREVIEW_TRIANGLES);
        assert!(preview.sampled());
    }

    fn saved_settings_fixture() -> AssemblySnapshot {
        let mut snapshot = demo();
        snapshot.saved_sha256 = Some("a".repeat(64));
        for (i, body) in snapshot.bodies.iter_mut().enumerate() {
            body.id = Some(uuid::Uuid::from_u128(i as u128 + 1));
        }
        snapshot
    }

    #[test]
    fn hull_mode_requires_full_saved_meshes_and_v2_setup() {
        let snapshot = saved_settings_fixture();
        assert!(snapshot.with_convex_hulls(true).is_err());
        assert!(!snapshot.with_convex_hulls(false).unwrap().convex_hulls);
        let mut complete = snapshot.clone();
        for body in &mut complete.bodies {
            if let Some(bounds) = body.input.collider {
                let points: Vec<[f32; 3]> = (0..8)
                    .map(|i| {
                        std::array::from_fn(|axis| {
                            (bounds.center_m[axis]
                                + if i & (1 << axis) == 0 {
                                    -bounds.half_m[axis]
                                } else {
                                    bounds.half_m[axis]
                                }) as f32
                        })
                    })
                    .collect();
                body.hull_points = Some(points.into());
            }
        }
        let hull = complete.with_convex_hulls(true).unwrap();
        let setup = AssemblySettings::from_snapshot(&hull, true, 0.6).unwrap();
        assert_eq!(setup.version, 2);
        assert_eq!(setup.convex_hulls, Some(true));
        assert!(setup.apply_to(&complete).unwrap().convex_hulls);
        assert!(setup.apply_to(&snapshot).is_err());
        assert!(
            hull.with_collision_mode(CollisionMode::FixedMeshes)
                .is_err()
        );
        // Only the grounded body needs the fixed triangle table.
        complete.bodies[0].mesh_faces = Some(vec![[0, 1, 2]].into());
        let fixed = complete
            .with_collision_mode(CollisionMode::FixedMeshes)
            .unwrap();
        let v3 = AssemblySettings::from_snapshot(&fixed, true, 0.6).unwrap();
        assert_eq!(v3.version, 3);
        assert_eq!(v3.fixed_mesh_contacts, Some(true));
        assert_eq!(
            v3.apply_to(&complete).unwrap().collision_mode(),
            CollisionMode::FixedMeshes
        );
        assert!(v3.apply_to(&hull).is_err());
        assert_eq!(
            setup.apply_to(&fixed).unwrap().collision_mode(),
            CollisionMode::ConvexHulls
        );
        assert!(
            AssemblySettings {
                fixed_mesh_contacts: None,
                ..v3
            }
            .validate()
            .is_err()
        );
        let old = AssemblySettings::from_snapshot(&complete, true, 0.6).unwrap();
        assert_eq!(old.version, 1);
        assert!(!old.apply_to(&hull).unwrap().convex_hulls);
        assert!(
            AssemblySettings {
                version: 1,
                ..setup.clone()
            }
            .validate()
            .is_err()
        );
        assert!(
            AssemblySettings {
                convex_hulls: None,
                ..setup
            }
            .validate()
            .is_err()
        );
    }

    #[test]
    fn settings_round_trip_binds_mass_by_id_and_preserves_grounding() {
        let snapshot = saved_settings_fixture();
        let mut masses: Vec<_> = snapshot.bodies.iter().map(|b| b.input.mass_kg).collect();
        masses[3] = Some(1.2);
        let revised = snapshot.with_body_masses(&masses).unwrap();
        let mut settings = AssemblySettings::from_snapshot(&revised, false, 0.31).unwrap();
        settings.bodies.reverse();
        let path =
            std::env::temp_dir().join(format!("mechalab-settings-{}.json", uuid::Uuid::new_v4()));
        settings.save_new(&path).unwrap();
        assert!(settings.save_new(&path).is_err());
        let loaded = AssemblySettings::load(&path).unwrap();
        assert_eq!(loaded, settings);
        let applied = loaded.apply_to(&snapshot).unwrap();
        assert_eq!(applied.bodies[3].input.mass_kg, Some(1.2));
        assert_eq!(applied.bodies[0].input.mass_kg, None);
        assert_eq!(snapshot.bodies[3].input.mass_kg, Some(0.4));
        applied.start(loaded.floor, loaded.friction).unwrap();
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn solver_settings_preserve_legacy_and_reject_ambiguous_envelopes() {
        let snapshot = saved_settings_fixture();
        let folder = std::env::temp_dir().join(format!("solver-settings-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&folder).unwrap();
        let old_path = folder.join("old.json");
        let path = folder.join("profile.json");
        let old = AssemblySettings::from_snapshot(&snapshot, true, 0.31).unwrap();
        old.save_new(&old_path).unwrap();
        let legacy = SolverSettings::load(&old_path).unwrap();
        assert_eq!(legacy.profile(), SolverProfile::Legacy);
        assert_eq!(legacy.assumptions(), &old);
        legacy.save_new(&path).unwrap();
        assert_eq!(
            std::fs::read(&old_path).unwrap(),
            std::fs::read(&path).unwrap()
        );
        std::fs::remove_file(&path).unwrap();

        for profile in [
            SolverProfile::ArticulatedPassive,
            SolverProfile::ArticulatedMotors,
            SolverProfile::ArticulatedFloor,
            SolverProfile::ArticulatedFloorMotors,
        ] {
            let settings =
                SolverSettings::from_snapshot(&snapshot, profile.floor(), 0.31, profile).unwrap();
            assert!(
                SolverSettings::from_snapshot(&snapshot, !profile.floor(), 0.31, profile).is_err()
            );
            settings.save_new(&path).unwrap();
            assert!(settings.save_new(&path).is_err());
            assert!(AssemblySettings::load(&path).is_err());
            let restored = SolverSettings::load(&path).unwrap();
            assert_eq!(restored, settings);
            let mut json = serde_json::to_value(settings.envelope()).unwrap();
            assert_eq!(json["solver_profile"], profile.engine());
            json["assumptions"]["bodies"]
                .as_array_mut()
                .unwrap()
                .reverse();
            std::fs::write(&path, serde_json::to_vec(&json).unwrap()).unwrap();
            let reordered = SolverSettings::load(&path).unwrap();
            let normalized = SolverSettings::from_snapshot(
                &reordered.apply_to(&snapshot).unwrap(),
                profile.floor(),
                0.31,
                profile,
            )
            .unwrap();
            assert_eq!(
                normalized.binding_json().unwrap(),
                settings.binding_json().unwrap()
            );
            let mut stale = snapshot.clone();
            stale.saved_sha256 = Some("b".repeat(64));
            assert!(restored.apply_to(&stale).is_err());

            for (key, invalid) in [
                ("solver_settings_version", serde_json::json!(2)),
                ("solver_profile", serde_json::json!("future-unknown-engine")),
                ("solver_profile", serde_json::json!("rapier3d-f64")),
                ("unexpected", serde_json::json!(true)),
            ] {
                let mut bad = json.clone();
                bad[key] = invalid;
                std::fs::write(&path, serde_json::to_vec(&bad).unwrap()).unwrap();
                assert!(SolverSettings::load(&path).is_err(), "{key}");
            }
            let mut bad = json.clone();
            bad["assumptions"]["floor"] = serde_json::json!(!profile.floor());
            std::fs::write(&path, serde_json::to_vec(&bad).unwrap()).unwrap();
            assert!(SolverSettings::load(&path).is_err());
            let mut bad = json.clone();
            bad["assumptions"]["version"] = serde_json::json!(2);
            bad["assumptions"]["convex_hulls"] = serde_json::json!(true);
            std::fs::write(&path, serde_json::to_vec(&bad).unwrap()).unwrap();
            assert!(SolverSettings::load(&path).is_err());
            let duplicate = settings.binding_json().unwrap().replacen(
                "{",
                "{\"solver_settings_version\":1,",
                1,
            );
            std::fs::write(&path, duplicate).unwrap();
            assert!(SolverSettings::load(&path).is_err());
            std::fs::remove_file(&path).unwrap();
        }
        std::fs::remove_dir_all(folder).unwrap();
    }

    #[test]
    fn settings_mass_scale_updates_only_selected_dynamic_uuid() {
        let snapshot = saved_settings_fixture();
        let base = AssemblySettings::from_snapshot(&snapshot, false, 0.31).unwrap();
        let id = snapshot.bodies[3].id.unwrap();
        let variant = base.with_mass_scale(&snapshot, id, 125).unwrap();
        let applied = variant.apply_to(&snapshot).unwrap();
        assert_eq!(applied.bodies[3].input.mass_kg, Some(0.5));
        assert_eq!(base.with_mass_scale(&snapshot, id, 100).unwrap(), base);
        assert!(
            (base.with_mass_scale(&snapshot, id, 75).unwrap().bodies[3]
                .mass_kg
                .unwrap()
                - 0.3)
                .abs()
                < 1e-12
        );
        for (index, (before, after)) in snapshot.bodies.iter().zip(&applied.bodies).enumerate() {
            if index != 3 {
                assert_eq!(before.input.mass_kg, after.input.mass_kg);
            }
            assert_eq!(before.id, after.id);
            assert_eq!(before.input.pose, after.input.pose);
        }
        assert_eq!(variant.floor, base.floor);
        assert_eq!(variant.friction, base.friction);
        assert_eq!(applied.collision_mode(), snapshot.collision_mode());
        assert_eq!(snapshot.bodies[3].input.mass_kg, Some(0.4));
        assert!(
            base.with_mass_scale(&snapshot, snapshot.bodies[0].id.unwrap(), 125)
                .is_err()
        );
        assert!(
            base.with_mass_scale(&snapshot, uuid::Uuid::nil(), 125)
                .is_err()
        );
        for percent in [0, 49, 201, u32::MAX] {
            assert!(base.with_mass_scale(&snapshot, id, percent).is_err());
        }
        let mut limit = base.clone();
        limit.bodies[3].mass_kg = Some(0.025);
        assert!(limit.with_mass_scale(&snapshot, id, 50).is_err());
        limit.bodies[3].mass_kg = Some(250.0);
        assert!(limit.with_mass_scale(&snapshot, id, 200).is_err());
        let mut stale = snapshot.clone();
        stale.saved_sha256 = Some("b".repeat(64));
        assert!(base.with_mass_scale(&stale, id, 125).is_err());
    }

    #[test]
    fn settings_reject_changed_cad_bad_values_and_unsupported_schema() {
        let snapshot = saved_settings_fixture();
        let settings = AssemblySettings::from_snapshot(&snapshot, true, 0.6).unwrap();
        let mut changed = snapshot.clone();
        changed.saved_sha256 = Some("b".repeat(64));
        assert!(settings.apply_to(&changed).is_err());
        changed = snapshot.clone();
        changed.bodies[0].id = changed.bodies[1].id;
        assert!(settings.apply_to(&changed).is_err());
        for modified in [
            AssemblySettings {
                version: 2,
                ..settings.clone()
            },
            AssemblySettings {
                friction: f64::NAN,
                ..settings.clone()
            },
        ] {
            assert!(modified.apply_to(&snapshot).is_err());
        }
        let mut invalid = settings.clone();
        invalid.bodies[0].mass_kg = Some(1.0);
        assert!(invalid.apply_to(&snapshot).is_err());
        invalid = settings.clone();
        invalid.bodies[3].body_id = invalid.bodies[2].body_id;
        assert!(invalid.apply_to(&snapshot).is_err());
        assert!(AssemblySettings::from_snapshot(&demo(), true, 0.6).is_err());
        let path = std::env::temp_dir().join(format!(
            "mechalab-settings-bad-{}.json",
            uuid::Uuid::new_v4()
        ));
        std::fs::write(&path, vec![b' '; MAX_SETTINGS_BYTES as usize + 1]).unwrap();
        assert!(AssemblySettings::load(&path).is_err());
        let mut json = serde_json::to_value(&settings).unwrap();
        json["unexpected"] = true.into();
        std::fs::write(&path, serde_json::to_vec(&json).unwrap()).unwrap();
        assert!(AssemblySettings::load(&path).is_err());
        let mut missing = serde_json::to_value(&settings).unwrap();
        missing["bodies"][0]
            .as_object_mut()
            .unwrap()
            .remove("mass_kg");
        std::fs::write(&path, serde_json::to_vec(&missing).unwrap()).unwrap();
        assert!(AssemblySettings::load(&path).is_err());
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn snapshot_mass_overrides_are_atomic_and_move_only_dynamic_bodies() {
        let snapshot = demo();
        let original: Vec<_> = snapshot.bodies.iter().map(|b| b.input.mass_kg).collect();
        let mut invalid = original.clone();
        invalid[0] = Some(1.0);
        assert!(snapshot.with_body_masses(&invalid).is_err());
        let index = original.iter().position(Option::is_some).unwrap();
        for mass in [f64::NAN, f64::INFINITY, 0.0, 251.0] {
            invalid = original.clone();
            invalid[index] = Some(mass);
            assert!(snapshot.with_body_masses(&invalid).is_err());
        }
        assert!(
            snapshot
                .with_body_masses(&original[..original.len() - 1])
                .is_err()
        );
        let mut proposed = original.clone();
        proposed[index] = Some(2.5);
        let revised = snapshot.with_body_masses(&proposed).unwrap();
        assert_eq!(snapshot.bodies[index].input.mass_kg, original[index]);
        assert_eq!(revised.bodies[index].input.mass_kg, Some(2.5));
        assert_eq!(revised.saved_sha256, snapshot.saved_sha256);
        for (before, after) in snapshot.bodies.iter().zip(&revised.bodies) {
            assert_eq!(before.id, after.id);
            assert_eq!(before.input.pose, after.input.pose);
        }
        revised.start(true, 0.6).unwrap();
    }

    #[test]
    fn individual_slide_mass_changes_the_simulated_response() {
        let snapshot = demo();
        let mut masses: Vec<_> = snapshot.bodies.iter().map(|b| b.input.mass_kg).collect();
        let mut travel = Vec::new();
        for mass in [0.4, 1.2] {
            masses[3] = Some(mass);
            let mut world = snapshot
                .with_body_masses(&masses)
                .unwrap()
                .start(true, 0.6)
                .unwrap();
            world.impulse(3, [0.05, 0.0, 0.0]).unwrap();
            for _ in 0..24 {
                world.step().unwrap();
            }
            travel.push(world.frame().joint_coordinate[2]);
        }
        println!("0.4 kg and 1.2 kg slider displacement: {travel:?} m");
        assert!(travel[1] > 0.0 && travel[0] > 2.5 * travel[1]);
        assert!(travel[0] < 0.18);
    }

    #[test]
    fn native_four_bar_matches_analytic_kinematics_in_both_directions() {
        let report = check_four_bar_demo().unwrap();
        eprintln!("{report:?}");
    }

    #[test]
    fn native_four_bar_stops_at_the_approaching_toggle() {
        let mut world = four_bar_demo().start(true, 0.6).unwrap();
        world.configure_drive(Some(0), -1.0).unwrap();
        let stop = (0..1200).find_map(|_| world.step().err());
        assert!(
            stop.is_some_and(|message| message.contains("toggle")),
            "{stop:?}"
        );
        assert_eq!(world.step(), Err("reset the scene before continuing"));
    }

    #[test]
    fn only_the_supported_planar_four_bar_can_close_a_loop() {
        let initial = four_bar_demo();
        let mut reordered = initial.clone();
        reordered.joints.rotate_right(2);
        let j = &mut reordered.joints[0].1;
        j.endpoints.swap(0, 1);
        j.frames.swap(0, 1);
        assert!(
            reordered
                .start(false, 0.6)
                .unwrap()
                .frame()
                .closed_loop
                .is_some()
        );

        let mut invalid = initial.clone();
        invalid.joints[3] = invalid.joints[0].clone();
        assert!(
            invalid
                .start(false, 0.6)
                .err()
                .unwrap()
                .contains("repeated constraints")
        );
        let mut invalid = initial.clone();
        let j = &mut invalid.joints[2].1;
        for pose in &mut j.frames {
            pose.position_m[2] += 0.015;
        }
        assert!(
            invalid
                .start(false, 0.6)
                .err()
                .unwrap()
                .contains("coplanar")
        );
        let mut invalid = initial.clone();
        for pose in &mut invalid.joints[0].1.frames {
            let root = std::f64::consts::FRAC_1_SQRT_2;
            let authored = RigidTransform {
                translation_m: pose.position_m,
                rotation_xyzw: pose.rotation_xyzw,
            };
            *pose = sim_pose(authored.compose(RigidTransform {
                translation_m: [0.0; 3],
                rotation_xyzw: [root, 0.0, 0.0, root],
            }));
        }
        assert!(
            invalid
                .start(false, 0.6)
                .err()
                .unwrap()
                .contains("parallel")
        );
        let mut invalid = initial.clone();
        let [a, _, c, _] = demo_pivots(&initial, &initial.start(false, 0.6).unwrap().frame());
        let midpoint = std::array::from_fn(|i| (a[i] + c[i]) * 0.5);
        let j = &mut invalid.joints[1].1;
        for (endpoint, frame) in j.endpoints.into_iter().zip(&mut j.frames) {
            let b = invalid.bodies[endpoint].input.pose;
            frame.position_m = RigidTransform {
                translation_m: b.position_m,
                rotation_xyzw: b.rotation_xyzw,
            }
            .inverse()
            .transform_point(midpoint);
        }
        assert!(invalid.start(false, 0.6).err().unwrap().contains("toggle"));
        let mut invalid = initial.clone();
        invalid.joints[0].1.kind = JointKind::Revolute {
            radians: Some([-0.1, 0.1]),
        };
        assert!(
            invalid
                .start(false, 0.6)
                .err()
                .unwrap()
                .contains("closed loops")
        );
        let mut invalid = initial.clone();
        invalid.bodies[2].input.mass_kg = None;
        assert!(
            invalid
                .start(false, 0.6)
                .err()
                .unwrap()
                .contains("closed loops")
        );
        let mut invalid = initial;
        invalid.bodies.push(invalid.bodies[3].clone());
        assert!(
            invalid
                .start(false, 0.6)
                .err()
                .unwrap()
                .contains("closed loops")
        );
    }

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
