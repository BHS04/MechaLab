//! Read-only native feature topology and immutable feature-result references.
//! Never interpret a viewport triangle number as a B-rep face or edge.

use mecha_domain::{ExtrudeFeatureState, ProjectDocument};
use mecha_geometry::{
    BackendId, GeometryKernel, KernelCapability, KernelError, SerializedShape,
    topology::{TopologyAddress, TopologyCatalog, TopologyElement},
};
use mecha_project::{AssetObject, sha256_hex};
use serde::{Deserialize, Serialize};
use thiserror::Error;
use uuid::Uuid;

const ADDRESS_VERSION: u32 = 1;

/// Persistent-address envelope for a specific immutable result, not a
/// topological naming guarantee across parameter edits or Boolean operations.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct ResultIdentity {
    address_version: u32,
    project_id: Uuid,
    feature_id: Uuid,
    asset_id: Uuid,
    input_fingerprint_sha256: String,
    evaluator_version: String,
    brep_sha256: String,
    byte_length: u64,
    backend_id: BackendId,
    backend_version: String,
    format: String,
}

#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NativeTopologyReference {
    identity: ResultIdentity,
    pub address: TopologyAddress,
}

#[derive(Clone, Debug)]
pub struct NativeTopologyReview {
    identity: ResultIdentity,
    catalog: TopologyCatalog,
}

#[derive(Debug, Error, PartialEq)]
pub enum NativeTopologyError {
    #[error("feature has no current, provenance-matched native B-rep result")]
    NoCurrentResult,
    #[error("native topology object does not match its declared digest and length")]
    ObjectMismatch,
    #[error("native topology reference belongs to another or outdated feature result")]
    StaleReference,
    #[error("native topology address is outside the verified catalog")]
    MissingElement,
    #[error("Select an analytic planar native face")]
    NotPlanar,
    #[error(
        "Select the single visible occurrence of this result; shared or superseded results are not editable here"
    )]
    AmbiguousOccurrence,
    #[error("Add a rigid assembly body to this occurrence before creating a face datum")]
    MissingBody,
    #[error("Face offset must be finite and between 0 and 1000 mm")]
    InvalidOffset,
    #[error(transparent)]
    Placement(#[from] crate::sketch_placement::SketchPlacementError),
    #[error(transparent)]
    Kernel(#[from] KernelError),
}

fn current_identity(
    document: &ProjectDocument,
    feature_id: Uuid,
) -> Result<ResultIdentity, NativeTopologyError> {
    let missing = || NativeTopologyError::NoCurrentResult;
    let feature = document
        .extrude_features
        .iter()
        .find(|f| f.id == feature_id && f.state == ExtrudeFeatureState::UpToDate)
        .ok_or_else(missing)?;
    let asset_id = feature.result_geometry_asset_id.ok_or_else(missing)?;
    let asset = document
        .generated_geometry_assets
        .iter()
        .find(|a| a.id == asset_id)
        .ok_or_else(missing)?;
    let fingerprint = feature
        .input_fingerprint_sha256
        .as_ref()
        .ok_or_else(missing)?;
    let evaluator = feature.evaluator_version.as_ref().ok_or_else(missing)?;
    if !document.generated_geometry_provenance.iter().any(|p| {
        p.geometry_asset_id == asset_id
            && p.feature_id == feature_id
            && &p.input_fingerprint_sha256 == fingerprint
            && &p.evaluator_version == evaluator
    }) {
        return Err(missing());
    }
    Ok(ResultIdentity {
        address_version: ADDRESS_VERSION,
        project_id: document.project_id,
        feature_id,
        asset_id,
        input_fingerprint_sha256: fingerprint.clone(),
        evaluator_version: evaluator.clone(),
        brep_sha256: asset.brep_sha256.clone().ok_or_else(missing)?,
        byte_length: asset.brep_byte_length.ok_or_else(missing)?,
        backend_id: BackendId::new(asset.brep_kernel_id.clone().ok_or_else(missing)?)?,
        backend_version: asset.brep_kernel_version.clone().ok_or_else(missing)?,
        format: asset.brep_format.clone().ok_or_else(missing)?,
    })
}

impl NativeTopologyReview {
    /// Perform on a geometry worker, using the actual native object loaded
    /// from the sidecar or staged publication. Verify it again even if the
    /// caller says it was loaded through the verified object store.
    pub fn inspect(
        document: &ProjectDocument,
        feature_id: Uuid,
        object: &AssetObject,
        kernel: &dyn GeometryKernel,
    ) -> Result<Self, NativeTopologyError> {
        let identity = current_identity(document, feature_id)?;
        if object.sha256 != identity.brep_sha256
            || object.bytes.len() as u64 != identity.byte_length
            || sha256_hex(&object.bytes) != identity.brep_sha256
        {
            return Err(NativeTopologyError::ObjectMismatch);
        }
        let desc = kernel.descriptor();
        desc.validate()?;
        if !desc.supports(KernelCapability::TopologyInspection) {
            return Err(
                KernelError::UnsupportedCapability(KernelCapability::TopologyInspection).into(),
            );
        }
        if desc.backend_id != identity.backend_id
            || desc.backend_version != identity.backend_version
        {
            return Err(KernelError::InvalidSerializedShape.into());
        }
        let native = SerializedShape {
            backend_id: identity.backend_id.clone(),
            format: identity.format.clone(),
            backend_version: identity.backend_version.clone(),
            bytes: object.bytes.clone(),
        };
        native.validate()?;
        let shape = kernel.deserialize_shape(&native)?;
        let report = kernel.validate_shape(&shape)?;
        report.validate()?;
        if !report.is_valid || report.solid_count != 1 {
            return Err(KernelError::InvalidKernelResult.into());
        }
        let catalog = kernel.inspect_topology(&shape)?;
        catalog.validate()?;
        Ok(Self { identity, catalog })
    }

    pub fn catalog(&self) -> &TopologyCatalog {
        &self.catalog
    }

    fn ensure_current(&self, document: &ProjectDocument) -> Result<(), NativeTopologyError> {
        if current_identity(document, self.identity.feature_id)
            .ok()
            .as_ref()
            != Some(&self.identity)
        {
            return Err(NativeTopologyError::StaleReference);
        }
        Ok(())
    }

    pub fn reference(
        &self,
        document: &ProjectDocument,
        address: TopologyAddress,
    ) -> Result<NativeTopologyReference, NativeTopologyError> {
        self.ensure_current(document)?;
        self.catalog
            .resolve(address)
            .ok_or(NativeTopologyError::MissingElement)?;
        Ok(NativeTopologyReference {
            identity: self.identity.clone(),
            address,
        })
    }

    /// Snapshot a verified planar face in the selected body's local coordinates.
    /// This is an authored fixed datum, NOT a semantic face attachment after rebuild.
    pub fn fixed_face_sketch(
        &self,
        document: &ProjectDocument,
        reference: &NativeTopologyReference,
        occurrence: Uuid,
        inward: bool,
        offset_m: f64,
    ) -> Result<(mecha_domain::ReferenceFrame, mecha_domain::Sketch), NativeTopologyError> {
        use crate::sketch_placement::{RigidTransform, resolve_rigid_component_transform};
        use mecha_domain::{ReferenceFrame, Sketch, Transform};
        let TopologyElement::Face(face) = self.resolve(document, reference)? else {
            return Err(NativeTopologyError::NotPlanar);
        };
        let mut plane = face.planar_frame.ok_or(NativeTopologyError::NotPlanar)?;
        if !offset_m.is_finite() || !(0.0..=1.0).contains(&offset_m) {
            return Err(NativeTopologyError::InvalidOffset);
        }
        let mut copies = document
            .components
            .iter()
            .filter(|c| c.geometry_asset_id == Some(self.identity.asset_id));
        if copies.next().is_none_or(|c| c.id != occurrence)
            || copies.next().is_some()
            || document
                .generated_geometry_provenance
                .iter()
                .any(|p| p.upstream_geometry_asset_id == Some(self.identity.asset_id))
        {
            return Err(NativeTopologyError::AmbiguousOccurrence);
        }
        let mut bodies = document
            .bodies
            .iter()
            .filter(|b| b.component_id == occurrence);
        let body = bodies.next().ok_or(NativeTopologyError::MissingBody)?;
        if bodies.next().is_some() {
            return Err(NativeTopologyError::MissingBody);
        }
        // Verify the entire occurrence transform is rigid. The owning body
        // and native geometry have the same local coordinate system.
        resolve_rigid_component_transform(document, occurrence)?;
        for i in 0..3 {
            plane.origin_m[i] += offset_m * plane.normal_unit[i];
        }
        if inward {
            plane.y_axis_unit = plane.y_axis_unit.map(|v| -v);
            plane.normal_unit = plane.normal_unit.map(|v| -v);
        }
        let placement = RigidTransform::from_plane(plane)?;
        let frame = ReferenceFrame::new(
            format!("Fixed face datum {}", reference.address.index),
            body.id,
            Transform {
                position_m: placement.translation_m,
                rotation_xyzw: placement.rotation_xyzw,
                scale: [1.0; 3],
            },
        );
        let sketch = Sketch::new("Face sketch (fixed datum)", Some(frame.id));
        Ok((frame, sketch))
    }

    pub fn resolve(
        &self,
        document: &ProjectDocument,
        reference: &NativeTopologyReference,
    ) -> Result<TopologyElement<'_>, NativeTopologyError> {
        self.ensure_current(document)?;
        if reference.identity != self.identity {
            return Err(NativeTopologyError::StaleReference);
        }
        self.catalog
            .resolve(reference.address)
            .ok_or(NativeTopologyError::MissingElement)
    }
}
