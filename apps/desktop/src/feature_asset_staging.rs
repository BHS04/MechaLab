//! Converts successful worker output into immutable, content-addressed project assets.
//!
//! This module does not publish document changes or write sidecar objects. The
//! caller stages both byte buffers, verifies their hashes, then passes the
//! returned publication to the revision-checked application transaction.

use mecha_application::{
    DocumentSession, FEATURE_EVALUATOR_VERSION, FeatureEvaluationOutput, FeatureRecomputeTicket,
    FeatureResultPublication, publish_feature_results,
};
use mecha_domain::{GeometryAsset, GeometryFormat, LengthUnit, UpAxis};
use mecha_project::{AssetObject, sha256_hex};
use uuid::Uuid;

/// Immutable byte objects that must be staged before the manifest publication.
#[derive(Debug)]
pub(crate) struct StagedFeaturePublication {
    pub publication: FeatureResultPublication,
    pub mesh_object: AssetObject,
    pub brep_object: AssetObject,
    pub document_revision: u64,
    pub feature_id: Uuid,
    pub input_fingerprint_sha256: String,
}

/// Build a complete feature publication from owned, validated worker output.
/// The generated asset records the input fingerprint as its source identity;
/// it never pretends the geometry originated in a STEP/STL import.
pub(crate) fn build_feature_publication(
    mut output: FeatureEvaluationOutput,
) -> Result<StagedFeaturePublication, String> {
    if output.feature_id != output.feature.id
        || output.feature.id.is_nil()
        || output.feature.input_fingerprint_sha256.as_deref()
            != Some(output.input_fingerprint_sha256.as_str())
        || output.input_fingerprint_sha256.len() != 64
        || !output
            .input_fingerprint_sha256
            .bytes()
            .all(|byte| byte.is_ascii_hexdigit() && !byte.is_ascii_uppercase())
    {
        return Err("feature worker output identity or fingerprint is inconsistent".to_owned());
    }
    output.mesh.validate().map_err(|error| error.to_string())?;
    output
        .serialized_shape
        .validate()
        .map_err(|error| error.to_string())?;
    if output.serialized_shape.bytes.is_empty()
        || output.serialized_shape.backend_id.trim().is_empty()
        || output.serialized_shape.format.trim().is_empty()
        || output.serialized_shape.backend_version.trim().is_empty()
    {
        return Err("feature worker returned incomplete native BREP metadata".to_owned());
    }

    let mesh_bytes = crate::viewport::encode_feature_mesh(&output.mesh)?;
    let brep_bytes = output.serialized_shape.bytes.clone();
    let mesh_byte_length = u64::try_from(mesh_bytes.len())
        .map_err(|_| "feature mesh byte length overflow".to_owned())?;
    let brep_byte_length = u64::try_from(brep_bytes.len())
        .map_err(|_| "feature BREP byte length overflow".to_owned())?;
    let mesh_object = AssetObject::from_bytes(mesh_bytes);
    let brep_object = AssetObject::from_bytes(brep_bytes);
    let mesh_sha256 = mesh_object.sha256.clone();
    let brep_sha256 = brep_object.sha256.clone();
    let asset_id = Uuid::new_v4();

    output.feature.result_geometry_asset_id = Some(asset_id);
    let asset = GeometryAsset {
        id: asset_id,
        name: format!("{} result", output.feature.name),
        source_file_name: format!("feature-{}.mechafeature", output.feature.id),
        source_format: GeometryFormat::NativeFeature,
        // A feature fingerprint identifies the complete parametric input set.
        source_sha256: output.input_fingerprint_sha256.clone(),
        source_byte_length: 32,
        mesh_sha256,
        mesh_byte_length,
        brep_sha256: Some(brep_sha256),
        brep_byte_length: Some(brep_byte_length),
        brep_kernel_id: Some(output.serialized_shape.backend_id),
        brep_format: Some(output.serialized_shape.format),
        brep_kernel_version: Some(output.serialized_shape.backend_version),
        vertex_count: u64::try_from(output.mesh.positions_m.len())
            .map_err(|_| "feature vertex count overflow".to_owned())?,
        index_count: u64::try_from(output.mesh.indices.len())
            .map_err(|_| "feature index count overflow".to_owned())?,
        source_unit: LengthUnit::Meter,
        source_up_axis: UpAxis::Z,
        importer: "mechalab-feature-evaluator".to_owned(),
        importer_version: FEATURE_EVALUATOR_VERSION.to_owned(),
        warnings: Vec::new(),
        face_appearances: Vec::new(),
        cylindrical_features: Vec::new(),
    };

    Ok(StagedFeaturePublication {
        publication: FeatureResultPublication {
            feature: output.feature,
            asset,
        },
        mesh_object,
        brep_object,
        document_revision: output.document_revision,
        feature_id: output.feature_id,
        input_fingerprint_sha256: output.input_fingerprint_sha256,
    })
}

/// Publish only if the worker ticket still describes the live document.
/// Binary objects are returned to the caller for the project's durable save
/// transaction; the document transaction itself remains one undoable batch.
pub(crate) fn publish_staged_feature(
    session: &mut DocumentSession,
    ticket: &FeatureRecomputeTicket,
    current_fingerprint_sha256: &str,
    staged: StagedFeaturePublication,
) -> Result<(mecha_application::CommandReceipt, Vec<AssetObject>), String> {
    let live_revision = session.revision();
    if ticket.document_revision != live_revision
        || staged.document_revision != live_revision
        || ticket.feature_id != staged.feature_id
        || ticket.input_fingerprint_sha256 != staged.input_fingerprint_sha256
        || current_fingerprint_sha256 != staged.input_fingerprint_sha256
        || staged.publication.feature.id != staged.feature_id
        || staged
            .publication
            .feature
            .input_fingerprint_sha256
            .as_deref()
            != Some(staged.input_fingerprint_sha256.as_str())
    {
        return Err(
            "feature result became stale before publication; no document changes were made"
                .to_owned(),
        );
    }

    let receipt = publish_feature_results(session, live_revision, vec![staged.publication])
        .map_err(|error| error.to_string())?;
    Ok((receipt, vec![staged.mesh_object, staged.brep_object]))
}
