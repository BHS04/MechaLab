//! Project validation and persistence.
//!
//! Schema v1 stores one strict JSON project document. The directory package
//! layout and external asset registry are deliberately deferred until the
//! project model owns persistent external assets.

use mecha_domain::{CURRENT_SCHEMA_VERSION, PROJECT_FORMAT, ProjectDocument};
use std::{
    collections::HashSet,
    fs::{self, File},
    io::Write,
    path::{Path, PathBuf},
};
use thiserror::Error;
use uuid::Uuid;

#[derive(Debug, Error)]
pub enum ProjectError {
    #[error("I/O error at {path}: {source}")]
    Io {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },
    #[error("Project JSON is invalid: {0}")]
    Json(#[from] serde_json::Error),
    #[error("Unsupported project format: {0}")]
    UnsupportedFormat(String),
    #[error("Unsupported project schema version {found}; this build supports version {supported}")]
    UnsupportedSchema { found: u32, supported: u32 },
    #[error("Invalid project: {0}")]
    InvalidProject(String),
}

fn io_error(path: &Path, source: std::io::Error) -> ProjectError {
    ProjectError::Io {
        path: path.to_path_buf(),
        source,
    }
}

/// Validate structural invariants before writing or accepting a project.
pub fn validate_project(project: &ProjectDocument) -> Result<(), ProjectError> {
    if project.format != PROJECT_FORMAT {
        return Err(ProjectError::UnsupportedFormat(project.format.clone()));
    }

    if project.schema_version != CURRENT_SCHEMA_VERSION {
        return Err(ProjectError::UnsupportedSchema {
            found: project.schema_version,
            supported: CURRENT_SCHEMA_VERSION,
        });
    }

    if project.name.trim().is_empty() {
        return Err(ProjectError::InvalidProject(
            "project name cannot be empty".to_owned(),
        ));
    }

    // IDs share one project-wide namespace. A component may not reuse the
    // project's own ID or another component's ID.
    let mut persistent_ids = HashSet::<Uuid>::with_capacity(1 + project.components.len());
    persistent_ids.insert(project.project_id);

    for component in &project.components {
        if component.name.trim().is_empty() {
            return Err(ProjectError::InvalidProject(format!(
                "component {} has an empty name",
                component.id
            )));
        }

        if !persistent_ids.insert(component.id) {
            return Err(ProjectError::InvalidProject(format!(
                "duplicate persistent ID {}",
                component.id
            )));
        }

        let transform = &component.transform;
        let all_values_are_finite = transform
            .position_m
            .iter()
            .chain(transform.rotation_xyzw.iter())
            .chain(transform.scale.iter())
            .all(|value| value.is_finite());

        if !all_values_are_finite {
            return Err(ProjectError::InvalidProject(format!(
                "component {} has a non-finite transform value",
                component.id
            )));
        }

        let [x, y, z, w] = transform.rotation_xyzw;
        let quaternion_norm = (x * x + y * y + z * z + w * w).sqrt();
        if (quaternion_norm - 1.0).abs() > 1.0e-3 {
            return Err(ProjectError::InvalidProject(format!(
                "component {} has a non-normalized rotation quaternion",
                component.id
            )));
        }

        if transform.scale.iter().any(|scale| *scale <= 0.0) {
            return Err(ProjectError::InvalidProject(format!(
                "component {} must have positive scale values",
                component.id
            )));
        }
    }

    Ok(())
}

/// Normalize a user-selected project path to the supported JSON project format.
///
/// A missing extension is filled in with `.json`. Other extensions are
/// rejected so a project document is not accidentally written over an unrelated
/// file type.
pub fn normalize_project_path(mut path: PathBuf) -> Result<PathBuf, ProjectError> {
    match path.extension().and_then(|extension| extension.to_str()) {
        None => {
            path.set_extension("json");
        }
        Some(extension) if extension.eq_ignore_ascii_case("json") => {}
        Some(extension) => {
            return Err(ProjectError::InvalidProject(format!(
                "unsupported project extension .{extension}; MechaLab projects currently use .json"
            )));
        }
    }

    Ok(path)
}

/// Save a project JSON document using a temporary sibling file.
///
/// The temporary file is synchronized before rename. On Linux, rename within
/// the same filesystem atomically replaces the destination name. This is not
/// yet a multi-process locking or full power-loss recovery protocol.
pub fn save_project(path: &Path, project: &ProjectDocument) -> Result<(), ProjectError> {
    validate_project(project)?;

    let parent = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    fs::create_dir_all(parent).map_err(|source| io_error(parent, source))?;

    let file_name = path
        .file_name()
        .ok_or_else(|| ProjectError::InvalidProject("project path has no file name".to_owned()))?
        .to_string_lossy();
    let temp_path = parent.join(format!(".{file_name}.tmp"));

    let serialized = serde_json::to_vec_pretty(project)?;
    let write_result = (|| -> Result<(), ProjectError> {
        let mut file = File::create(&temp_path).map_err(|source| io_error(&temp_path, source))?;
        file.write_all(&serialized)
            .map_err(|source| io_error(&temp_path, source))?;
        file.sync_all()
            .map_err(|source| io_error(&temp_path, source))?;
        fs::rename(&temp_path, path).map_err(|source| io_error(path, source))?;
        Ok(())
    })();

    if write_result.is_err() {
        let _ = fs::remove_file(&temp_path);
    }

    write_result
}

/// Load and validate a project JSON document.
///
/// Loading is read-only. A malformed, unsupported, or invalid project is never
/// rewritten as part of the load attempt.
pub fn load_project(path: &Path) -> Result<ProjectDocument, ProjectError> {
    let contents = fs::read_to_string(path).map_err(|source| io_error(path, source))?;
    let project: ProjectDocument = serde_json::from_str(&contents)?;
    validate_project(&project)?;
    Ok(project)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{Component, ProjectDocument};

    fn temporary_project_path() -> PathBuf {
        std::env::temp_dir().join(format!("mechalab-{}.json", Uuid::new_v4()))
    }

    #[test]
    fn project_round_trip_preserves_ids_and_transforms() {
        let path = temporary_project_path();
        let mut project = ProjectDocument::new("Test Rover");
        let mut chassis = Component::placeholder("Chassis");
        chassis.transform.position_m = [0.25, -0.4, 0.1];
        chassis.transform.rotation_xyzw = [
            0.0,
            0.0,
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ];
        chassis.transform.scale = [1.0, 0.75, 1.25];
        project.components.push(chassis);

        save_project(&path, &project).expect("project should save");
        let loaded = load_project(&path).expect("project should load");

        assert_eq!(loaded, project);
        fs::remove_file(path).expect("temporary project should be removed");
    }

    #[test]
    fn unsupported_schema_is_rejected() {
        let mut project = ProjectDocument::new("Future Project");
        project.schema_version += 1;

        let error = validate_project(&project).expect_err("future schema must fail");
        assert!(matches!(error, ProjectError::UnsupportedSchema { .. }));
    }

    #[test]
    fn duplicate_component_ids_are_rejected() {
        let mut project = ProjectDocument::new("Duplicate IDs");
        let first = Component::placeholder("First");
        let mut second = Component::placeholder("Second");
        second.id = first.id;
        project.components.extend([first, second]);

        let error = validate_project(&project).expect_err("duplicate IDs must fail");
        assert!(matches!(error, ProjectError::InvalidProject(_)));
    }

    #[test]
    fn component_id_may_not_reuse_project_id() {
        let mut project = ProjectDocument::new("Duplicate Project ID");
        let mut component = Component::placeholder("Same identity");
        component.id = project.project_id;
        project.components.push(component);

        let error = validate_project(&project).expect_err("IDs share one namespace");
        assert!(matches!(error, ProjectError::InvalidProject(_)));
    }

    #[test]
    fn unknown_top_level_fields_are_rejected() {
        let project = ProjectDocument::new("Strict Schema");
        let mut value = serde_json::to_value(project).unwrap();
        value["unrecognized_future_field"] = serde_json::json!(true);

        let error = serde_json::from_value::<ProjectDocument>(value)
            .expect_err("unknown fields must not be silently discarded");
        assert!(error.to_string().contains("unknown field"));
    }

    #[test]
    fn unknown_nested_fields_are_rejected() {
        let project = ProjectDocument::new("Strict Nested Schema");
        let mut value = serde_json::to_value(project).unwrap();
        value["components"] = serde_json::json!([{
            "id": Uuid::new_v4(),
            "name": "Chassis",
            "kind": "placeholder",
            "transform": {
                "position_m": [0.0, 0.0, 0.0],
                "rotation_xyzw": [0.0, 0.0, 0.0, 1.0],
                "scale": [1.0, 1.0, 1.0],
                "unexpected": "must be rejected"
            }
        }]);

        let error = serde_json::from_value::<ProjectDocument>(value)
            .expect_err("unknown transform fields must not be discarded");
        assert!(error.to_string().contains("unknown field"));
    }

    #[test]
    fn invalid_project_file_is_not_modified_by_load() {
        let path = temporary_project_path();
        let original = br#"{"format":"mechalab-project","schema_version":99,"project_id":"00000000-0000-4000-8000-000000000001","name":"Future Project","created_at_unix_ms":0,"components":[]}"#.to_vec();
        fs::write(&path, &original).expect("fixture should be written");

        let error = load_project(&path).expect_err("future project must fail to load");
        assert!(matches!(
            error,
            ProjectError::Json(_) | ProjectError::UnsupportedSchema { .. }
        ));
        assert_eq!(
            fs::read(&path).expect("original file should remain"),
            original
        );
        fs::remove_file(path).expect("fixture should be removed");
    }

    #[test]
    fn checked_in_starter_project_is_valid() {
        let project: ProjectDocument = serde_json::from_str(include_str!(
            "../../../examples/desktop-foundation/sample-project.json"
        ))
        .expect("starter project fixture should be valid JSON");

        validate_project(&project).expect("starter project fixture should satisfy invariants");
        assert_eq!(project.name, "Starter Rover");
        assert_eq!(project.components.len(), 1);
    }

    #[test]
    fn project_extension_is_added_when_missing() {
        let path =
            normalize_project_path(PathBuf::from("/tmp/rover")).expect("extension should be added");
        assert_eq!(path, PathBuf::from("/tmp/rover.json"));
    }

    #[test]
    fn project_extension_is_case_insensitive() {
        let path = normalize_project_path(PathBuf::from("/tmp/rover.JSON"))
            .expect("JSON extension should be accepted");
        assert_eq!(path, PathBuf::from("/tmp/rover.JSON"));
    }

    #[test]
    fn unsupported_project_extension_is_rejected() {
        let error = normalize_project_path(PathBuf::from("/tmp/rover.step"))
            .expect_err("STEP is not a project document");
        assert!(matches!(error, ProjectError::InvalidProject(_)));
    }

    #[test]
    fn non_normalized_quaternion_is_rejected() {
        let mut project = ProjectDocument::new("Invalid Transform");
        let mut component = Component::placeholder("Body");
        component.transform.rotation_xyzw = [0.0, 0.0, 0.0, 2.0];
        project.components.push(component);

        assert!(validate_project(&project).is_err());
    }
}
