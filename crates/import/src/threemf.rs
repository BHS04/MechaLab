//! Bounded 3MF Core package importer.
//!
//! Meshes stay local to reusable 3MF object definitions. Build items and
//! component references become distinct occurrences with parent-local transforms.

use crate::{ImportError, ImportResult, ImportedAssembly, ImportedDefinition, ImportedDefinitionKind,
    ImportedOccurrence, ImportedPart, make_part, sha256_hex, MAX_MESH_INDICES,
    MAX_MESH_VERTICES, MAX_SOURCE_BYTES, IMPORTER_VERSION};
use mecha_domain::{ComponentAppearance, GeometryFormat, LengthUnit, SourceFileLengthUnit, Transform, UpAxis};
use roxmltree::{Document, Node};
use std::{
    collections::{HashMap, HashSet},
    fs,
    io::{Cursor, Read, Seek},
    path::{Component, Path},
};
use zip::ZipArchive;

const MAX_PACKAGE_ENTRIES: usize = 10_000;
const MAX_PACKAGE_BYTES: u64 = 512 * 1024 * 1024;
const MAX_MODEL_XML_BYTES: u64 = 32 * 1024 * 1024;
const MAX_RELATIONSHIPS_XML_BYTES: u64 = 1024 * 1024;
const MAX_OBJECTS: usize = 250_000;
const MAX_OCCURRENCES: usize = 500_000;
const MAX_HIERARCHY_DEPTH: usize = 512;

#[derive(Clone, Copy)]
struct Unit {
    name: &'static str,
    meters_per_unit: f64,
    summary: LengthUnit,
}

#[derive(Clone)]
struct RawMesh {
    positions: Vec<[f32; 3]>,
    indices: Vec<u32>,
}

#[derive(Clone)]
struct ComponentRef {
    object_id: String,
    transform: Transform,
    component_index: usize,
}

#[derive(Clone)]
struct ObjectRecord {
    id: String,
    name: String,
    kind: ImportedDefinitionKind,
    mesh: Option<RawMesh>,
    components: Vec<ComponentRef>,
    appearance: Option<ComponentAppearance>,
    appearance_warning: Option<String>,
}

#[derive(Clone)]
struct BuildItem {
    object_id: String,
    part_number: Option<String>,
    transform: Transform,
    index: usize,
}

type BaseMaterialMap = HashMap<String, Vec<ComponentAppearance>>;

/// Import one 3MF Core package. Source file units, reusable object definitions,
/// build items, component hierarchy and local transforms are preserved. The
/// 3MF package does not provide a B-rep or CAD feature-history representation.
pub fn import_3mf_file(path: &Path) -> Result<(ImportResult, ImportedAssembly), ImportError> {
    let metadata = fs::metadata(path).map_err(|source| super::io_error(path, source))?;
    if !metadata.is_file() {
        return Err(ImportError::InvalidModel(
            "3MF source must be a regular file".to_owned(),
        ));
    }
    if metadata.len() > MAX_SOURCE_BYTES {
        return Err(ImportError::SourceTooLarge {
            limit: MAX_SOURCE_BYTES,
        });
    }
    let source_bytes = fs::read(path).map_err(|source| super::io_error(path, source))?;
    if source_bytes.len() as u64 != metadata.len() {
        return Err(ImportError::InvalidModel(
            "3MF source changed while it was being read".to_owned(),
        ));
    }
    let source_sha256 = sha256_hex(&source_bytes);

    let mut archive = ZipArchive::new(Cursor::new(source_bytes.as_slice()))
        .map_err(|error| ImportError::InvalidModel(format!("invalid 3MF ZIP package: {error}")))?;
    validate_archive(&mut archive)?;
    let model_path = model_part_path(&mut archive)?;
    let model_bytes = read_archive_entry(&mut archive, &model_path, MAX_MODEL_XML_BYTES)?;
    let model_text = std::str::from_utf8(&model_bytes)
        .map_err(|error| ImportError::InvalidModel(format!("3MF model XML is not UTF-8: {error}")))?;
    let document = Document::parse(model_text)
        .map_err(|error| ImportError::InvalidModel(format!("invalid 3MF model XML: {error}")))?;
    let model = document.root_element();
    if model.tag_name().name() != "model" {
        return Err(ImportError::InvalidModel(
            "3MF model part root element must be <model>".to_owned(),
        ));
    }

    let unit = parse_unit(model.attribute("unit").unwrap_or("millimeter"))?;
    let scale = unit.meters_per_unit as f32;
    if !scale.is_finite() || scale <= 0.0 {
        return Err(ImportError::InvalidModel(
            "3MF model unit conversion is not representable".to_owned(),
        ));
    }

    let mut warnings = Vec::new();
    if let Some(required) = model.attribute("requiredextensions")
        && !required.trim().is_empty()
    {
        return Err(ImportError::InvalidModel(format!(
            "3MF requires unsupported extension(s): {required}"
        )));
    }
    if let Some(recommended) = model.attribute("recommendedextensions")
        && !recommended.trim().is_empty()
    {
        warnings.push(format!(
            "Optional 3MF extension(s) are not interpreted by this importer: {recommended}."
        ));
    }

    let resources = direct_child(model, "resources")
        .ok_or_else(|| ImportError::InvalidModel("3MF model has no <resources> element".to_owned()))?;
    let base_materials = parse_base_materials(resources)?;
    let mut objects = HashMap::new();
    let mut object_order = Vec::new();
    for node in resources.children().filter(|node| node.is_element()) {
        if node.tag_name().name() != "object" {
            if matches!(
                node.tag_name().name(),
                "colorgroup" | "texture2dgroup" | "compositematerials" | "multiproperties"
            ) {
                warnings.push(format!(
                    "3MF resource <{}> is not fully supported; non-uniform visual properties may be omitted.",
                    node.tag_name().name()
                ));
            }
            continue;
        }
        if object_order.len() >= MAX_OBJECTS {
            return Err(ImportError::MeshTooLarge);
        }
        let object = parse_object(node, scale, &base_materials)?;
        if objects.insert(object.id.clone(), object.clone()).is_some() {
            return Err(ImportError::InvalidModel(format!(
                "duplicate 3MF object resource ID {}",
                object.id
            )));
        }
        object_order.push(object.id);
    }
    if objects.is_empty() {
        return Err(ImportError::NoGeometry);
    }

    for object in objects.values() {
        for component in &object.components {
            if !objects.contains_key(&component.object_id) {
                return Err(ImportError::InvalidModel(format!(
                    "3MF object {} references missing component object {}",
                    object.id, component.object_id
                )));
            }
        }
    }

    let build = direct_child(model, "build")
        .ok_or_else(|| ImportError::InvalidModel("3MF model has no <build> element".to_owned()))?;
    let mut build_items = Vec::new();
    for node in build
        .children()
        .filter(|node| node.is_element() && node.tag_name().name() == "item")
    {
        let object_id = required_attribute(node, "objectid", "3MF build item")?.to_owned();
        if !objects.contains_key(&object_id) {
            return Err(ImportError::InvalidModel(format!(
                "3MF build item references missing object {object_id}"
            )));
        }
        let index = build_items.len();
        build_items.push(BuildItem {
            object_id,
            part_number: node.attribute("partnumber").map(str::to_owned),
            transform: parse_transform(node.attribute("transform"), unit.meters_per_unit)?,
            index,
        });
    }
    if build_items.is_empty() {
        return Err(ImportError::NoGeometry);
    }

    // Only resources reachable from the build section are materialized.
    let mut reachable = HashSet::new();
    for item in &build_items {
        mark_reachable(
            &item.object_id,
            &objects,
            &mut reachable,
            &mut HashSet::new(),
            0,
        )?;
    }

    let mut parts = Vec::new();
    let mut geometry_index_by_object = HashMap::new();
    for object_id in &object_order {
        if !reachable.contains(object_id) {
            continue;
        }
        let object = objects
            .get(object_id)
            .expect("reachable object was parsed into the object table");
        if let Some(mesh) = &object.mesh {
            let mut part_warnings = Vec::new();
            if let Some(message) = &object.appearance_warning {
                part_warnings.push(message.clone());
            }
            let part_index = parts.len();
            let part = make_part(
                object.name.clone(),
                mesh.positions.clone(),
                mesh.indices.clone(),
                scale,
                UpAxis::Z,
                part_warnings,
            )?;
            geometry_index_by_object.insert(object_id.clone(), part_index);
            parts.push(part);
        }
        if let Some(message) = &object.appearance_warning {
            warnings.push(format!("{}: {message}", object.name));
        }
    }
    if parts.is_empty() {
        return Err(ImportError::NoGeometry);
    }

    let mut definitions = Vec::with_capacity(reachable.len());
    for object_id in &object_order {
        if !reachable.contains(object_id) {
            continue;
        }
        let object = objects
            .get(object_id)
            .expect("reachable object was parsed into the object table");
        definitions.push(ImportedDefinition {
            source_id: format!("3mf-object:{object_id}"),
            name: object.name.clone(),
            kind: object.kind,
            geometry_part_index: geometry_index_by_object.get(object_id).copied(),
            appearance: object.appearance,
        });
    }

    let mut occurrences = Vec::new();
    let mut active = HashSet::new();
    for item in &build_items {
        let object = objects
            .get(&item.object_id)
            .expect("build item object was validated above");
        let occurrence_id = format!("3mf-build:{}:object:{}", item.index, item.object_id);
        let name = item
            .part_number
            .as_deref()
            .filter(|name| !name.trim().is_empty())
            .unwrap_or(&object.name)
            .to_owned();
        append_occurrence(
            &item.object_id,
            &occurrence_id,
            &name,
            None,
            item.transform,
            &objects,
            &mut occurrences,
            &mut active,
            0,
        )?;
    }

    let assembly = ImportedAssembly {
        source_document_id: Some(format!("3mf:{source_sha256}")),
        definitions,
        occurrences,
    };
    assembly
        .validate(parts.len())
        .map_err(|error| ImportError::InvalidModel(format!("invalid 3MF component graph: {error}")))?;

    let import = ImportResult {
        format: GeometryFormat::ThreeMf,
        source_bytes,
        source_sha256,
        source_unit: unit.summary,
        source_file_length_units: vec![SourceFileLengthUnit {
            name: unit.name.to_owned(),
            meters_per_unit: unit.meters_per_unit,
        }],
        source_up_axis: UpAxis::Z,
        importer: "mecha-3mf-core".to_owned(),
        importer_version: IMPORTER_VERSION.to_owned(),
        warnings,
        parts,
    };
    Ok((import, assembly))
}

fn validate_archive<R: Read + Seek>(archive: &mut ZipArchive<R>) -> Result<(), ImportError> {
    if archive.len() == 0 || archive.len() > MAX_PACKAGE_ENTRIES {
        return Err(ImportError::InvalidModel(
            "3MF package contains an unsupported number of ZIP entries".to_owned(),
        ));
    }
    let mut total = 0_u64;
    for index in 0..archive.len() {
        let entry = archive
            .by_index(index)
            .map_err(|error| ImportError::InvalidModel(format!("invalid 3MF ZIP entry: {error}")))?;
        let name = entry.name();
        if !safe_package_path(name) {
            return Err(ImportError::InvalidModel(format!(
                "unsafe path in 3MF package: {name:?}"
            )));
        }
        if entry.is_symlink() {
            return Err(ImportError::InvalidModel(format!(
                "symbolic links are not allowed in 3MF packages: {name:?}"
            )));
        }
        total = total
            .checked_add(entry.size())
            .ok_or(ImportError::MeshTooLarge)?;
        if total > MAX_PACKAGE_BYTES {
            return Err(ImportError::MeshTooLarge);
        }
    }
    Ok(())
}

fn safe_package_path(name: &str) -> bool {
    !name.is_empty()
        && !name.starts_with('/')
        && !name.contains('\\')
        && Path::new(name).components().all(|component| {
            matches!(component, Component::Normal(_) | Component::CurDir)
        })
        && !name.split('/').any(|segment| segment == "..")
}

fn model_part_path<R: Read + Seek>(
    archive: &mut ZipArchive<R>,
) -> Result<String, ImportError> {
    let relationships = read_archive_entry(archive, "_rels/.rels", MAX_RELATIONSHIPS_XML_BYTES)?;
    let text = std::str::from_utf8(&relationships)
        .map_err(|error| ImportError::InvalidModel(format!("3MF relationships are not UTF-8: {error}")))?;
    let document = Document::parse(text).map_err(|error| {
        ImportError::InvalidModel(format!("invalid 3MF package relationships: {error}"))
    })?;
    let relationship = document
        .descendants()
        .find(|node| {
            node.is_element()
                && node.tag_name().name() == "Relationship"
                && node
                    .attribute("Type")
                    .is_some_and(|kind| kind.trim_end_matches('/').ends_with("3dmodel"))
        })
        .ok_or_else(|| {
            ImportError::InvalidModel(
                "3MF package has no root relationship to a 3D model part".to_owned(),
            )
        })?;
    if relationship.attribute("TargetMode") == Some("External") {
        return Err(ImportError::InvalidModel(
            "external 3MF model relationships are not supported".to_owned(),
        ));
    }
    let target = required_attribute(relationship, "Target", "3MF model relationship")?;
    let target = target.strip_prefix('/').unwrap_or(target);
    if !safe_package_path(target) || target.ends_with('/') {
        return Err(ImportError::InvalidModel(format!(
            "unsafe 3MF model part target {target:?}"
        )));
    }
    Ok(target.to_owned())
}

fn read_archive_entry<R: Read + Seek>(
    archive: &mut ZipArchive<R>,
    name: &str,
    limit: u64,
) -> Result<Vec<u8>, ImportError> {
    let file = archive
        .by_name(name)
        .map_err(|error| ImportError::InvalidModel(format!("3MF package is missing {name}: {error}")))?;
    let expected_size = file.size();
    if expected_size > limit {
        return Err(ImportError::MeshTooLarge);
    }
    let mut reader = file.take(limit.saturating_add(1));
    let mut bytes = Vec::with_capacity(expected_size as usize);
    reader
        .read_to_end(&mut bytes)
        .map_err(|error| ImportError::InvalidModel(format!("cannot read 3MF part {name}: {error}")))?;
    if bytes.len() as u64 != expected_size || bytes.len() as u64 > limit {
        return Err(ImportError::InvalidModel(format!(
            "3MF part {name} did not match its declared ZIP size"
        )));
    }
    Ok(bytes)
}

fn parse_unit(value: &str) -> Result<Unit, ImportError> {
    match value {
        "micron" => Ok(Unit {
            name: "micron",
            meters_per_unit: 1.0e-6,
            summary: LengthUnit::Unknown,
        }),
        "millimeter" => Ok(Unit {
            name: "millimeter",
            meters_per_unit: 0.001,
            summary: LengthUnit::Millimeter,
        }),
        "centimeter" => Ok(Unit {
            name: "centimeter",
            meters_per_unit: 0.01,
            summary: LengthUnit::Centimeter,
        }),
        "inch" => Ok(Unit {
            name: "inch",
            meters_per_unit: 0.0254,
            summary: LengthUnit::Inch,
        }),
        "foot" => Ok(Unit {
            name: "foot",
            meters_per_unit: 0.3048,
            summary: LengthUnit::Foot,
        }),
        "meter" => Ok(Unit {
            name: "meter",
            meters_per_unit: 1.0,
            summary: LengthUnit::Meter,
        }),
        _ => Err(ImportError::InvalidModel(format!(
            "unsupported 3MF length unit {value:?}"
        ))),
    }
}

fn parse_base_materials(
    resources: Node<'_, '_>,
) -> Result<BaseMaterialMap, ImportError> {
    let mut map = HashMap::new();
    for resource in resources.children().filter(|node| {
        node.is_element() && node.tag_name().name() == "basematerials"
    }) {
        let id = required_attribute(resource, "id", "3MF basematerials")?.to_owned();
        let mut colors = Vec::new();
        for base in resource.children().filter(|node| {
            node.is_element() && node.tag_name().name() == "base"
        }) {
            let value = required_attribute(base, "displaycolor", "3MF base material")?;
            colors.push(parse_color(value)?);
        }
        if colors.is_empty() || map.insert(id.clone(), colors).is_some() {
            return Err(ImportError::InvalidModel(format!(
                "3MF basematerials resource {id} is empty or duplicated"
            )));
        }
    }
    Ok(map)
}

fn parse_color(value: &str) -> Result<ComponentAppearance, ImportError> {
    let hex = value
        .strip_prefix('#')
        .ok_or_else(|| ImportError::InvalidModel(format!("invalid 3MF color {value:?}")))?;
    if hex.len() != 6 && hex.len() != 8 {
        return Err(ImportError::InvalidModel(format!(
            "3MF color must be #RRGGBB or #RRGGBBAA: {value:?}"
        )));
    }
    let mut channels = [255_u8; 4];
    for index in 0..(hex.len() / 2) {
        channels[index] = u8::from_str_radix(&hex[index * 2..index * 2 + 2], 16)
            .map_err(|error| ImportError::InvalidModel(format!("invalid 3MF color: {error}")))?;
    }
    Ok(ComponentAppearance {
        base_color_srgba: channels.map(|channel| f32::from(channel) / 255.0),
    })
}

fn parse_object(
    node: Node<'_, '_>,
    scale: f32,
    materials: &BaseMaterialMap,
) -> Result<ObjectRecord, ImportError> {
    let id = required_attribute(node, "id", "3MF object")?.to_owned();
    let name = node
        .attribute("name")
        .filter(|name| !name.trim().is_empty())
        .map(str::to_owned)
        .unwrap_or_else(|| format!("3MF object {id}"));
    let object_type = node.attribute("type").unwrap_or("model");
    if object_type != "model" {
        return Err(ImportError::InvalidModel(format!(
            "3MF object {id} has unsupported type {object_type:?}"
        )));
    }

    let mesh_node = direct_child(node, "mesh");
    let components_node = direct_child(node, "components");
    if mesh_node.is_some() && components_node.is_some() {
        return Err(ImportError::InvalidModel(format!(
            "3MF object {id} contains both a mesh and components"
        )));
    }

    if let Some(mesh_node) = mesh_node {
        let vertices_node = direct_child(mesh_node, "vertices")
            .ok_or_else(|| ImportError::InvalidModel(format!("3MF object {id} has no vertices")))?;
        let triangles_node = direct_child(mesh_node, "triangles")
            .ok_or_else(|| ImportError::InvalidModel(format!("3MF object {id} has no triangles")))?;
        let mut positions = Vec::new();
        for vertex in vertices_node.children().filter(|child| {
            child.is_element() && child.tag_name().name() == "vertex"
        }) {
            if positions.len() >= MAX_MESH_VERTICES {
                return Err(ImportError::MeshTooLarge);
            }
            let x = parse_f32_attribute(vertex, "x", "3MF vertex")?;
            let y = parse_f32_attribute(vertex, "y", "3MF vertex")?;
            let z = parse_f32_attribute(vertex, "z", "3MF vertex")?;
            positions.push([x, y, z]);
        }
        if positions.is_empty() {
            return Err(ImportError::InvalidModel(format!(
                "3MF object {id} has no mesh vertices"
            )));
        }

        let triangle_nodes: Vec<_> = triangles_node
            .children()
            .filter(|child| child.is_element() && child.tag_name().name() == "triangle")
            .collect();
        if triangle_nodes.is_empty() || triangle_nodes.len().saturating_mul(3) > MAX_MESH_INDICES {
            return Err(ImportError::MeshTooLarge);
        }
        let mut indices = Vec::with_capacity(triangle_nodes.len() * 3);
        for triangle in &triangle_nodes {
            for attribute in ["v1", "v2", "v3"] {
                let index = parse_u32_attribute(*triangle, attribute, "3MF triangle")?;
                if index as usize >= positions.len() {
                    return Err(ImportError::InvalidModel(format!(
                        "3MF object {id} triangle index {index} is outside the vertex table"
                    )));
                }
                indices.push(index);
            }
        }
        let (appearance, appearance_warning) = uniform_mesh_appearance(&triangle_nodes, materials)?;
        let mesh = RawMesh { positions, indices };
        // Validate and encode a temporary copy here to reject malformed geometry
        // before constructing the document graph.
        let _ = make_part(
            name.clone(),
            mesh.positions.clone(),
            mesh.indices.clone(),
            scale,
            UpAxis::Z,
            Vec::new(),
        )?;
        Ok(ObjectRecord {
            id,
            name,
            kind: ImportedDefinitionKind::Part,
            mesh: Some(mesh),
            components: Vec::new(),
            appearance,
            appearance_warning,
        })
    } else if let Some(components_node) = components_node {
        let mut components = Vec::new();
        for component in components_node.children().filter(|child| {
            child.is_element() && child.tag_name().name() == "component"
        }) {
            let object_id =
                required_attribute(component, "objectid", "3MF component")?.to_owned();
            let component_index = components.len();
            let transform = parse_transform(component.attribute("transform"), scale as f64)?;
            components.push(ComponentRef {
                object_id,
                transform,
                component_index,
            });
        }
        if components.is_empty() {
            return Err(ImportError::InvalidModel(format!(
                "3MF assembly object {id} has no components"
            )));
        }
        Ok(ObjectRecord {
            id,
            name,
            kind: ImportedDefinitionKind::Assembly,
            mesh: None,
            components,
            appearance: None,
            appearance_warning: None,
        })
    } else {
        Err(ImportError::InvalidModel(format!(
            "3MF object {id} contains neither a mesh nor components"
        )))
    }
}

fn uniform_mesh_appearance(
    triangles: &[Node<'_, '_>],
    materials: &BaseMaterialMap,
) -> Result<(Option<ComponentAppearance>, Option<String>), ImportError> {
    let mut chosen = None;
    let mut saw_property = false;
    let mut saw_unassigned = false;
    let mut varied = false;
    for triangle in triangles {
        let Some(resource_id) = triangle.attribute("pid") else {
            saw_unassigned = true;
            continue;
        };
        saw_property = true;
        let colors = materials.get(resource_id).ok_or_else(|| {
            ImportError::InvalidModel(format!(
                "3MF triangle references unsupported material resource {resource_id}"
            ))
        })?;
        let index = triangle
            .attribute("p1")
            .unwrap_or("0")
            .parse::<usize>()
            .map_err(|error| ImportError::InvalidModel(format!("invalid 3MF material index: {error}")))?;
        let color = *colors.get(index).ok_or_else(|| {
            ImportError::InvalidModel(format!(
                "3MF triangle material index {index} is out of range for resource {resource_id}"
            ))
        })?;
        for per_vertex in ["p2", "p3"] {
            if triangle
                .attribute(per_vertex)
                .and_then(|value| value.parse::<usize>().ok())
                .is_some_and(|index| colors.get(index) != Some(&color))
            {
                varied = true;
            }
        }
        if chosen.is_some_and(|previous| previous != color) {
            varied = true;
        } else {
            chosen = Some(color);
        }
    }
    if !saw_property {
        return Ok((None, None));
    }
    if varied || saw_unassigned {
        return Ok((
            None,
            Some("3MF per-triangle or per-vertex material assignments are not uniform; material detail was not retained.".to_owned()),
        ));
    }
    Ok((chosen, None))
}

fn mark_reachable(
    object_id: &str,
    objects: &HashMap<String, ObjectRecord>,
    reachable: &mut HashSet<String>,
    active: &mut HashSet<String>,
    depth: usize,
) -> Result<(), ImportError> {
    if depth > MAX_HIERARCHY_DEPTH {
        return Err(ImportError::InvalidModel(
            "3MF component hierarchy exceeds the supported depth".to_owned(),
        ));
    }
    if !active.insert(object_id.to_owned()) {
        return Err(ImportError::InvalidModel(format!(
            "3MF component graph contains a cycle at object {object_id}"
        )));
    }
    if reachable.insert(object_id.to_owned()) {
        let object = objects.get(object_id).ok_or_else(|| {
            ImportError::InvalidModel(format!("missing 3MF object {object_id}"))
        })?;
        for component in &object.components {
            mark_reachable(
                &component.object_id,
                objects,
                reachable,
                active,
                depth + 1,
            )?;
        }
    }
    active.remove(object_id);
    Ok(())
}

fn append_occurrence(
    object_id: &str,
    occurrence_id: &str,
    occurrence_name: &str,
    parent_id: Option<&str>,
    transform: Transform,
    objects: &HashMap<String, ObjectRecord>,
    occurrences: &mut Vec<ImportedOccurrence>,
    active: &mut HashSet<String>,
    depth: usize,
) -> Result<(), ImportError> {
    if depth > MAX_HIERARCHY_DEPTH || occurrences.len() >= MAX_OCCURRENCES {
        return Err(ImportError::MeshTooLarge);
    }
    if !active.insert(object_id.to_owned()) {
        return Err(ImportError::InvalidModel(format!(
            "3MF component graph contains a cycle at object {object_id}"
        )));
    }
    let object = objects
        .get(object_id)
        .ok_or_else(|| ImportError::InvalidModel(format!("missing 3MF object {object_id}")))?;
    occurrences.push(ImportedOccurrence {
        source_id: occurrence_id.to_owned(),
        definition_id: format!("3mf-object:{object_id}"),
        name: occurrence_name.to_owned(),
        parent_occurrence_id: parent_id.map(str::to_owned),
        transform,
    });
    for component in &object.components {
        let child = objects.get(&component.object_id).ok_or_else(|| {
            ImportError::InvalidModel(format!(
                "3MF object {object_id} references missing component {}",
                component.object_id
            ))
        })?;
        let child_id = format!(
            "{occurrence_id}/component:{}:object:{}",
            component.component_index, component.object_id
        );
        append_occurrence(
            &component.object_id,
            &child_id,
            &child.name,
            Some(occurrence_id),
            component.transform,
            objects,
            occurrences,
            active,
            depth + 1,
        )?;
    }
    active.remove(object_id);
    Ok(())
}

fn parse_transform(value: Option<&str>, meters_per_unit: f64) -> Result<Transform, ImportError> {
    let values = if let Some(value) = value {
        let parsed: Result<Vec<f64>, _> = value.split_whitespace().map(str::parse).collect();
        let parsed = parsed.map_err(|error| {
            ImportError::InvalidModel(format!("invalid 3MF transform matrix: {error}"))
        })?;
        if parsed.len() != 12 {
            return Err(ImportError::InvalidModel(
                "3MF transform matrix must contain twelve values".to_owned(),
            ));
        }
        parsed
    } else {
        vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
    };
    if values.iter().any(|value| !value.is_finite()) {
        return Err(ImportError::InvalidModel(
            "3MF transform matrix contains non-finite values".to_owned(),
        ));
    }

    // The 3MF matrix is specified as a row-major 4x4 matrix used with row
    // vectors. Transposing the linear part gives the standard column-vector
    // rotation matrix used by MechaLab. The final three serialized values are
    // translation, not the last column.
    let column_x = [values[0], values[1], values[2]];
    let column_y = [values[3], values[4], values[5]];
    let column_z = [values[6], values[7], values[8]];
    let sx = vector_length(column_x);
    let sy = vector_length(column_y);
    let sz = vector_length(column_z);
    if [sx, sy, sz].iter().any(|scale| !scale.is_finite() || *scale <= 1.0e-12) {
        return Err(ImportError::InvalidModel(
            "3MF transform has a singular or near-singular scale".to_owned(),
        ));
    }

    let rotation = [
        [values[0] / sx, values[3] / sy, values[6] / sz],
        [values[1] / sx, values[4] / sy, values[7] / sz],
        [values[2] / sx, values[5] / sy, values[8] / sz],
    ];
    let columns = [
        [rotation[0][0], rotation[1][0], rotation[2][0]],
        [rotation[0][1], rotation[1][1], rotation[2][1]],
        [rotation[0][2], rotation[1][2], rotation[2][2]],
    ];
    if dot(columns[0], columns[1]).abs() > 1.0e-6
        || dot(columns[0], columns[2]).abs() > 1.0e-6
        || dot(columns[1], columns[2]).abs() > 1.0e-6
    {
        return Err(ImportError::InvalidModel(
            "3MF transform contains shear, which is not supported".to_owned(),
        ));
    }
    let determinant = determinant(rotation);
    if !determinant.is_finite() || (determinant - 1.0).abs() > 1.0e-5 {
        return Err(ImportError::InvalidModel(
            "3MF transform contains a reflection or invalid rotation".to_owned(),
        ));
    }

    Ok(Transform {
        position_m: [
            values[9] * meters_per_unit,
            values[10] * meters_per_unit,
            values[11] * meters_per_unit,
        ],
        rotation_xyzw: quaternion_from_rotation(rotation)?,
        scale: [sx, sy, sz],
    })
}

fn vector_length(value: [f64; 3]) -> f64 {
    (value[0] * value[0] + value[1] * value[1] + value[2] * value[2]).sqrt()
}

fn dot(left: [f64; 3], right: [f64; 3]) -> f64 {
    left[0] * right[0] + left[1] * right[1] + left[2] * right[2]
}

fn determinant(matrix: [[f64; 3]; 3]) -> f64 {
    matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1])
        - matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0])
        + matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0])
}

fn quaternion_from_rotation(matrix: [[f64; 3]; 3]) -> Result<[f64; 4], ImportError> {
    let trace = matrix[0][0] + matrix[1][1] + matrix[2][2];
    let (x, y, z, w) = if trace > 0.0 {
        let scale = (trace + 1.0).sqrt() * 2.0;
        (
            (matrix[2][1] - matrix[1][2]) / scale,
            (matrix[0][2] - matrix[2][0]) / scale,
            (matrix[1][0] - matrix[0][1]) / scale,
            0.25 * scale,
        )
    } else if matrix[0][0] > matrix[1][1] && matrix[0][0] > matrix[2][2] {
        let scale = (1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]).sqrt() * 2.0;
        (
            0.25 * scale,
            (matrix[0][1] + matrix[1][0]) / scale,
            (matrix[0][2] + matrix[2][0]) / scale,
            (matrix[2][1] - matrix[1][2]) / scale,
        )
    } else if matrix[1][1] > matrix[2][2] {
        let scale = (1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]).sqrt() * 2.0;
        (
            (matrix[0][1] + matrix[1][0]) / scale,
            0.25 * scale,
            (matrix[1][2] + matrix[2][1]) / scale,
            (matrix[0][2] - matrix[2][0]) / scale,
        )
    } else {
        let scale = (1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]).sqrt() * 2.0;
        (
            (matrix[0][2] + matrix[2][0]) / scale,
            (matrix[1][2] + matrix[2][1]) / scale,
            0.25 * scale,
            (matrix[1][0] - matrix[0][1]) / scale,
        )
    };
    let norm = (x * x + y * y + z * z + w * w).sqrt();
    if !norm.is_finite() || norm <= f64::EPSILON {
        return Err(ImportError::InvalidModel(
            "3MF rotation cannot be represented as a quaternion".to_owned(),
        ));
    }
    Ok([x / norm, y / norm, z / norm, w / norm])
}

fn parse_f32_attribute(
    node: Node<'_, '_>,
    name: &str,
    context: &str,
) -> Result<f32, ImportError> {
    let value = required_attribute(node, name, context)?;
    let parsed = value
        .parse::<f32>()
        .map_err(|error| ImportError::InvalidModel(format!("invalid {context} {name}: {error}")))?;
    if !parsed.is_finite() {
        return Err(ImportError::InvalidModel(format!(
            "{context} {name} is not finite"
        )));
    }
    Ok(parsed)
}

fn parse_u32_attribute(
    node: Node<'_, '_>,
    name: &str,
    context: &str,
) -> Result<u32, ImportError> {
    required_attribute(node, name, context)?
        .parse::<u32>()
        .map_err(|error| ImportError::InvalidModel(format!("invalid {context} {name}: {error}")))
}

fn required_attribute<'a>(
    node: Node<'a, 'a>,
    name: &str,
    context: &str,
) -> Result<&'a str, ImportError> {
    node.attribute(name).ok_or_else(|| {
        ImportError::InvalidModel(format!("{context} is missing required {name} attribute"))
    })
}

fn direct_child<'a, 'input>(node: Node<'a, 'input>, name: &str) -> Option<Node<'a, 'input>> {
    node.children()
        .find(|child| child.is_element() && child.tag_name().name() == name)
}
