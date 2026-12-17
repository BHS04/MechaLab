use mecha_domain::{Component, ProjectDocument, Transform};
use mecha_project::{ProjectError, validate_project};
use uuid::Uuid;

#[test]
fn nested_component_hierarchy_is_valid_when_parent_is_an_assembly() {
    let mut project = ProjectDocument::new("Nested assembly");
    let assembly = Component::assembly("Gearbox", Transform::identity());
    let mut gear = Component::placeholder("Input gear");
    gear.parent_component_id = Some(assembly.id);
    let mut sensor = Component::placeholder("Encoder");
    sensor.parent_component_id = Some(assembly.id);
    project
        .components
        .extend([assembly.clone(), gear.clone(), sensor.clone()]);

    validate_project(&project).expect("valid nested component hierarchy");
    assert_eq!(project.components[1].parent_component_id, Some(assembly.id));
    assert_eq!(project.components[2].parent_component_id, Some(assembly.id));
}

#[test]
fn component_hierarchy_rejects_missing_parent() {
    let mut project = ProjectDocument::new("Missing parent");
    let mut child = Component::placeholder("Child");
    child.parent_component_id = Some(Uuid::new_v4());
    project.components.push(child);

    assert!(matches!(
        validate_project(&project),
        Err(ProjectError::InvalidProject(message))
            if message.contains("references missing parent component")
    ));
}

#[test]
fn component_hierarchy_rejects_non_assembly_parent() {
    let mut project = ProjectDocument::new("Invalid parent kind");
    let parent = Component::placeholder("Not an assembly");
    let mut child = Component::placeholder("Child");
    child.parent_component_id = Some(parent.id);
    project.components.extend([parent, child]);

    assert!(matches!(
        validate_project(&project),
        Err(ProjectError::InvalidProject(message))
            if message.contains("is not an assembly component")
    ));
}

#[test]
fn component_hierarchy_rejects_self_parenting_and_multi_node_cycles() {
    let mut self_parented_project = ProjectDocument::new("Self parent");
    let mut self_parented = Component::assembly("Self", Transform::identity());
    self_parented.parent_component_id = Some(self_parented.id);
    self_parented_project.components.push(self_parented);
    assert!(matches!(
        validate_project(&self_parented_project),
        Err(ProjectError::InvalidProject(message))
            if message.contains("cannot be its own parent")
    ));

    let mut cyclic_project = ProjectDocument::new("Cycle");
    let mut first = Component::assembly("First", Transform::identity());
    let mut second = Component::assembly("Second", Transform::identity());
    first.parent_component_id = Some(second.id);
    second.parent_component_id = Some(first.id);
    cyclic_project.components.extend([first, second]);

    assert!(matches!(
        validate_project(&cyclic_project),
        Err(ProjectError::InvalidProject(message))
            if message.contains("hierarchy contains a cycle")
    ));
}

#[test]
fn schema_v4_serializes_parent_component_identity() {
    let mut project = ProjectDocument::new("Serialize nested assembly");
    let root = Component::assembly("Assembly", Transform::identity());
    let mut child = Component::placeholder("Child");
    child.parent_component_id = Some(root.id);
    project.components.extend([root.clone(), child]);
    let serialized = serde_json::to_string_pretty(&project).expect("serialize v4");
    let reloaded = mecha_project::deserialize_project(&serialized).expect("reload v4");

    assert_eq!(reloaded, project);
    assert_eq!(reloaded.components[1].parent_component_id, Some(root.id));
}
