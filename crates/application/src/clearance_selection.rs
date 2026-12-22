//! Resolve explicit saved occurrence groups without dropping meshless leaves.
use crate::clearance::{ClearancePair, MAX_CLEARANCE_COMPONENTS, MAX_CLEARANCE_PAIRS};
use mecha_domain::Component;
use std::collections::{BTreeSet, HashMap, VecDeque};
use uuid::Uuid;

pub fn saved_mesh_members(components: &[Component], root: Uuid) -> Result<BTreeSet<Uuid>, String> {
    let mut by_id = HashMap::new();
    let mut children = HashMap::<Uuid, Vec<Uuid>>::new();
    for c in components {
        if by_id.insert(c.id, c).is_some() {
            return Err("the saved project has duplicate component IDs".into());
        }
        if let Some(parent) = c.parent_component_id {
            children.entry(parent).or_default().push(c.id);
        }
    }
    let mut queue = VecDeque::from([root]);
    let mut seen = BTreeSet::new();
    let mut meshes = BTreeSet::new();
    while let Some(id) = queue.pop_front() {
        if !seen.insert(id) {
            return Err("cycle in selected component hierarchy".into());
        }
        let c = by_id.get(&id).ok_or("missing component")?;
        if c.geometry_asset_id.is_some() {
            meshes.insert(id);
            if meshes.len() > MAX_CLEARANCE_COMPONENTS {
                return Err("too many saved meshes under this component".into());
            }
        } else if !children.contains_key(&id) {
            return Err(format!(
                "component {:?} ({id}) has no directly attached mesh; the selected group cannot be verified",
                c.name
            ));
        }
        if let Some(ids) = children.get(&id) {
            queue.extend(ids);
        }
    }
    Ok(meshes)
}

pub fn saved_mesh_pairs(
    a: &BTreeSet<Uuid>,
    b: &BTreeSet<Uuid>,
) -> Result<Vec<ClearancePair>, String> {
    if !a.is_disjoint(b) {
        return Err("the two selections share mesh occurrences; choose distinct groups".into());
    }
    if a.len() + b.len() > MAX_CLEARANCE_COMPONENTS || a.len() * b.len() > MAX_CLEARANCE_PAIRS {
        return Err("too many mesh pairs; choose smaller groups".into());
    }
    a.iter()
        .flat_map(|&a| b.iter().map(move |&b| ClearancePair::new(a, b)))
        .collect::<Result<Vec<_>, _>>()
        .map_err(|error| error.to_string())
}
