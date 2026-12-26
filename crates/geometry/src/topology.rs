//! Owned, kernel-native topology inventory. Addresses are catalog-local, not
//! persistent names across recomputation. The application binds them to a
//! verified immutable B-rep asset before presenting them as references.

use crate::KernelError;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TopologyKind {
    Vertex,
    Edge,
    Face,
}

#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TopologyAddress {
    pub shell: u32,
    pub kind: TopologyKind,
    pub index: u32,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveKind {
    Line,
    Spline,
    Intersection,
    Other,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SurfaceKind {
    Plane,
    Spline,
    Revolution,
    Other,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TopologyEdge {
    pub vertices: [u32; 2],
    pub curve: CurveKind,
    /// Optional bounded native-curve samples for display only. A straight
    /// edge uses its exact vertices instead. Do not use samples for metrology.
    pub display_samples_m: Option<Vec<[f64; 3]>>,
}

/// Orientation describes traversal of the stored edge in this wire.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct TopologyEdgeUse {
    pub edge: u32,
    pub forward: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TopologyFace {
    pub surface: SurfaceKind,
    pub forward: bool,
    pub wires: Vec<Vec<TopologyEdgeUse>>,
    /// Exact oriented native plane, never inferred from display triangles.
    pub planar_frame: Option<crate::PlaneFrame3>,
    /// Trimmed kernel tessellation for display picking, indexed by this
    /// actual face, not an inferred range in the whole-solid display mesh.
    /// None withholds picking when tessellation is unavailable or too large.
    pub display_triangles_m: Option<Vec<[[f64; 3]; 3]>>,
}

/// Shared cap for optional face-picking data, separate from shape validity.
pub const MAX_FACE_PICK_TRIANGLES: usize = 32_768;

#[derive(Clone, Debug, PartialEq)]
pub struct TopologyShell {
    pub vertices_m: Vec<[f64; 3]>,
    pub edges: Vec<TopologyEdge>,
    pub faces: Vec<TopologyFace>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TopologyCatalog {
    pub shells: Vec<TopologyShell>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TopologyElement<'a> {
    Vertex(&'a [f64; 3]),
    Edge(&'a TopologyEdge),
    Face(&'a TopologyFace),
}

impl TopologyCatalog {
    /// Check neutral connectivity, finite vertices, and closed face wires.
    /// This complements (does not replace) native manifold/geometry validation.
    pub fn validate(&self) -> Result<(), KernelError> {
        let invalid = || KernelError::InvalidKernelResult;
        if self.shells.is_empty() {
            return Err(invalid());
        }
        let mut triangle_count = 0usize;
        for shell in &self.shells {
            if shell.vertices_m.is_empty()
                || shell.edges.is_empty()
                || shell.faces.is_empty()
                || shell.vertices_m.iter().flatten().any(|v| !v.is_finite())
                || [shell.vertices_m.len(), shell.edges.len(), shell.faces.len()]
                    .iter()
                    .any(|&n| u32::try_from(n).is_err())
            {
                return Err(invalid());
            }
            if shell.edges.iter().any(|e| {
                e.vertices
                    .iter()
                    .any(|&v| v as usize >= shell.vertices_m.len())
            }) {
                return Err(invalid());
            }
            for edge in &shell.edges {
                if let Some(samples) = &edge.display_samples_m {
                    if samples.len() < 3
                        || samples.len() > 65
                        || samples.iter().flatten().any(|v| !v.is_finite())
                        || samples.first() != shell.vertices_m.get(edge.vertices[0] as usize)
                        || samples.last() != shell.vertices_m.get(edge.vertices[1] as usize)
                    {
                        return Err(invalid());
                    }
                }
            }
            let mut incidence = vec![(0u32, 0u32); shell.edges.len()];
            for face in &shell.faces {
                if let Some(frame) = &face.planar_frame {
                    if face.surface != SurfaceKind::Plane || frame.validate().is_err() {
                        return Err(invalid());
                    }
                }
                if let Some(triangles) = &face.display_triangles_m {
                    triangle_count = triangle_count
                        .checked_add(triangles.len())
                        .ok_or_else(invalid)?;
                    if triangles.is_empty()
                        || triangle_count > MAX_FACE_PICK_TRIANGLES
                        || triangles.iter().flatten().flatten().any(|v| !v.is_finite())
                    {
                        return Err(invalid());
                    }
                }
                if face.wires.is_empty() {
                    return Err(invalid());
                }
                for wire in &face.wires {
                    if wire.is_empty() {
                        return Err(invalid());
                    }
                    let mut first = None;
                    let mut previous = None;
                    for edge_use in wire {
                        let edge = shell
                            .edges
                            .get(edge_use.edge as usize)
                            .ok_or_else(invalid)?;
                        let (start, end) = if edge_use.forward {
                            (edge.vertices[0], edge.vertices[1])
                        } else {
                            (edge.vertices[1], edge.vertices[0])
                        };
                        if previous.is_some_and(|p| p != start) {
                            return Err(invalid());
                        }
                        first.get_or_insert(start);
                        previous = Some(end);
                        let entry = &mut incidence[edge_use.edge as usize];
                        let count = if edge_use.forward == face.forward {
                            &mut entry.0
                        } else {
                            &mut entry.1
                        };
                        *count = count.checked_add(1).ok_or_else(invalid)?;
                    }
                    if first != previous {
                        return Err(invalid());
                    }
                }
            }
            // A closed oriented manifold shell uses each edge once in each direction.
            if incidence.iter().any(|&pair| pair != (1, 1)) {
                return Err(invalid());
            }
        }
        Ok(())
    }

    pub fn resolve(&self, address: TopologyAddress) -> Option<TopologyElement<'_>> {
        let shell = self.shells.get(address.shell as usize)?;
        let index = address.index as usize;
        match address.kind {
            TopologyKind::Vertex => shell.vertices_m.get(index).map(TopologyElement::Vertex),
            TopologyKind::Edge => shell.edges.get(index).map(TopologyElement::Edge),
            TopologyKind::Face => shell.faces.get(index).map(TopologyElement::Face),
        }
    }
}
