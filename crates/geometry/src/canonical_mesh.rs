//! Full-resolution decoding for the canonical MechaLab sidecar format.
//! Load the bytes through the project asset verifier first if reading a saved
//! document. This structural decoder does not authenticate its input.

use crate::TriangleMesh;
use thiserror::Error;

const MAGIC: &[u8; 8] = b"MLMESH01";
const HEADER_BYTES: usize = 24;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct MeshDecodeLimits {
    pub vertices: usize,
    pub indices: usize,
}

#[derive(Clone, Copy, Debug, Error, Eq, PartialEq)]
pub enum MeshDecodeError {
    #[error("canonical mesh header is invalid")]
    InvalidHeader,
    #[error("canonical mesh counts are invalid or exceed the provided budget")]
    InvalidCounts,
    #[error("canonical mesh byte length does not match the encoded counts")]
    InvalidLength,
    #[error("canonical mesh allocation failed")]
    AllocationFailed,
    #[error("canonical mesh contains a non-finite position or out-of-range index")]
    InvalidGeometry,
}

/// Decode all vertices and triangles without sampling a display LOD.
/// The caller supplies explicit per-asset limits and should separately bound
/// how many assets it keeps live. No allocations occur before header, counts,
/// checked byte arithmetic, and exact input length have been verified.
pub fn decode_canonical_mesh(
    bytes: &[u8],
    limits: MeshDecodeLimits,
) -> Result<TriangleMesh, MeshDecodeError> {
    if bytes.len() < HEADER_BYTES || bytes.get(..8) != Some(MAGIC) {
        return Err(MeshDecodeError::InvalidHeader);
    }
    let read_count = |start| {
        let count = u64::from_le_bytes(
            bytes[start..start + 8]
                .try_into()
                .expect("validated header"),
        );
        usize::try_from(count).map_err(|_| MeshDecodeError::InvalidCounts)
    };
    let vertices = read_count(8)?;
    let indices = read_count(16)?;
    if vertices == 0
        || indices == 0
        || !indices.is_multiple_of(3)
        || vertices > limits.vertices
        || indices > limits.indices
    {
        return Err(MeshDecodeError::InvalidCounts);
    }
    let index_offset = vertices
        .checked_mul(12)
        .and_then(|n| n.checked_add(HEADER_BYTES))
        .ok_or(MeshDecodeError::InvalidCounts)?;
    let end = indices
        .checked_mul(4)
        .and_then(|n| n.checked_add(index_offset))
        .ok_or(MeshDecodeError::InvalidCounts)?;
    if bytes.len() != end {
        return Err(MeshDecodeError::InvalidLength);
    }

    let mut output = TriangleMesh {
        positions_m: Vec::new(),
        indices: Vec::new(),
    };
    output
        .positions_m
        .try_reserve_exact(vertices)
        .map_err(|_| MeshDecodeError::AllocationFailed)?;
    output
        .indices
        .try_reserve_exact(indices)
        .map_err(|_| MeshDecodeError::AllocationFailed)?;
    for coordinates in bytes[HEADER_BYTES..index_offset].chunks_exact(12) {
        let position = [0, 4, 8].map(|offset| {
            f32::from_le_bytes(
                coordinates[offset..offset + 4]
                    .try_into()
                    .expect("exact coordinates"),
            )
        });
        if !position.into_iter().all(f32::is_finite) {
            return Err(MeshDecodeError::InvalidGeometry);
        }
        output.positions_m.push(position);
    }
    for word in bytes[index_offset..].chunks_exact(4) {
        let index = u32::from_le_bytes(word.try_into().expect("exact index"));
        if u64::from(index) >= vertices as u64 {
            return Err(MeshDecodeError::InvalidGeometry);
        }
        output.indices.push(index);
    }
    Ok(output)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Vec<u8> {
        let mut bytes = MAGIC.to_vec();
        bytes.extend_from_slice(&4_u64.to_le_bytes());
        bytes.extend_from_slice(&6_u64.to_le_bytes());
        for coordinate in [
            0.0_f32, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0,
        ] {
            bytes.extend_from_slice(&coordinate.to_le_bytes());
        }
        for index in [0_u32, 1, 2, 0, 2, 3] {
            bytes.extend_from_slice(&index.to_le_bytes());
        }
        bytes
    }

    const LIMITS: MeshDecodeLimits = MeshDecodeLimits {
        vertices: 4,
        indices: 6,
    };

    #[test]
    fn preserves_full_vertex_and_index_order() {
        let mesh = decode_canonical_mesh(&sample(), LIMITS).unwrap();
        assert_eq!(mesh.positions_m.len(), 4);
        assert_eq!(mesh.positions_m[2], [1.0, 1.0, 0.0]);
        assert_eq!(mesh.indices, [0, 1, 2, 0, 2, 3]);
        assert!(mesh.validate().is_ok());
    }

    #[test]
    fn rejects_bad_counts_bytes_and_geometry() {
        let mut bytes = sample();
        assert_eq!(
            decode_canonical_mesh(&bytes[..bytes.len() - 1], LIMITS),
            Err(MeshDecodeError::InvalidLength)
        );
        assert_eq!(
            decode_canonical_mesh(
                &bytes,
                MeshDecodeLimits {
                    vertices: 3,
                    indices: 6
                }
            ),
            Err(MeshDecodeError::InvalidCounts)
        );
        bytes[24..28].copy_from_slice(&f32::NAN.to_le_bytes());
        assert_eq!(
            decode_canonical_mesh(&bytes, LIMITS),
            Err(MeshDecodeError::InvalidGeometry)
        );
        let mut bytes = sample();
        bytes[24 + 4 * 12..24 + 4 * 12 + 4].copy_from_slice(&4_u32.to_le_bytes());
        assert_eq!(
            decode_canonical_mesh(&bytes, LIMITS),
            Err(MeshDecodeError::InvalidGeometry)
        );
        bytes[8..16].copy_from_slice(&u64::MAX.to_le_bytes());
        assert_eq!(
            decode_canonical_mesh(&bytes, LIMITS),
            Err(MeshDecodeError::InvalidCounts)
        );
    }
}
