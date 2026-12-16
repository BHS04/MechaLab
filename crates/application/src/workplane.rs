//! Renderer-independent workplane geometry for sketching and placement tools.

/// A right-handed orthonormal 3D coordinate frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorkplaneFrame {
    /// World-space frame origin.
    pub origin: [f64; 3],
    /// Unit direction of the local U axis in world coordinates.
    pub u: [f64; 3],
    /// Unit direction of the local V axis in world coordinates.
    pub v: [f64; 3],
    /// Unit normal direction in world coordinates.
    pub n: [f64; 3],
}

/// Intersection of a line or ray with a workplane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorkplaneIntersection {
    /// Intersection point in world coordinates.
    pub point: [f64; 3],
    /// Intersection point in local workplane coordinates.
    pub coordinates: [f64; 2],
    /// Parameter in origin + direction * parameter.
    pub parameter: f64,
}

impl WorkplaneFrame {
    /// The global XY plane with +Z normal.
    #[must_use]
    pub const fn ground_xy() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            u: [1.0, 0.0, 0.0],
            v: [0.0, 1.0, 0.0],
            n: [0.0, 0.0, 1.0],
        }
    }

    /// Construct a normalized frame from an origin and two axis directions.
    ///
    /// The U axis is normalized first. The V axis is then orthogonalized
    /// against U using Gram-Schmidt, and the normal is U cross V. Degenerate,
    /// non-finite, or nearly parallel input axes are rejected.
    #[must_use]
    pub fn from_axes(origin: [f64; 3], raw_u: [f64; 3], raw_v: [f64; 3]) -> Option<Self> {
        if origin
            .iter()
            .chain(raw_u.iter())
            .chain(raw_v.iter())
            .any(|value| !value.is_finite())
        {
            return None;
        }

        let u_length = dot(raw_u, raw_u).sqrt();
        if !u_length.is_finite() || u_length <= 1.0e-12 {
            return None;
        }
        let u = scale(raw_u, 1.0 / u_length);
        let v_rejected = sub(raw_v, scale(u, dot(raw_v, u)));
        let v_length = dot(v_rejected, v_rejected).sqrt();
        if !v_length.is_finite() || v_length <= 1.0e-12 {
            return None;
        }
        let v = scale(v_rejected, 1.0 / v_length);
        let n = normalize(cross(u, v))?;

        Some(Self { origin, u, v, n })
    }

    /// Convert local workplane coordinates to a world-space point.
    #[must_use]
    pub fn point(self, u: f64, v: f64) -> [f64; 3] {
        add(self.origin, add(scale(self.u, u), scale(self.v, v)))
    }

    /// Convert a world-space point into local workplane coordinates.
    #[must_use]
    pub fn coordinates_of(self, point: [f64; 3]) -> Option<[f64; 2]> {
        if point.iter().any(|value| !value.is_finite()) {
            return None;
        }
        let relative = sub(point, self.origin);
        let coordinates = [dot(relative, self.u), dot(relative, self.v)];
        coordinates
            .iter()
            .all(|value| value.is_finite())
            .then_some(coordinates)
    }

    /// Intersect an infinite line with the workplane.
    ///
    /// The returned parameter may be negative. Use intersect_ray to reject
    /// intersections behind the ray origin.
    #[must_use]
    pub fn intersect_line(
        self,
        origin: [f64; 3],
        direction: [f64; 3],
    ) -> Option<WorkplaneIntersection> {
        if origin
            .iter()
            .chain(direction.iter())
            .any(|value| !value.is_finite())
        {
            return None;
        }

        let denominator = dot(direction, self.n);
        if !denominator.is_finite() || denominator.abs() <= 1.0e-10 {
            return None;
        }
        let parameter = dot(sub(self.origin, origin), self.n) / denominator;
        if !parameter.is_finite() {
            return None;
        }
        let point = add(origin, scale(direction, parameter));
        if point.iter().any(|value| !value.is_finite()) {
            return None;
        }

        Some(WorkplaneIntersection {
            point,
            coordinates: self.coordinates_of(point)?,
            parameter,
        })
    }

    /// Intersect a forward ray with the workplane.
    #[must_use]
    pub fn intersect_ray(
        self,
        origin: [f64; 3],
        direction: [f64; 3],
    ) -> Option<WorkplaneIntersection> {
        let intersection = self.intersect_line(origin, direction)?;
        (intersection.parameter >= 0.0).then_some(intersection)
    }
}

/// Snap local workplane coordinates to a physical interval in metres.
///
/// Rounding is performed independently on U and V and is deliberately
/// independent of screen zoom. Invalid, non-positive, or overflowing inputs
/// are rejected.
#[must_use]
pub fn snap_workplane_coordinates(coordinates_m: [f64; 2], interval_m: f64) -> Option<[f64; 2]> {
    if !interval_m.is_finite()
        || interval_m <= 0.0
        || coordinates_m.iter().any(|value| !value.is_finite())
    {
        return None;
    }

    let snapped = coordinates_m.map(|value| (value / interval_m).round() * interval_m);
    snapped
        .iter()
        .all(|value| value.is_finite())
        .then_some(snapped)
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(a: [f64; 3], factor: f64) -> [f64; 3] {
    [a[0] * factor, a[1] * factor, a[2] * factor]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize(value: [f64; 3]) -> Option<[f64; 3]> {
    let length = dot(value, value).sqrt();
    if !length.is_finite() || length <= 1.0e-12 {
        return None;
    }
    Some(scale(value, 1.0 / length))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frame_from_axes_orthonormalizes_skewed_input() {
        let frame = WorkplaneFrame::from_axes([1.0, 2.0, 3.0], [2.0, 0.0, 0.0], [1.0, 3.0, 0.0])
            .expect("valid non-parallel axes");
        assert_eq!(frame.u, [1.0, 0.0, 0.0]);
        assert_eq!(frame.v, [0.0, 1.0, 0.0]);
        assert_eq!(frame.n, [0.0, 0.0, 1.0]);
    }

    #[test]
    fn frame_rejects_non_finite_and_degenerate_axes() {
        assert!(WorkplaneFrame::from_axes([0.0; 3], [0.0; 3], [0.0, 1.0, 0.0]).is_none());
        assert!(WorkplaneFrame::from_axes([0.0; 3], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]).is_none());
        assert!(
            WorkplaneFrame::from_axes([f64::NAN, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0])
                .is_none()
        );
    }

    #[test]
    fn local_world_coordinate_mapping_round_trips() {
        let frame = WorkplaneFrame::from_axes([1.0, 2.0, 3.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0])
            .expect("valid rotated workplane");
        let point = frame.point(4.0, -2.0);
        assert_eq!(point, [3.0, 6.0, 3.0]);
        assert_eq!(frame.coordinates_of(point), Some([4.0, -2.0]));
    }

    #[test]
    fn ray_intersection_returns_world_and_local_coordinates() {
        let frame = WorkplaneFrame::ground_xy();
        let hit = frame
            .intersect_ray([2.0, 3.0, 5.0], [0.0, 0.0, -2.0])
            .expect("ray intersects forward");
        assert_eq!(hit.point, [2.0, 3.0, 0.0]);
        assert_eq!(hit.coordinates, [2.0, 3.0]);
        assert_eq!(hit.parameter, 2.5);
    }

    #[test]
    fn physical_snap_is_zoom_independent_and_handles_negative_values() {
        let snapped = snap_workplane_coordinates([0.014, -0.016], 0.01)
            .expect("valid physical snap interval");
        assert!((snapped[0] - 0.01).abs() < 1.0e-12);
        assert!((snapped[1] + 0.02).abs() < 1.0e-12);
    }

    #[test]
    fn physical_snap_rejects_invalid_or_overflowing_inputs() {
        assert!(snap_workplane_coordinates([1.0, 2.0], 0.0).is_none());
        assert!(snap_workplane_coordinates([1.0, 2.0], f64::NAN).is_none());
        assert!(snap_workplane_coordinates([f64::INFINITY, 2.0], 0.01).is_none());
        assert!(snap_workplane_coordinates([1.0e308, -1.0e308], 1.0e-308).is_none());
    }

    #[test]
    fn ray_rejects_parallel_or_behind_origin_workplanes() {
        let frame = WorkplaneFrame::ground_xy();
        assert!(
            frame
                .intersect_ray([0.0, 0.0, 1.0], [1.0, 0.0, 0.0])
                .is_none()
        );
        assert!(
            frame
                .intersect_ray([0.0, 0.0, -1.0], [0.0, 0.0, -1.0])
                .is_none()
        );
        assert!(
            frame
                .intersect_line([0.0, 0.0, -1.0], [0.0, 0.0, 1.0])
                .is_some()
        );
        assert!(
            frame
                .intersect_ray([0.0, 0.0, -1.0], [0.0, 0.0, 1.0])
                .is_some()
        );
    }
}
