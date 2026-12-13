use std::collections::HashMap;

use eframe::egui::{self, Align2, Color32, FontId, PointerButton, Stroke, Vec2};
use mecha_domain::{Component, GeometryAsset, ProjectDocument, Transform};
use uuid::Uuid;

const MESH_MAGIC: &[u8; 8] = b"MLMESH01";
const MESH_HEADER_BYTES: usize = 24;
const MAX_VIEWPORT_VERTICES: usize = 20_000_000;
const MAX_VIEWPORT_INDICES: usize = 60_000_000;

#[derive(Clone, Debug)]
pub struct ViewportMesh {
    pub source_sha256: String,
    positions: Vec<[f64; 3]>,
    indices: Vec<u32>,
    face_appearances: Vec<mecha_domain::GeometryFaceAppearance>,
}

impl ViewportMesh {
    pub fn decode(asset: &GeometryAsset, bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() as u64 != asset.mesh_byte_length {
            return Err(format!(
                "mesh {} has {} bytes; manifest expects {}",
                asset.mesh_sha256,
                bytes.len(),
                asset.mesh_byte_length
            ));
        }
        if bytes.get(..8) != Some(MESH_MAGIC) || bytes.len() < MESH_HEADER_BYTES {
            return Err("mesh header is invalid".to_owned());
        }

        let vertex_count = read_u64(bytes, 8)?;
        let index_count = read_u64(bytes, 16)?;
        let vertex_count = usize::try_from(vertex_count)
            .map_err(|_| "mesh vertex count exceeds addressable memory".to_owned())?;
        let index_count = usize::try_from(index_count)
            .map_err(|_| "mesh index count exceeds addressable memory".to_owned())?;
        if vertex_count == 0
            || index_count == 0
            || index_count % 3 != 0
            || vertex_count > MAX_VIEWPORT_VERTICES
            || index_count > MAX_VIEWPORT_INDICES
            || vertex_count as u64 != asset.vertex_count
            || index_count as u64 != asset.index_count
        {
            return Err("mesh counts do not match the validated geometry asset".to_owned());
        }

        let vertex_bytes = vertex_count
            .checked_mul(12)
            .ok_or_else(|| "mesh vertex payload length overflow".to_owned())?;
        let index_bytes = index_count
            .checked_mul(4)
            .ok_or_else(|| "mesh index payload length overflow".to_owned())?;
        let expected_length = MESH_HEADER_BYTES
            .checked_add(vertex_bytes)
            .and_then(|length| length.checked_add(index_bytes))
            .ok_or_else(|| "mesh payload length overflow".to_owned())?;
        if bytes.len() != expected_length {
            return Err(format!(
                "mesh payload has {} bytes; encoded counts require {expected_length}",
                bytes.len()
            ));
        }

        let mut positions = Vec::with_capacity(vertex_count);
        for vertex in bytes[MESH_HEADER_BYTES..MESH_HEADER_BYTES + vertex_bytes].chunks_exact(12) {
            let x = read_f32(vertex, 0)? as f64;
            let y = read_f32(vertex, 4)? as f64;
            let z = read_f32(vertex, 8)? as f64;
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                return Err("mesh contains a non-finite vertex".to_owned());
            }
            positions.push([x, y, z]);
        }

        let mut indices = Vec::with_capacity(index_count);
        for index in bytes[MESH_HEADER_BYTES + vertex_bytes..].chunks_exact(4) {
            let value = u32::from_le_bytes(
                index
                    .try_into()
                    .map_err(|_| "mesh index payload is truncated".to_owned())?,
            );
            if value as usize >= vertex_count {
                return Err(format!("mesh index {value} is outside the vertex buffer"));
            }
            indices.push(value);
        }

        for appearance in &asset.face_appearances {
            if !appearance.is_valid(asset.index_count) {
                return Err(format!(
                    "geometry asset contains an invalid face-appearance range: {}",
                    appearance.source_id
                ));
            }
        }

        Ok(Self {
            source_sha256: asset.mesh_sha256.clone(),
            positions,
            indices,
            face_appearances: asset.face_appearances.clone(),
        })
    }

    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }
}

fn read_u64(bytes: &[u8], offset: usize) -> Result<u64, String> {
    let slice = bytes
        .get(offset..offset + 8)
        .ok_or_else(|| "mesh header is truncated".to_owned())?;
    Ok(u64::from_le_bytes(
        slice
            .try_into()
            .map_err(|_| "mesh header is truncated".to_owned())?,
    ))
}

fn read_f32(bytes: &[u8], offset: usize) -> Result<f32, String> {
    let slice = bytes
        .get(offset..offset + 4)
        .ok_or_else(|| "mesh vertex is truncated".to_owned())?;
    Ok(f32::from_le_bytes(
        slice
            .try_into()
            .map_err(|_| "mesh vertex is truncated".to_owned())?,
    ))
}

#[derive(Clone, Copy, Debug)]
pub struct ViewportCamera {
    pub yaw: f64,
    pub pitch: f64,
    pub zoom: f64,
    pub pan: [f32; 2],
}

impl Default for ViewportCamera {
    fn default() -> Self {
        Self {
            yaw: 0.78,
            pitch: 0.48,
            zoom: 1.0,
            pan: [0.0, 0.0],
        }
    }
}

#[derive(Clone, Copy)]
struct ProjectedTriangle {
    points: [egui::Pos2; 3],
    depth: f64,
    color: Color32,
}

#[derive(Clone, Copy)]
struct CameraBasis {
    right: [f64; 3],
    up: [f64; 3],
    view: [f64; 3],
}

pub fn draw(
    ui: &mut egui::Ui,
    project: &ProjectDocument,
    mesh_cache: &HashMap<Uuid, ViewportMesh>,
    camera: &mut ViewportCamera,
    selected_component: Option<Uuid>,
) {
    let available = ui.available_size().max(Vec2::splat(120.0));
    let (rect, response) = ui.allocate_exact_size(available, egui::Sense::click_and_drag());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, egui::CornerRadius::ZERO, Color32::from_gray(22));

    if response.dragged_by(PointerButton::Primary) {
        let delta = ui.input(|input| input.pointer.delta());
        camera.yaw -= f64::from(delta.x) * 0.008;
        camera.pitch = (camera.pitch + f64::from(delta.y) * 0.008).clamp(0.08, 1.48);
    }
    if response.dragged_by(PointerButton::Secondary) {
        let delta = ui.input(|input| input.pointer.delta());
        camera.pan[0] += delta.x;
        camera.pan[1] += delta.y;
    }
    if response.hovered() {
        let scroll = ui.input(|input| input.smooth_scroll_delta.y);
        if scroll.abs() > 0.0 {
            camera.zoom = (camera.zoom * f64::from(scroll * 0.001).exp()).clamp(0.05, 60.0);
        }
    }
    if response.double_clicked() {
        *camera = ViewportCamera::default();
    }

    let basis = camera_basis(camera);
    let component_map: HashMap<Uuid, &Component> = project
        .components
        .iter()
        .map(|component| (component.id, component))
        .collect();
    let assets: HashMap<Uuid, &GeometryAsset> = project
        .geometry_assets
        .iter()
        .map(|asset| (asset.id, asset))
        .collect();

    let mut world_meshes = Vec::new();
    let mut missing_meshes = 0usize;
    let mut total_triangles = 0usize;
    let mut bounds_min = [f64::INFINITY; 2];
    let mut bounds_max = [f64::NEG_INFINITY; 2];

    for component in &project.components {
        let Some(asset_id) = component.geometry_asset_id else {
            continue;
        };
        let Some(asset) = assets.get(&asset_id) else {
            continue;
        };
        let Some(mesh) = mesh_cache.get(&asset_id) else {
            missing_meshes += 1;
            continue;
        };
        if mesh.source_sha256 != asset.mesh_sha256 {
            missing_meshes += 1;
            continue;
        }

        let Some(world_positions) =
            component_world_positions(component, &component_map, &mesh.positions)
        else {
            continue;
        };
        if world_positions.is_empty() {
            continue;
        }

        let projected_positions: Vec<[f64; 3]> = world_positions
            .iter()
            .map(|point| project_camera_point(*point, basis))
            .collect();
        for point in &projected_positions {
            bounds_min[0] = bounds_min[0].min(point[0]);
            bounds_min[1] = bounds_min[1].min(point[1]);
            bounds_max[0] = bounds_max[0].max(point[0]);
            bounds_max[1] = bounds_max[1].max(point[1]);
        }

        let face_colors = face_colors(mesh, component);
        let mut triangles = Vec::with_capacity(mesh.triangle_count());
        for (triangle_index, indices) in mesh.indices.chunks_exact(3).enumerate() {
            let a = indices[0] as usize;
            let b = indices[1] as usize;
            let c = indices[2] as usize;
            let pa = world_positions[a];
            let pb = world_positions[b];
            let pc = world_positions[c];
            let normal = normalize(cross(sub(pb, pa), sub(pc, pa)));
            let light = [0.35, -0.45, 0.82];
            let diffuse = dot(normal, light).abs().clamp(0.0, 1.0);
            let shade = 0.34 + diffuse * 0.66;
            let base = face_colors[triangle_index];
            let color = shade_color(base, shade, selected_component == Some(component.id));
            let center = scale(add(add(pa, pb), pc), 1.0 / 3.0);
            let depth = dot(center, basis.view);
            triangles.push(ProjectedTriangle {
                points: [
                    egui::pos2(
                        projected_positions[a][0] as f32,
                        projected_positions[a][1] as f32,
                    ),
                    egui::pos2(
                        projected_positions[b][0] as f32,
                        projected_positions[b][1] as f32,
                    ),
                    egui::pos2(
                        projected_positions[c][0] as f32,
                        projected_positions[c][1] as f32,
                    ),
                ],
                depth,
                color,
            });
        }
        total_triangles += triangles.len();
        world_meshes.push(triangles);
    }

    if !bounds_min[0].is_finite() || !bounds_max[0].is_finite() {
        draw_empty_viewport(&painter, rect, project.components.len(), missing_meshes);
        return;
    }

    let center = [
        (bounds_min[0] + bounds_max[0]) * 0.5,
        (bounds_min[1] + bounds_max[1]) * 0.5,
    ];
    let width = (bounds_max[0] - bounds_min[0]).max(0.01);
    let height = (bounds_max[1] - bounds_min[1]).max(0.01);
    let world_extent = width.max(height);
    let scale = (rect.width().min(rect.height()) * 0.84 / world_extent as f32) * camera.zoom as f32;
    let screen_center = rect.center() + Vec2::new(camera.pan[0], camera.pan[1]);

    let project_screen = |point: egui::Pos2| {
        egui::pos2(
            screen_center.x + (point.x - center[0] as f32) * scale,
            screen_center.y - (point.y - center[1] as f32) * scale,
        )
    };

    draw_grid(
        &painter,
        rect,
        basis,
        center,
        world_extent,
        scale,
        screen_center,
    );
    draw_axes(&painter, basis, center, scale, screen_center);
    
    let mut triangles: Vec<ProjectedTriangle> = world_meshes.into_iter().flatten().collect();
    triangles.sort_by(|left, right| left.depth.total_cmp(&right.depth));

    let mut render_mesh = egui::epaint::Mesh::default();
    for triangle in &triangles {
        let first_index = render_mesh.vertices.len() as u32;
        for point in triangle.points {
            render_mesh.vertices.push(egui::epaint::Vertex {
                pos: project_screen(point),
                uv: egui::epaint::WHITE_UV,
                color: triangle.color,
            });
        }
        render_mesh
            .indices
            .extend_from_slice(&[first_index, first_index + 1, first_index + 2]);
    }
    if !render_mesh.indices.is_empty() {
        painter.add(egui::Shape::mesh(render_mesh));
    }

    painter.text(
        rect.left_top() + Vec2::new(12.0, 10.0),
        Align2::LEFT_TOP,
        format!(
            "{} components · {} triangles · {} mesh(s) loading",
            project.components.len(),
            total_triangles,
            missing_meshes
        ),
        FontId::proportional(12.0),
        Color32::from_gray(190),
    );
    painter.text(
        rect.left_bottom() + Vec2::new(12.0, -10.0),
        Align2::LEFT_BOTTOM,
        "Drag: orbit · Right-drag: pan · Wheel: zoom · Double-click: reset view",
        FontId::proportional(11.0),
        Color32::from_gray(145),
    );
}

fn draw_empty_viewport(
    painter: &egui::Painter,
    rect: egui::Rect,
    component_count: usize,
    missing_meshes: usize,
) {
    let grid_spacing = 32.0;
    let grid_stroke = Stroke::new(1.0, Color32::from_gray(38));
    let mut x = rect.left();
    while x <= rect.right() {
        painter.line_segment(
            [egui::pos2(x, rect.top()), egui::pos2(x, rect.bottom())],
            grid_stroke,
        );
        x += grid_spacing;
    }
    let mut y = rect.top();
    while y <= rect.bottom() {
        painter.line_segment(
            [egui::pos2(rect.left(), y), egui::pos2(rect.right(), y)],
            grid_stroke,
        );
        y += grid_spacing;
    }
    let text = if component_count == 0 {
        "No components in this project".to_owned()
    } else if missing_meshes > 0 {
        format!("Loading {missing_meshes} geometry asset(s)…")
    } else {
        "No displayable geometry".to_owned()
    };
    painter.text(
        rect.center(),
        Align2::CENTER_CENTER,
        text,
        FontId::proportional(16.0),
        Color32::from_gray(165),
    );
}

fn camera_basis(camera: &ViewportCamera) -> CameraBasis {
    let cp = camera.pitch.cos();
    let view = [
        cp * camera.yaw.sin(),
        cp * camera.yaw.cos(),
        camera.pitch.sin(),
    ];
    let right = normalize([-view[1], view[0], 0.0]);
    let up = normalize(cross(view, right));
    CameraBasis { right, up, view }
}

fn project_camera_point(point: [f64; 3], basis: CameraBasis) -> [f64; 3] {
    [
        dot(point, basis.right),
        dot(point, basis.up),
        dot(point, basis.view),
    ]
}

fn draw_grid(
    painter: &egui::Painter,
    rect: egui::Rect,
    basis: CameraBasis,
    center: [f64; 2],
    extent: f64,
    pixels_per_unit: f32,
    screen_center: egui::Pos2,
) {
    let desired_step = (extent / 12.0).max(0.001);
    let magnitude = 10.0_f64.powf(desired_step.log10().floor());
    let normalized = desired_step / magnitude;
    let step = if normalized < 2.0 {
        magnitude
    } else if normalized < 5.0 {
        magnitude * 2.0
    } else {
        magnitude * 5.0
    };
    let world_span = (rect.width().max(rect.height()) / pixels_per_unit.max(0.001)) as f64;
    let line_count = (world_span / step).ceil().clamp(2.0, 100.0) as i32;
    let stroke = Stroke::new(1.0, Color32::from_gray(35));
    let grid_point = |x: f64, y: f64| {
        let screen = [dot([x, y, 0.0], basis.right), dot([x, y, 0.0], basis.up)];
        egui::pos2(
            screen_center.x + ((screen[0] - center[0]) as f32) * pixels_per_unit,
            screen_center.y - ((screen[1] - center[1]) as f32) * pixels_per_unit,
        )
    };
    for index in -line_count..=line_count {
        let coordinate = f64::from(index) * step;
        let half = step * f64::from(line_count);
        painter.line_segment(
            [grid_point(coordinate, -half), grid_point(coordinate, half)],
            stroke,
        );
        painter.line_segment(
            [grid_point(-half, coordinate), grid_point(half, coordinate)],
            stroke,
        );
    }
}

fn draw_axes(
    painter: &egui::Painter,
    basis: CameraBasis,
    center: [f64; 2],
    scale: f32,
    screen_center: egui::Pos2,
) {
    let axis_length = (1.0 / scale.max(0.001) as f64).max(0.5);
    let project = |point: [f64; 3]| {
        let projected = project_camera_point(point, basis);
        egui::pos2(
            screen_center.x + (projected[0] - center[0]) as f32 * scale,
            screen_center.y - (projected[1] - center[1]) as f32 * scale,
        )
    };
    let origin = project([0.0, 0.0, 0.0]);
    for (axis, color) in [
        ([axis_length, 0.0, 0.0], Color32::from_rgb(190, 82, 75)),
        ([0.0, axis_length, 0.0], Color32::from_rgb(83, 165, 105)),
        ([0.0, 0.0, axis_length], Color32::from_rgb(82, 135, 205)),
    ] {
        painter.line_segment([origin, project(axis)], Stroke::new(1.6, color));
    }
}

fn face_colors(mesh: &ViewportMesh, component: &Component) -> Vec<Color32> {
    let default_color = component
        .appearance
        .map(|appearance| appearance.base_color_srgba)
        .unwrap_or([0.72, 0.76, 0.82, 1.0]);
    let mut colors = vec![srgba_color(default_color); mesh.triangle_count()];
    if component.appearance.is_some() {
        return colors;
    }
    for appearance in &mesh.face_appearances {
        let start = (appearance.first_index / 3) as usize;
        let end = ((appearance.first_index + appearance.index_count) / 3) as usize;
        let color = srgba_color(appearance.base_color_srgba);
        for triangle in start..end.min(colors.len()) {
            colors[triangle] = color;
        }
    }
    colors
}

fn shade_color(color: Color32, shade: f64, selected: bool) -> Color32 {
    let mut channels = [
        color.r() as f64 / 255.0,
        color.g() as f64 / 255.0,
        color.b() as f64 / 255.0,
    ];
    for channel in &mut channels {
        *channel = (*channel * shade).clamp(0.0, 1.0);
        if selected {
            *channel = (*channel * 0.72 + 0.28).clamp(0.0, 1.0);
        }
    }
    Color32::from_rgba_unmultiplied(
        (channels[0] * 255.0).round() as u8,
        (channels[1] * 255.0).round() as u8,
        (channels[2] * 255.0).round() as u8,
        color.a(),
    )
}

fn srgba_color(color: [f32; 4]) -> Color32 {
    Color32::from_rgba_unmultiplied(
        (color[0].clamp(0.0, 1.0) * 255.0).round() as u8,
        (color[1].clamp(0.0, 1.0) * 255.0).round() as u8,
        (color[2].clamp(0.0, 1.0) * 255.0).round() as u8,
        (color[3].clamp(0.0, 1.0) * 255.0).round() as u8,
    )
}

fn component_world_positions(
    component: &Component,
    components: &HashMap<Uuid, &Component>,
    positions: &[[f64; 3]],
) -> Option<Vec<[f64; 3]>> {
    let mut world = Vec::with_capacity(positions.len());
    for position in positions {
        let mut point = *position;
        let mut current = Some(component);
        let mut visited = 0usize;
        while let Some(item) = current {
            point = transform_point(&item.transform, point);
            visited += 1;
            if visited > components.len() {
                return None;
            }
            current = item
                .parent_component_id
                .and_then(|parent_id| components.get(&parent_id).copied());
            if item.parent_component_id.is_some() && current.is_none() {
                return None;
            }
        }
        if point.iter().any(|value| !value.is_finite()) {
            return None;
        }
        world.push(point);
    }
    Some(world)
}

fn transform_point(transform: &Transform, point: [f64; 3]) -> [f64; 3] {
    let scaled = [
        point[0] * transform.scale[0],
        point[1] * transform.scale[1],
        point[2] * transform.scale[2],
    ];
    let [x, y, z, w] = transform.rotation_xyzw;
    let qv = [x, y, z];
    let t = scale(cross(qv, scaled), 2.0);
    let rotated = add(scaled, add(scale(t, w), cross(qv, t)));
    add(rotated, transform.position_m)
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(value: [f64; 3], factor: f64) -> [f64; 3] {
    [value[0] * factor, value[1] * factor, value[2] * factor]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize(vector: [f64; 3]) -> [f64; 3] {
    let length = dot(vector, vector).sqrt();
    if length <= f64::EPSILON {
        [0.0, 0.0, 1.0]
    } else {
        scale(vector, 1.0 / length)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mesh_decoder_rejects_inconsistent_counts_and_out_of_range_indices() {
        let mut asset = GeometryAsset {
            id: Uuid::new_v4(),
            name: "Test mesh".to_owned(),
            source_file_name: "mesh.obj".to_owned(),
            source_format: mecha_domain::GeometryFormat::Obj,
            source_sha256: "a".repeat(64),
            source_byte_length: 1,
            mesh_sha256: "b".repeat(64),
            mesh_byte_length: 24 + 3 * 12 + 3 * 4,
            vertex_count: 3,
            index_count: 3,
            source_unit: mecha_domain::LengthUnit::Meter,
            source_up_axis: mecha_domain::UpAxis::Z,
            importer: "viewport-test".to_owned(),
            importer_version: "0.1.0".to_owned(),
            warnings: Vec::new(),
            face_appearances: Vec::new(),
            cylindrical_features: Vec::new(),
        };
        let mut bytes = Vec::new();
        bytes.extend_from_slice(MESH_MAGIC);
        bytes.extend_from_slice(&3_u64.to_le_bytes());
        bytes.extend_from_slice(&3_u64.to_le_bytes());
        for vertex in [[0.0_f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]] {
            for value in vertex {
                bytes.extend_from_slice(&value.to_le_bytes());
            }
        }
        for index in [0_u32, 1, 2] {
            bytes.extend_from_slice(&index.to_le_bytes());
        }
        asset.mesh_byte_length = bytes.len() as u64;
        let mesh = ViewportMesh::decode(&asset, &bytes).expect("valid mesh");
        assert_eq!(mesh.triangle_count(), 1);
        assert_eq!(mesh.positions[1], [1.0, 0.0, 0.0]);

        let mut invalid = bytes.clone();
        let last = invalid.len() - 4;
        invalid[last..].copy_from_slice(&99_u32.to_le_bytes());
        assert!(ViewportMesh::decode(&asset, &invalid).is_err());
    }

    #[test]
    fn component_world_positions_apply_nested_local_transforms() {
        let parent = Component::assembly(
            "Parent",
            Transform {
                position_m: [1.0, 0.0, 0.0],
                ..Transform::identity()
            },
        );
        let child = Component {
            parent_component_id: Some(parent.id),
            transform: Transform {
                position_m: [0.0, 2.0, 0.0],
                ..Transform::identity()
            },
            ..Component::placeholder("Child")
        };
        let components = HashMap::from([(parent.id, &parent), (child.id, &child)]);
        let positions = component_world_positions(&child, &components, &[[0.0, 0.0, 3.0]])
            .expect("valid parent chain");
        assert_eq!(positions, vec![[1.0, 2.0, 3.0]]);
    }
}
