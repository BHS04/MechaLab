use std::{
    collections::{HashMap, HashSet},
    num::NonZeroU64,
    sync::{Arc, Mutex, RwLock},
    time::Instant,
};

use wgpu::util::DeviceExt as _;

use eframe::{
    egui,
    egui_wgpu::{self, wgpu},
};

pub const TARGET_WIDTH: u32 = 1600;
pub const TARGET_HEIGHT: u32 = 900;
pub const MAX_GPU_VIEWPORT_TRIANGLES: usize = 250_000;
pub const MAX_GPU_VIEWPORT_INSTANCES: usize = 16_384;
pub const MAX_GPU_MESH_CACHE_BYTES: usize = 256 * 1024 * 1024;
pub const MAX_GPU_GRID_VERTICES: usize = 4_096;
const VERTEX_STRIDE: u64 = 40;
const INSTANCE_UNIFORM_BYTES: u64 = 224;
const PICK_READBACK_BYTES_PER_ROW: u32 = 256;

fn build_triangle_edge_index_bytes(vertex_count: u32) -> Option<Vec<u8>> {
    if vertex_count == 0 || !vertex_count.is_multiple_of(3) {
        return None;
    }
    let index_count = vertex_count.checked_mul(2)?;
    let byte_capacity = usize::try_from(index_count).ok()?.checked_mul(4)?;
    let mut bytes = Vec::with_capacity(byte_capacity);
    for base in (0..vertex_count).step_by(3) {
        for index in [base, base + 1, base + 1, base + 2, base + 2, base] {
            bytes.extend_from_slice(&index.to_le_bytes());
        }
    }
    Some(bytes)
}

#[derive(Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct GpuMeshKey {
    pub mesh_sha256: String,
    pub face_appearance_sha256: String,
    pub display_lod_stride: usize,
}

#[derive(Clone, Debug)]
pub struct GpuMeshUpload {
    pub key: GpuMeshKey,
    pub vertex_bytes: Vec<u8>,
    pub vertex_count: u32,
}

#[derive(Clone, Debug)]
pub struct GpuMeshInstance {
    pub key: GpuMeshKey,
    pub component_id: uuid::Uuid,
    /// Column-major world transform from definition-local space to project space.
    pub model_matrix: [[f32; 4]; 4],
    /// Column-major inverse-transpose of the model matrix's linear 3x3 part.
    pub normal_matrix: [[f32; 4]; 4],
    pub appearance_override_srgba: [f32; 4],
    pub has_appearance_override: bool,
    pub selected: bool,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct GpuPickRequest {
    pub x: u32,
    pub y: u32,
    pub generation: u64,
}

#[derive(Default)]
struct PickReadbackState {
    in_flight: bool,
    generation: u64,
    completed: Option<Option<uuid::Uuid>>,
    queued: Option<(GpuPickRequest, Vec<uuid::Uuid>)>,
    request_started_at: Option<Instant>,
    last_pick_latency_ms: Option<f64>,
}

fn prefers_cpu_preview_for_adapter(device_type: wgpu::DeviceType) -> bool {
    device_type == wgpu::DeviceType::Cpu
}

fn resolve_picked_component(encoded_id: u32, component_ids: &[uuid::Uuid]) -> Option<uuid::Uuid> {
    encoded_id
        .checked_sub(1)
        .and_then(|index| component_ids.get(index as usize).copied())
}

fn start_pick_generation(state: &mut PickReadbackState) -> u64 {
    state.generation = state.generation.saturating_add(1);
    state.completed = None;
    state.queued = None;
    state.request_started_at = Some(Instant::now());
    state.generation
}

fn finish_pick_generation(
    state: &mut PickReadbackState,
    generation: u64,
    picked_component: Option<uuid::Uuid>,
) {
    if state.generation == generation {
        state.completed = Some(picked_component);
        state.last_pick_latency_ms = state
            .request_started_at
            .take()
            .map(|started_at| started_at.elapsed().as_secs_f64() * 1_000.0);
    }
    state.in_flight = false;
}

fn resolve_pick_request_for_frame(
    state: &mut PickReadbackState,
    requested: Option<GpuPickRequest>,
    current_component_ids: &[uuid::Uuid],
) -> Option<GpuPickRequest> {
    let is_valid = |request: GpuPickRequest| request.x < TARGET_WIDTH && request.y < TARGET_HEIGHT;
    let mut request = requested.filter(|request| is_valid(*request));

    if state.in_flight {
        if let Some(request) = request {
            state.queued = Some((request, current_component_ids.to_vec()));
        }
        return None;
    }

    if request.is_none() {
        if let Some((queued_request, queued_ids)) = state.queued.take()
            && queued_ids.as_slice() == current_component_ids
            && is_valid(queued_request)
        {
            request = Some(queued_request);
        }
    } else {
        // A new click is newer than any older deferred click.
        state.queued = None;
    }

    if request.is_some() {
        state.in_flight = true;
    }
    request
}

#[derive(Clone, Debug)]
pub struct ViewportDrawData {
    pub mesh_uploads: Vec<GpuMeshUpload>,
    pub instances: Vec<GpuMeshInstance>,
    /// Column-major view-projection matrix.
    pub view_projection: [[f32; 4]; 4],
    /// Definition-independent active workplane grid and reference axes as position/normal/sRGBA line vertices.
    pub grid_vertex_bytes: Vec<u8>,
    pub grid_vertex_count: u32,
    /// Set only for a click; never causes per-frame readback.
    pub pick_request: Option<GpuPickRequest>,
    /// Draw a depth-occluded silhouette outline from the cached display triangles.
    pub show_mesh_edges: bool,
}

/// Custom WGPU renderer resources are stored inside eframe's egui renderer.
/// The viewport remains embedded in the regular egui layout.
pub struct GpuViewportRenderer {
    resident_meshes: Arc<RwLock<HashSet<GpuMeshKey>>>,
    pick_state: Arc<Mutex<PickReadbackState>>,
    picking_supported: bool,
    adapter_name: String,
    adapter_device_type: wgpu::DeviceType,
}

impl GpuViewportRenderer {
    pub fn new(render_state: &egui_wgpu::RenderState) -> Option<Self> {
        Self::new_with_software_policy(render_state, false)
    }

    pub(crate) fn new_with_software_for_smoke(
        render_state: &egui_wgpu::RenderState,
    ) -> Option<Self> {
        Self::new_with_software_policy(render_state, true)
    }

    fn new_with_software_policy(
        render_state: &egui_wgpu::RenderState,
        allow_software_for_smoke: bool,
    ) -> Option<Self> {
        // A WGPU software rasterizer is still CPU rendering. Prefer the
        // deliberately bounded egui preview instead of routing the whole CAD
        // scene through a software ID/depth pipeline.
        let adapter_info = render_state.adapter.get_info();
        if !allow_software_for_smoke && prefers_cpu_preview_for_adapter(adapter_info.device_type) {
            return None;
        }

        let resident_meshes = Arc::new(RwLock::new(HashSet::new()));
        let pick_state = Arc::new(Mutex::new(PickReadbackState::default()));
        let resources = GpuViewportResources::new(
            &render_state.adapter,
            &render_state.device,
            render_state.target_format,
            Arc::clone(&resident_meshes),
            Arc::clone(&pick_state),
        );
        let picking_supported = resources.pick_pipeline.is_some();
        render_state
            .renderer
            .write()
            .callback_resources
            .insert(resources);
        Some(Self {
            resident_meshes,
            pick_state,
            picking_supported,
            adapter_name: adapter_info.name,
            adapter_device_type: adapter_info.device_type,
        })
    }

    #[must_use]
    pub fn is_mesh_resident(&self, key: &GpuMeshKey) -> bool {
        self.resident_meshes
            .read()
            .is_ok_and(|resident| resident.contains(key))
    }

    #[must_use]
    pub fn supports_gpu_picking(&self) -> bool {
        self.picking_supported
    }

    #[must_use]
    pub fn adapter_name(&self) -> &str {
        &self.adapter_name
    }

    #[must_use]
    pub fn adapter_device_type(&self) -> wgpu::DeviceType {
        self.adapter_device_type
    }

    #[must_use]
    pub fn last_pick_latency_ms(&self) -> Option<f64> {
        self.pick_state.lock().ok()?.last_pick_latency_ms
    }

    /// Start a new user intent and invalidate any older result still in flight.
    pub fn begin_pick_request(&self) -> u64 {
        let Ok(mut state) = self.pick_state.lock() else {
            return 0;
        };
        start_pick_generation(&mut state)
    }

    pub fn take_pick_result(&self) -> Option<Option<uuid::Uuid>> {
        self.pick_state.lock().ok()?.completed.take()
    }

    pub fn add_callback(
        &self,
        painter: &egui::Painter,
        rect: egui::Rect,
        draw_data: ViewportDrawData,
    ) {
        painter.add(egui_wgpu::Callback::new_paint_callback(
            rect,
            ViewportCallback {
                draw_data,
                repaint_context: painter.ctx().clone(),
            },
        ));
    }
}

struct CachedGpuMesh {
    vertex_buffer: wgpu::Buffer,
    vertex_count: u32,
    edge_index_buffer: Option<wgpu::Buffer>,
    edge_index_count: u32,
    byte_length: usize,
    last_used_frame: u64,
}

struct GpuViewportResources {
    mesh_pipeline: wgpu::RenderPipeline,
    outline_pipeline: wgpu::RenderPipeline,
    grid_pipeline: wgpu::RenderPipeline,
    grid_vertex_buffer: wgpu::Buffer,
    grid_uniform_buffer: wgpu::Buffer,
    grid_uniform_bind_group: wgpu::BindGroup,
    instance_uniform_buffer: wgpu::Buffer,
    instance_uniform_bind_group: wgpu::BindGroup,
    instance_uniform_stride: u64,
    mesh_cache: HashMap<GpuMeshKey, CachedGpuMesh>,
    mesh_cache_bytes: usize,
    frame_index: u64,
    resident_meshes: Arc<RwLock<HashSet<GpuMeshKey>>>,
    composite_pipeline: wgpu::RenderPipeline,
    composite_bind_group: wgpu::BindGroup,
    _color_texture: wgpu::Texture,
    color_view: wgpu::TextureView,
    _depth_texture: wgpu::Texture,
    depth_view: wgpu::TextureView,
    pick_pipeline: Option<wgpu::RenderPipeline>,
    _pick_texture: Option<wgpu::Texture>,
    pick_view: Option<wgpu::TextureView>,
    pick_readback_buffer: Option<Arc<wgpu::Buffer>>,
    pending_pick_component_ids: Option<Vec<uuid::Uuid>>,
    pending_pick_repaint_context: Option<egui::Context>,
    pending_pick_generation: Option<u64>,
    pick_state: Arc<Mutex<PickReadbackState>>,
}

impl GpuViewportResources {
    fn new(
        adapter: &wgpu::Adapter,
        device: &wgpu::Device,
        surface_format: wgpu::TextureFormat,
        resident_meshes: Arc<RwLock<HashSet<GpuMeshKey>>>,
        pick_state: Arc<Mutex<PickReadbackState>>,
    ) -> Self {
        let color_texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("mechalab-viewport-color"),
            size: wgpu::Extent3d {
                width: TARGET_WIDTH,
                height: TARGET_HEIGHT,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let color_view = color_texture.create_view(&wgpu::TextureViewDescriptor::default());

        let depth_texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("mechalab-viewport-depth"),
            size: wgpu::Extent3d {
                width: TARGET_WIDTH,
                height: TARGET_HEIGHT,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let depth_view = depth_texture.create_view(&wgpu::TextureViewDescriptor::default());

        let mesh_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("mechalab-viewport-mesh-shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("viewport_mesh.wgsl").into()),
        });
        let uniform_alignment =
            u64::from(device.limits().min_uniform_buffer_offset_alignment.max(1));
        let instance_uniform_stride =
            INSTANCE_UNIFORM_BYTES.div_ceil(uniform_alignment) * uniform_alignment;
        let instance_uniform_size = instance_uniform_stride * MAX_GPU_VIEWPORT_INSTANCES as u64;
        let mesh_uniform_layout =
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("mechalab-viewport-instance-uniform-layout"),
                entries: &[wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: true,
                        min_binding_size: NonZeroU64::new(INSTANCE_UNIFORM_BYTES),
                    },
                    count: None,
                }],
            });
        let mesh_pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("mechalab-viewport-mesh-pipeline-layout"),
            bind_group_layouts: &[Some(&mesh_uniform_layout)],
            immediate_size: 0,
        });
        const VERTEX_ATTRIBUTES: [wgpu::VertexAttribute; 3] = [
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 0,
                shader_location: 0,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 12,
                shader_location: 1,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x4,
                offset: 24,
                shader_location: 2,
            },
        ];
        let vertex_layout = wgpu::VertexBufferLayout {
            array_stride: VERTEX_STRIDE,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &VERTEX_ATTRIBUTES,
        };
        let mesh_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("mechalab-viewport-depth-mesh-pipeline"),
            layout: Some(&mesh_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &mesh_shader,
                entry_point: Some("vs_main"),
                buffers: &[Some(vertex_layout.clone())],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                strip_index_format: None,
                front_face: wgpu::FrontFace::Ccw,
                cull_mode: None,
                unclipped_depth: false,
                polygon_mode: wgpu::PolygonMode::Fill,
                conservative: false,
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &mesh_shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: wgpu::TextureFormat::Rgba8UnormSrgb,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            multiview_mask: None,
            cache: None,
        });
        // The active workplane uses the same camera/mesh shader and the scene's depth
        // attachment, but it never writes depth. Foreground geometry therefore
        // occludes grid lines instead of being painted over by an egui overlay.
        let grid_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("mechalab-viewport-depth-aware-grid-pipeline"),
            layout: Some(&mesh_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &mesh_shader,
                entry_point: Some("vs_main"),
                buffers: &[Some(vertex_layout.clone())],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::LineList,
                strip_index_format: None,
                front_face: wgpu::FrontFace::Ccw,
                cull_mode: None,
                unclipped_depth: false,
                polygon_mode: wgpu::PolygonMode::Fill,
                conservative: false,
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &mesh_shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: wgpu::TextureFormat::Rgba8UnormSrgb,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            multiview_mask: None,
            cache: None,
        });

        // Silhouette lines are drawn into the color target before opaque faces.
        // The following face pass covers hidden/internal edges without needing
        // polygon-line GPU features or a second depth buffer.
        let outline_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("mechalab-viewport-silhouette-outline-pipeline"),
            layout: Some(&mesh_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &mesh_shader,
                entry_point: Some("vs_main"),
                buffers: &[Some(vertex_layout.clone())],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::LineList,
                strip_index_format: None,
                front_face: wgpu::FrontFace::Ccw,
                cull_mode: None,
                unclipped_depth: false,
                polygon_mode: wgpu::PolygonMode::Fill,
                conservative: false,
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::Always),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &mesh_shader,
                entry_point: Some("fs_outline"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: wgpu::TextureFormat::Rgba8UnormSrgb,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            multiview_mask: None,
            cache: None,
        });

        let grid_vertex_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("mechalab-viewport-workplane-line-vertices"),
            size: (MAX_GPU_GRID_VERTICES * VERTEX_STRIDE as usize) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let grid_uniform_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("mechalab-viewport-workplane-line-uniforms"),
            size: INSTANCE_UNIFORM_BYTES,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let grid_uniform_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("mechalab-viewport-workplane-line-uniform-bind-group"),
            layout: &mesh_uniform_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &grid_uniform_buffer,
                    offset: 0,
                    size: NonZeroU64::new(INSTANCE_UNIFORM_BYTES),
                }),
            }],
        });

        // R32Uint picking uses the adapter's ordinary format support; no
        // optional GPU feature is required. Keep CPU picking when unsupported.
        let pick_format_supported = adapter
            .get_texture_format_features(wgpu::TextureFormat::R32Uint)
            .allowed_usages
            .contains(wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC);
        let (pick_pipeline, pick_texture, pick_view, pick_readback_buffer) =
            if pick_format_supported {
                let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                    label: Some("mechalab-viewport-component-id-pipeline"),
                    layout: Some(&mesh_pipeline_layout),
                    vertex: wgpu::VertexState {
                        module: &mesh_shader,
                        entry_point: Some("vs_main"),
                        buffers: &[Some(vertex_layout)],
                        compilation_options: wgpu::PipelineCompilationOptions::default(),
                    },
                    primitive: wgpu::PrimitiveState {
                        topology: wgpu::PrimitiveTopology::TriangleList,
                        strip_index_format: None,
                        front_face: wgpu::FrontFace::Ccw,
                        cull_mode: None,
                        unclipped_depth: false,
                        polygon_mode: wgpu::PolygonMode::Fill,
                        conservative: false,
                    },
                    depth_stencil: Some(wgpu::DepthStencilState {
                        format: wgpu::TextureFormat::Depth32Float,
                        depth_write_enabled: Some(false),
                        depth_compare: Some(wgpu::CompareFunction::LessEqual),
                        stencil: wgpu::StencilState::default(),
                        bias: wgpu::DepthBiasState::default(),
                    }),
                    multisample: wgpu::MultisampleState::default(),
                    fragment: Some(wgpu::FragmentState {
                        module: &mesh_shader,
                        entry_point: Some("fs_pick"),
                        targets: &[Some(wgpu::ColorTargetState {
                            format: wgpu::TextureFormat::R32Uint,
                            blend: None,
                            write_mask: wgpu::ColorWrites::ALL,
                        })],
                        compilation_options: wgpu::PipelineCompilationOptions::default(),
                    }),
                    multiview_mask: None,
                    cache: None,
                });
                let texture = device.create_texture(&wgpu::TextureDescriptor {
                    label: Some("mechalab-viewport-component-id"),
                    size: wgpu::Extent3d {
                        width: TARGET_WIDTH,
                        height: TARGET_HEIGHT,
                        depth_or_array_layers: 1,
                    },
                    mip_level_count: 1,
                    sample_count: 1,
                    dimension: wgpu::TextureDimension::D2,
                    format: wgpu::TextureFormat::R32Uint,
                    usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
                    view_formats: &[],
                });
                let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
                let readback = Arc::new(device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("mechalab-viewport-pick-readback"),
                    size: u64::from(PICK_READBACK_BYTES_PER_ROW),
                    usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                    mapped_at_creation: false,
                }));
                (Some(pipeline), Some(texture), Some(view), Some(readback))
            } else {
                (None, None, None, None)
            };

        let instance_uniform_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("mechalab-viewport-instance-uniforms"),
            size: instance_uniform_size,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let instance_uniform_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("mechalab-viewport-instance-uniform-bind-group"),
            layout: &mesh_uniform_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &instance_uniform_buffer,
                    offset: 0,
                    size: NonZeroU64::new(INSTANCE_UNIFORM_BYTES),
                }),
            }],
        });

        let composite_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("mechalab-viewport-composite-shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("viewport_composite.wgsl").into()),
        });
        let composite_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("mechalab-viewport-composite-layout"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("mechalab-viewport-composite-sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            ..Default::default()
        });
        let composite_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("mechalab-viewport-composite-bind-group"),
            layout: &composite_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&color_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&sampler),
                },
            ],
        });
        let composite_pipeline_layout =
            device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("mechalab-viewport-composite-pipeline-layout"),
                bind_group_layouts: &[Some(&composite_layout)],
                immediate_size: 0,
            });
        let composite_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("mechalab-viewport-composite-pipeline"),
            layout: Some(&composite_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &composite_shader,
                entry_point: Some("vs_main"),
                buffers: &[],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &composite_shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: surface_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            multiview_mask: None,
            cache: None,
        });

        Self {
            mesh_pipeline,
            outline_pipeline,
            grid_pipeline,
            grid_vertex_buffer,
            grid_uniform_buffer,
            grid_uniform_bind_group,
            instance_uniform_buffer,
            instance_uniform_bind_group,
            instance_uniform_stride,
            mesh_cache: HashMap::new(),
            mesh_cache_bytes: 0,
            frame_index: 0,
            resident_meshes,
            composite_pipeline,
            composite_bind_group,
            _color_texture: color_texture,
            color_view,
            _depth_texture: depth_texture,
            depth_view,
            pick_pipeline,
            _pick_texture: pick_texture,
            pick_view,
            pick_readback_buffer,
            pending_pick_component_ids: None,
            pending_pick_repaint_context: None,
            pending_pick_generation: None,
            pick_state,
        }
    }
    fn insert_mesh_upload(&mut self, device: &wgpu::Device, upload: &GpuMeshUpload) {
        let expected = usize::try_from(upload.vertex_count)
            .ok()
            .and_then(|count| count.checked_mul(VERTEX_STRIDE as usize));
        if upload.key.mesh_sha256.len() != 64
            || upload.key.face_appearance_sha256.len() != 64
            || upload.key.display_lod_stride == 0
            || expected != Some(upload.vertex_bytes.len())
            || upload.vertex_count == 0
            || !upload.vertex_count.is_multiple_of(3)
            || upload.vertex_bytes.len() > MAX_GPU_MESH_CACHE_BYTES
        {
            return;
        }

        if let Some(existing) = self.mesh_cache.get_mut(&upload.key) {
            existing.last_used_frame = self.frame_index;
            return;
        }

        while self
            .mesh_cache_bytes
            .saturating_add(upload.vertex_bytes.len())
            > MAX_GPU_MESH_CACHE_BYTES
        {
            let evict_key = self
                .mesh_cache
                .iter()
                .filter(|(_, mesh)| mesh.last_used_frame < self.frame_index)
                .min_by_key(|(key, mesh)| (mesh.last_used_frame, (*key).clone()))
                .map(|(key, _)| key.clone());
            let Some(evict_key) = evict_key else {
                return;
            };
            if let Some(evicted) = self.mesh_cache.remove(&evict_key) {
                self.mesh_cache_bytes = self.mesh_cache_bytes.saturating_sub(evicted.byte_length);
                if let Ok(mut resident) = self.resident_meshes.write() {
                    resident.remove(&evict_key);
                }
            }
        }

        let vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("mechalab-cached-definition-mesh"),
            contents: &upload.vertex_bytes,
            usage: wgpu::BufferUsages::VERTEX,
        });
        let byte_length = upload.vertex_bytes.len();
        self.mesh_cache_bytes = self.mesh_cache_bytes.saturating_add(byte_length);
        self.mesh_cache.insert(
            upload.key.clone(),
            CachedGpuMesh {
                vertex_buffer,
                vertex_count: upload.vertex_count,
                edge_index_buffer: None,
                edge_index_count: 0,
                byte_length,
                last_used_frame: self.frame_index,
            },
        );
        if let Ok(mut resident) = self.resident_meshes.write() {
            resident.insert(upload.key.clone());
        }
    }

    fn ensure_edge_index_buffer(&mut self, device: &wgpu::Device, key: &GpuMeshKey) -> bool {
        if self
            .mesh_cache
            .get(key)
            .is_some_and(|mesh| mesh.edge_index_buffer.is_some())
        {
            return true;
        }
        let Some(vertex_count) = self.mesh_cache.get(key).map(|mesh| mesh.vertex_count) else {
            return false;
        };
        let Some(index_bytes) = build_triangle_edge_index_bytes(vertex_count) else {
            return false;
        };
        let additional_bytes = index_bytes.len();
        if additional_bytes > MAX_GPU_MESH_CACHE_BYTES {
            return false;
        }

        while self.mesh_cache_bytes.saturating_add(additional_bytes) > MAX_GPU_MESH_CACHE_BYTES {
            let evict_key = self
                .mesh_cache
                .iter()
                .filter(|(candidate, mesh)| {
                    *candidate != key && mesh.last_used_frame < self.frame_index
                })
                .min_by_key(|(candidate, mesh)| (mesh.last_used_frame, (*candidate).clone()))
                .map(|(candidate, _)| candidate.clone());
            let Some(evict_key) = evict_key else {
                return false;
            };
            if let Some(evicted) = self.mesh_cache.remove(&evict_key) {
                self.mesh_cache_bytes = self.mesh_cache_bytes.saturating_sub(evicted.byte_length);
                if let Ok(mut resident) = self.resident_meshes.write() {
                    resident.remove(&evict_key);
                }
            }
        }

        let index_count = vertex_count.saturating_mul(2);
        let index_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("mechalab-cached-silhouette-edge-indices"),
            contents: &index_bytes,
            usage: wgpu::BufferUsages::INDEX,
        });
        let Some(mesh) = self.mesh_cache.get_mut(key) else {
            return false;
        };
        mesh.edge_index_buffer = Some(index_buffer);
        mesh.edge_index_count = index_count;
        mesh.byte_length = mesh.byte_length.saturating_add(additional_bytes);
        self.mesh_cache_bytes = self.mesh_cache_bytes.saturating_add(additional_bytes);
        true
    }
}

struct ViewportCallback {
    draw_data: ViewportDrawData,
    repaint_context: egui::Context,
}

impl egui_wgpu::CallbackTrait for ViewportCallback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen_descriptor: &egui_wgpu::ScreenDescriptor,
        encoder: &mut wgpu::CommandEncoder,
        callback_resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        let Some(resources) = callback_resources.get_mut::<GpuViewportResources>() else {
            return Vec::new();
        };

        // The previous frame's copy has now been submitted. Only now request
        // mapping, so the readback buffer cannot become mapped before its GPU
        // copy operation enters the queue.
        if let (Some(component_ids), Some(readback)) = (
            resources.pending_pick_component_ids.take(),
            resources.pick_readback_buffer.as_ref(),
        ) {
            let readback = Arc::clone(readback);
            let pick_state = Arc::clone(&resources.pick_state);
            let repaint_context = resources
                .pending_pick_repaint_context
                .take()
                .unwrap_or_else(|| self.repaint_context.clone());
            let request_generation = resources.pending_pick_generation.take().unwrap_or(0);
            let callback_readback = Arc::clone(&readback);
            readback
                .slice(..)
                .map_async(wgpu::MapMode::Read, move |map_result| {
                    let picked_component = if map_result.is_ok() {
                        match callback_readback.slice(..).get_mapped_range() {
                            Ok(mapped) => {
                                let encoded_id = u32::from_le_bytes([
                                    mapped[0], mapped[1], mapped[2], mapped[3],
                                ]);
                                drop(mapped);
                                callback_readback.unmap();
                                resolve_picked_component(encoded_id, &component_ids)
                            }
                            Err(_) => {
                                callback_readback.unmap();
                                None
                            }
                        }
                    } else {
                        None
                    };

                    if let Ok(mut state) = pick_state.lock() {
                        finish_pick_generation(&mut state, request_generation, picked_component);
                    }
                    repaint_context.request_repaint();
                });
        }

        if self.draw_data.instances.is_empty() {
            return Vec::new();
        }
        resources.frame_index = resources.frame_index.saturating_add(1);

        // Mark meshes needed by this frame before inserting new uploads. LRU
        // eviction must never evict an already-resident mesh referenced later
        // in the same draw list.
        for instance in self
            .draw_data
            .instances
            .iter()
            .take(MAX_GPU_VIEWPORT_INSTANCES)
        {
            if let Some(mesh) = resources.mesh_cache.get_mut(&instance.key) {
                mesh.last_used_frame = resources.frame_index;
            }
        }
        for upload in &self.draw_data.mesh_uploads {
            resources.insert_mesh_upload(device, upload);
        }

        let instance_count = self
            .draw_data
            .instances
            .len()
            .min(MAX_GPU_VIEWPORT_INSTANCES);
        if self.draw_data.show_mesh_edges {
            for instance in self.draw_data.instances.iter().take(instance_count) {
                let _ = resources.ensure_edge_index_buffer(device, &instance.key);
            }
        }
        let uniform_size = instance_count * resources.instance_uniform_stride as usize;
        if uniform_size > 0 {
            let mut uniform_bytes = vec![0_u8; uniform_size];
            for (index, instance) in self
                .draw_data
                .instances
                .iter()
                .take(instance_count)
                .enumerate()
            {
                let offset = index * resources.instance_uniform_stride as usize;
                let target = &mut uniform_bytes[offset..offset + INSTANCE_UNIFORM_BYTES as usize];
                let mut cursor = 0;
                for matrix in [
                    self.draw_data.view_projection,
                    instance.model_matrix,
                    instance.normal_matrix,
                ] {
                    for column in matrix {
                        for value in column {
                            target[cursor..cursor + 4].copy_from_slice(&value.to_le_bytes());
                            cursor += 4;
                        }
                    }
                }
                for value in instance.appearance_override_srgba {
                    target[cursor..cursor + 4].copy_from_slice(&value.to_le_bytes());
                    cursor += 4;
                }
                let flags: [f32; 4] = [
                    if instance.has_appearance_override {
                        1.0
                    } else {
                        0.0
                    },
                    if instance.selected { 1.0 } else { 0.0 },
                    (index + 1) as f32,
                    0.0,
                ];
                for value in flags {
                    target[cursor..cursor + 4].copy_from_slice(&value.to_le_bytes());
                    cursor += 4;
                }
            }
            queue.write_buffer(&resources.instance_uniform_buffer, 0, &uniform_bytes);
        }

        if self.draw_data.show_mesh_edges {
            let mut outline_pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("mechalab-viewport-silhouette-outline-pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &resources.color_view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: 0.085,
                            g: 0.09,
                            b: 0.105,
                            a: 1.0,
                        }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &resources.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            outline_pass.set_pipeline(&resources.outline_pipeline);
            for (index, instance) in self
                .draw_data
                .instances
                .iter()
                .take(instance_count)
                .enumerate()
            {
                let Some(mesh) = resources.mesh_cache.get(&instance.key) else {
                    continue;
                };
                let Some(edge_indices) = mesh.edge_index_buffer.as_ref() else {
                    continue;
                };
                if mesh.edge_index_count == 0 {
                    continue;
                }
                let dynamic_offset = (index as u64 * resources.instance_uniform_stride) as u32;
                outline_pass.set_bind_group(
                    0,
                    &resources.instance_uniform_bind_group,
                    &[dynamic_offset],
                );
                outline_pass.set_vertex_buffer(0, mesh.vertex_buffer.slice(..));
                outline_pass.set_index_buffer(edge_indices.slice(..), wgpu::IndexFormat::Uint32);
                outline_pass.draw_indexed(0..mesh.edge_index_count, 0, 0..1);
            }
            drop(outline_pass);
        }

        let mut render_pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("mechalab-viewport-depth-pass"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &resources.color_view,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: if self.draw_data.show_mesh_edges {
                        wgpu::LoadOp::Load
                    } else {
                        wgpu::LoadOp::Clear(wgpu::Color {
                            r: 0.085,
                            g: 0.09,
                            b: 0.105,
                            a: 1.0,
                        })
                    },
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &resources.depth_view,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(1.0),
                    store: wgpu::StoreOp::Store,
                }),
                stencil_ops: None,
            }),
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        render_pass.set_pipeline(&resources.mesh_pipeline);
        for (index, instance) in self
            .draw_data
            .instances
            .iter()
            .take(instance_count)
            .enumerate()
        {
            let Some(mesh) = resources.mesh_cache.get(&instance.key) else {
                continue;
            };
            let dynamic_offset = (index as u64 * resources.instance_uniform_stride) as u32;
            render_pass.set_bind_group(
                0,
                &resources.instance_uniform_bind_group,
                &[dynamic_offset],
            );
            render_pass.set_vertex_buffer(0, mesh.vertex_buffer.slice(..));
            render_pass.draw(0..mesh.vertex_count, 0..1);
        }
        drop(render_pass);

        // Reuse the active camera, an identity grid model transform, and a +Z
        // normal matrix. The grid is rendered after the scene with depth writes
        // disabled and Load operations for both attachments.
        if self.draw_data.grid_vertex_count > 0 {
            let expected_grid_bytes = usize::try_from(self.draw_data.grid_vertex_count)
                .ok()
                .and_then(|count| count.checked_mul(VERTEX_STRIDE as usize));
            if expected_grid_bytes == Some(self.draw_data.grid_vertex_bytes.len())
                && self.draw_data.grid_vertex_count as usize <= MAX_GPU_GRID_VERTICES
            {
                let identity = [
                    [1.0_f32, 0.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0, 0.0],
                    [0.0, 0.0, 0.0, 1.0],
                ];
                let mut grid_uniform_bytes = Vec::with_capacity(INSTANCE_UNIFORM_BYTES as usize);
                for matrix in [self.draw_data.view_projection, identity, identity] {
                    for column in matrix {
                        for value in column {
                            grid_uniform_bytes.extend_from_slice(&value.to_le_bytes());
                        }
                    }
                }
                for _ in 0..8 {
                    grid_uniform_bytes.extend_from_slice(&0.0_f32.to_le_bytes());
                }
                queue.write_buffer(&resources.grid_uniform_buffer, 0, &grid_uniform_bytes);
                queue.write_buffer(
                    &resources.grid_vertex_buffer,
                    0,
                    &self.draw_data.grid_vertex_bytes,
                );

                let mut grid_pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("mechalab-viewport-depth-aware-workplane-pass"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &resources.color_view,
                        depth_slice: None,
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Load,
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                        view: &resources.depth_view,
                        depth_ops: Some(wgpu::Operations {
                            load: wgpu::LoadOp::Load,
                            store: wgpu::StoreOp::Store,
                        }),
                        stencil_ops: None,
                    }),
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                });
                grid_pass.set_pipeline(&resources.grid_pipeline);
                grid_pass.set_bind_group(0, &resources.grid_uniform_bind_group, &[0]);
                grid_pass.set_vertex_buffer(
                    0,
                    resources
                        .grid_vertex_buffer
                        .slice(0..expected_grid_bytes.unwrap_or_default() as u64),
                );
                grid_pass.draw(0..self.draw_data.grid_vertex_count, 0..1);
            }
        }

        // Serialize access to the single readback buffer. When another click
        // arrives while it is mapped, retain only the newest request and replay
        // it once the prior map callback releases the buffer.
        // Do not allocate/copy component UUIDs during ordinary frames. Build
        // the mapping only for a pending click or a deferred click being replayed.
        let (request_to_schedule, mut component_ids_for_pick) = resources
            .pick_state
            .lock()
            .ok()
            .map_or((None, Vec::new()), |mut state| {
                let needs_component_ids = (state.in_flight
                    && self.draw_data.pick_request.is_some())
                    || (!state.in_flight
                        && self.draw_data.pick_request.is_none()
                        && state.queued.is_some());
                let component_ids = if needs_component_ids {
                    self.draw_data
                        .instances
                        .iter()
                        .take(instance_count)
                        .map(|instance| instance.component_id)
                        .collect()
                } else {
                    Vec::new()
                };
                let request = resolve_pick_request_for_frame(
                    &mut state,
                    self.draw_data.pick_request,
                    &component_ids,
                );
                (request, component_ids)
            });

        // The pass is click-only and shares the scene depth attachment.
        if let Some(request) = request_to_schedule
            && let (Some(pipeline), Some(pick_view), Some(pick_texture), Some(readback)) = (
                resources.pick_pipeline.as_ref(),
                resources.pick_view.as_ref(),
                resources._pick_texture.as_ref(),
                resources.pick_readback_buffer.as_ref(),
            )
        {
            let mut pick_pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("mechalab-viewport-component-id-pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: pick_view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &resources.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Load,
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            pick_pass.set_pipeline(pipeline);
            // Only one pixel is needed for an ID query. Scissor before
            // rasterization to avoid filling the full-size picking target.
            pick_pass.set_scissor_rect(request.x, request.y, 1, 1);
            for (index, instance) in self
                .draw_data
                .instances
                .iter()
                .take(instance_count)
                .enumerate()
            {
                let Some(mesh) = resources.mesh_cache.get(&instance.key) else {
                    continue;
                };
                let dynamic_offset = (index as u64 * resources.instance_uniform_stride) as u32;
                pick_pass.set_bind_group(
                    0,
                    &resources.instance_uniform_bind_group,
                    &[dynamic_offset],
                );
                pick_pass.set_vertex_buffer(0, mesh.vertex_buffer.slice(..));
                pick_pass.draw(0..mesh.vertex_count, 0..1);
            }
            drop(pick_pass);

            encoder.copy_texture_to_buffer(
                wgpu::TexelCopyTextureInfo {
                    texture: pick_texture,
                    mip_level: 0,
                    origin: wgpu::Origin3d {
                        x: request.x,
                        y: request.y,
                        z: 0,
                    },
                    aspect: wgpu::TextureAspect::All,
                },
                wgpu::TexelCopyBufferInfo {
                    buffer: readback,
                    layout: wgpu::TexelCopyBufferLayout {
                        offset: 0,
                        bytes_per_row: Some(PICK_READBACK_BYTES_PER_ROW),
                        rows_per_image: Some(1),
                    },
                },
                wgpu::Extent3d {
                    width: 1,
                    height: 1,
                    depth_or_array_layers: 1,
                },
            );

            if component_ids_for_pick.is_empty() {
                component_ids_for_pick = self
                    .draw_data
                    .instances
                    .iter()
                    .take(instance_count)
                    .map(|instance| instance.component_id)
                    .collect();
            }
            resources.pending_pick_component_ids = Some(component_ids_for_pick);
            resources.pending_pick_generation = Some(request.generation);
            resources.pending_pick_repaint_context = Some(self.repaint_context.clone());
            // Guarantee a subsequent prepare cycle so mapping begins only
            // after this callback's encoder has been submitted.
            self.repaint_context.request_repaint();
        }
        Vec::new()
    }
    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        callback_resources: &egui_wgpu::CallbackResources,
    ) {
        let Some(resources) = callback_resources.get::<GpuViewportResources>() else {
            return;
        };
        render_pass.set_pipeline(&resources.composite_pipeline);
        render_pass.set_bind_group(0, &resources.composite_bind_group, &[]);
        render_pass.draw(0..3, 0..1);
    }
}
#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::{
        GpuMeshKey, GpuPickRequest, PickReadbackState, build_triangle_edge_index_bytes,
        finish_pick_generation, prefers_cpu_preview_for_adapter, resolve_pick_request_for_frame,
        resolve_picked_component, start_pick_generation, wgpu,
    };
    use naga::{
        front::wgsl,
        valid::{Capabilities, ValidationFlags, Validator},
    };

    #[test]
    fn triangle_edge_index_builder_emits_closed_triangle_edges() {
        let bytes = build_triangle_edge_index_bytes(6).expect("two triangles");
        let (index_chunks, remainder) = bytes.as_chunks::<4>();
        assert!(remainder.is_empty());
        let indices: Vec<u32> = index_chunks
            .iter()
            .map(|chunk| u32::from_le_bytes(*chunk))
            .collect();
        assert_eq!(indices, vec![0, 1, 1, 2, 2, 0, 3, 4, 4, 5, 5, 3]);
    }

    #[test]
    fn triangle_edge_index_builder_rejects_incomplete_triangle_lists() {
        assert!(build_triangle_edge_index_bytes(0).is_none());
        assert!(build_triangle_edge_index_bytes(1).is_none());
        assert!(build_triangle_edge_index_bytes(2).is_none());
        assert!(build_triangle_edge_index_bytes(4).is_none());
    }

    #[test]
    fn cpu_software_adapter_uses_the_bounded_cpu_preview() {
        assert!(prefers_cpu_preview_for_adapter(wgpu::DeviceType::Cpu));
        assert!(!prefers_cpu_preview_for_adapter(
            wgpu::DeviceType::IntegratedGpu
        ));
        assert!(!prefers_cpu_preview_for_adapter(
            wgpu::DeviceType::DiscreteGpu
        ));
    }

    #[test]
    fn newer_pick_generation_invalidates_old_queued_clicks() {
        let mut state = PickReadbackState {
            in_flight: true,
            queued: Some((
                GpuPickRequest {
                    x: 2,
                    y: 3,
                    generation: 0,
                },
                vec![uuid::Uuid::from_u128(1)],
            )),
            ..Default::default()
        };

        assert_eq!(start_pick_generation(&mut state), 1);
        assert_eq!(state.queued, None);
        assert_eq!(state.completed, None);
        assert!(state.in_flight);
    }

    #[test]
    fn stale_gpu_result_cannot_overwrite_a_newer_click() {
        let mut state = PickReadbackState {
            in_flight: true,
            generation: 2,
            ..Default::default()
        };
        let component = uuid::Uuid::from_u128(42);

        finish_pick_generation(&mut state, 1, Some(component));

        assert_eq!(state.completed, None);
        assert!(!state.in_flight);
    }

    #[test]
    fn current_generation_background_result_is_delivered_as_a_clear_selection() {
        let mut state = PickReadbackState {
            in_flight: true,
            generation: 3,
            ..Default::default()
        };

        finish_pick_generation(&mut state, 3, None);

        assert_eq!(state.completed, Some(None));
        assert!(!state.in_flight);
    }

    #[test]
    fn latest_click_is_queued_and_replayed_after_readback_finishes() {
        let component = uuid::Uuid::from_u128(99);
        let ids = [component];
        let request = GpuPickRequest {
            x: 25,
            y: 75,
            generation: 5,
        };
        let mut state = PickReadbackState {
            in_flight: true,
            ..Default::default()
        };

        assert_eq!(
            resolve_pick_request_for_frame(&mut state, Some(request), &ids),
            None,
        );
        assert_eq!(state.queued, Some((request, ids.to_vec())));
        assert!(state.in_flight);

        state.in_flight = false;
        assert_eq!(
            resolve_pick_request_for_frame(&mut state, None, &ids),
            Some(request),
        );
        assert_eq!(state.queued, None);
        assert!(state.in_flight);
    }

    #[test]
    fn queued_click_is_dropped_when_component_submission_changes() {
        let old_component = uuid::Uuid::from_u128(1);
        let new_component = uuid::Uuid::from_u128(2);
        let request = GpuPickRequest {
            x: 10,
            y: 10,
            generation: 4,
        };
        let mut state = PickReadbackState {
            queued: Some((request, vec![old_component])),
            ..Default::default()
        };

        assert_eq!(
            resolve_pick_request_for_frame(&mut state, None, &[new_component]),
            None,
        );
        assert_eq!(state.queued, None);
        assert!(!state.in_flight);
    }

    #[test]
    fn component_id_zero_is_background_and_ids_map_to_submission_order() {
        let first = uuid::Uuid::from_u128(11);
        let second = uuid::Uuid::from_u128(22);
        let ids = [first, second];

        assert_eq!(resolve_picked_component(0, &ids), None);
        assert_eq!(resolve_picked_component(1, &ids), Some(first));
        assert_eq!(resolve_picked_component(2, &ids), Some(second));
        assert_eq!(resolve_picked_component(3, &ids), None);
    }

    #[test]
    fn gpu_mesh_cache_key_distinguishes_sampled_display_lods() {
        let full_detail = GpuMeshKey {
            mesh_sha256: "a".repeat(64),
            face_appearance_sha256: "b".repeat(64),
            display_lod_stride: 1,
        };
        let sampled = GpuMeshKey {
            mesh_sha256: "a".repeat(64),
            face_appearance_sha256: "b".repeat(64),
            display_lod_stride: 4,
        };
        let same_sample = GpuMeshKey {
            mesh_sha256: "a".repeat(64),
            face_appearance_sha256: "b".repeat(64),
            display_lod_stride: 4,
        };

        let mut cache_keys = HashSet::new();
        cache_keys.insert(full_detail.clone());
        cache_keys.insert(sampled.clone());
        cache_keys.insert(same_sample);

        assert_ne!(full_detail, sampled);
        assert_eq!(cache_keys.len(), 2);
    }

    #[test]
    fn gpu_mesh_cache_key_distinguishes_face_appearance_metadata() {
        let default_style = GpuMeshKey {
            mesh_sha256: "a".repeat(64),
            face_appearance_sha256: "b".repeat(64),
            display_lod_stride: 1,
        };
        let different_style = GpuMeshKey {
            face_appearance_sha256: "c".repeat(64),
            ..default_style.clone()
        };
        assert_ne!(default_style, different_style);

        let mut cache_keys = HashSet::new();
        cache_keys.insert(default_style);
        cache_keys.insert(different_style);
        assert_eq!(cache_keys.len(), 2);
    }

    fn validate_shader(label: &str, source: &str) {
        let module = wgsl::parse_str(source)
            .unwrap_or_else(|error| panic!("{label} WGSL parsing failed: {error}"));
        Validator::new(ValidationFlags::all(), Capabilities::all())
            .validate(&module)
            .unwrap_or_else(|error| panic!("{label} WGSL validation failed: {error}"));
    }

    #[test]
    fn viewport_mesh_shader_parses_and_validates() {
        validate_shader("viewport mesh", include_str!("viewport_mesh.wgsl"));
    }

    #[test]
    fn viewport_composite_shader_parses_and_validates() {
        validate_shader(
            "viewport composite",
            include_str!("viewport_composite.wgsl"),
        );
    }
}
