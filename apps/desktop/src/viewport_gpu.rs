use std::num::NonZeroU64;

use eframe::{
    egui,
    egui_wgpu::{self, wgpu},
};

pub const TARGET_WIDTH: u32 = 1600;
pub const TARGET_HEIGHT: u32 = 900;
pub const MAX_GPU_VIEWPORT_TRIANGLES: usize = 250_000;
const VERTEX_STRIDE: u64 = 28;
const MAX_GPU_VIEWPORT_VERTEX_BYTES: usize =
    MAX_GPU_VIEWPORT_TRIANGLES * 3 * VERTEX_STRIDE as usize;
const UNIFORM_BYTES: u64 = 64;

#[derive(Clone, Debug)]
pub struct ViewportDrawData {
    pub vertex_bytes: Vec<u8>,
    pub vertex_count: u32,
    /// Column-major view-projection matrix.
    pub view_projection: [[f32; 4]; 4],
}

/// Custom WGPU renderer resources are stored inside eframe's egui renderer.
/// The viewport remains embedded in the regular egui layout.
pub struct GpuViewportRenderer;

impl GpuViewportRenderer {
    pub fn new(render_state: &egui_wgpu::RenderState) -> Self {
        let resources = GpuViewportResources::new(&render_state.device, render_state.target_format);
        render_state
            .renderer
            .write()
            .callback_resources
            .insert(resources);
        Self
    }

    pub fn add_callback(
        &self,
        painter: &egui::Painter,
        rect: egui::Rect,
        draw_data: ViewportDrawData,
    ) {
        painter.add(egui_wgpu::Callback::new_paint_callback(
            rect,
            ViewportCallback { draw_data },
        ));
    }
}

struct GpuViewportResources {
    mesh_pipeline: wgpu::RenderPipeline,
    mesh_vertex_buffer: wgpu::Buffer,
    mesh_uniform_buffer: wgpu::Buffer,
    mesh_uniform_bind_group: wgpu::BindGroup,
    composite_pipeline: wgpu::RenderPipeline,
    composite_bind_group: wgpu::BindGroup,
    _color_texture: wgpu::Texture,
    color_view: wgpu::TextureView,
    _depth_texture: wgpu::Texture,
    depth_view: wgpu::TextureView,
}

impl GpuViewportResources {
    fn new(device: &wgpu::Device, surface_format: wgpu::TextureFormat) -> Self {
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
        let mesh_uniform_layout =
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("mechalab-viewport-mesh-uniform-layout"),
                entries: &[wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: NonZeroU64::new(UNIFORM_BYTES),
                    },
                    count: None,
                }],
            });
        let mesh_pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("mechalab-viewport-mesh-pipeline-layout"),
            bind_group_layouts: &[Some(&mesh_uniform_layout)],
            immediate_size: 0,
        });
        const VERTEX_ATTRIBUTES: [wgpu::VertexAttribute; 2] = [
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 0,
                shader_location: 0,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x4,
                offset: 12,
                shader_location: 1,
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
        let mesh_vertex_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("mechalab-viewport-persistent-frame-vertices"),
            size: MAX_GPU_VIEWPORT_VERTEX_BYTES as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mesh_uniform_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("mechalab-viewport-view-projection"),
            size: UNIFORM_BYTES,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mesh_uniform_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("mechalab-viewport-mesh-uniform"),
            layout: &mesh_uniform_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: mesh_uniform_buffer.as_entire_binding(),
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
            mesh_vertex_buffer,
            mesh_uniform_buffer,
            mesh_uniform_bind_group,
            composite_pipeline,
            composite_bind_group,
            _color_texture: color_texture,
            color_view,
            _depth_texture: depth_texture,
            depth_view,
        }
    }
}

struct ViewportCallback {
    draw_data: ViewportDrawData,
}

impl egui_wgpu::CallbackTrait for ViewportCallback {
    fn prepare(
        &self,
        _device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen_descriptor: &egui_wgpu::ScreenDescriptor,
        encoder: &mut wgpu::CommandEncoder,
        callback_resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        let Some(expected_vertex_bytes) = usize::try_from(self.draw_data.vertex_count)
            .ok()
            .and_then(|count| count.checked_mul(VERTEX_STRIDE as usize))
        else {
            return Vec::new();
        };
        if self.draw_data.vertex_count == 0
            || self.draw_data.vertex_bytes.len() != expected_vertex_bytes
            || expected_vertex_bytes > MAX_GPU_VIEWPORT_VERTEX_BYTES
        {
            return Vec::new();
        }
        let Some(resources) = callback_resources.get::<GpuViewportResources>() else {
            return Vec::new();
        };

        queue.write_buffer(
            &resources.mesh_vertex_buffer,
            0,
            &self.draw_data.vertex_bytes,
        );
        let mut uniform_bytes = Vec::with_capacity(UNIFORM_BYTES as usize);
        for column in self.draw_data.view_projection {
            for value in column {
                uniform_bytes.extend_from_slice(&value.to_le_bytes());
            }
        }
        queue.write_buffer(&resources.mesh_uniform_buffer, 0, &uniform_bytes);

        let mut render_pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("mechalab-viewport-depth-pass"),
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
        render_pass.set_pipeline(&resources.mesh_pipeline);
        render_pass.set_bind_group(0, &resources.mesh_uniform_bind_group, &[]);
        render_pass.set_vertex_buffer(
            0,
            resources
                .mesh_vertex_buffer
                .slice(0..expected_vertex_bytes as u64),
        );
        render_pass.draw(0..self.draw_data.vertex_count, 0..1);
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
    use naga::{
        front::wgsl,
        valid::{Capabilities, ValidationFlags, Validator},
    };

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
