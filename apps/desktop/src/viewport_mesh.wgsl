struct ViewUniforms {
    view_projection: mat4x4<f32>,
    model: mat4x4<f32>,
    normal_matrix: mat4x4<f32>,
    appearance_override: vec4<f32>,
    flags: vec4<f32>,
};

@group(0) @binding(0)
var<uniform> uniforms: ViewUniforms;

struct VertexInput {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color_srgba: vec4<f32>,
};

struct VertexOutput {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) normal_world: vec3<f32>,
    @location(1) color_srgba: vec4<f32>,
};

fn srgb_channel_to_linear(value: f32) -> f32 {
    if value <= 0.04045 {
        return value / 12.92;
    }
    return pow((value + 0.055) / 1.055, 2.4);
}

@vertex
fn vs_main(input: VertexInput) -> VertexOutput {
    var output: VertexOutput;
    let world_position = uniforms.model * vec4<f32>(input.position, 1.0);
    output.clip_position = uniforms.view_projection * world_position;
    output.normal_world = normalize(
        (uniforms.normal_matrix * vec4<f32>(input.normal, 0.0)).xyz
    );
    if uniforms.flags.x > 0.5 {
        output.color_srgba = uniforms.appearance_override;
    } else {
        output.color_srgba = input.color_srgba;
    }
    return output;
}

@fragment
fn fs_main(input: VertexOutput) -> @location(0) vec4<f32> {
    let light_direction = normalize(vec3<f32>(0.35, -0.45, 0.82));
    let diffuse = abs(dot(normalize(input.normal_world), light_direction));
    let shade = 0.34 + diffuse * 0.66;

    var srgb = clamp(input.color_srgba.rgb * shade, vec3<f32>(0.0), vec3<f32>(1.0));
    if uniforms.flags.y > 0.5 {
        srgb = clamp(srgb * 0.72 + vec3<f32>(0.28), vec3<f32>(0.0), vec3<f32>(1.0));
    }

    return vec4<f32>(
        srgb_channel_to_linear(srgb.r),
        srgb_channel_to_linear(srgb.g),
        srgb_channel_to_linear(srgb.b),
        input.color_srgba.a
    );
}
@fragment
fn fs_outline(input: VertexOutput) -> @location(0) vec4<f32> {
    // The outline pass runs before opaque faces. Face fills hide internal and
    // rear edges; only projected silhouette/open boundaries remain visible.
    if uniforms.flags.y > 0.5 {
        return vec4<f32>(0.95, 0.46, 0.12, 0.92);
    }
    return vec4<f32>(0.025, 0.035, 0.05, 0.88);
}

@fragment
fn fs_pick() -> @location(0) u32 {
    // Zero is reserved for the cleared background. The CPU maps IDs 1..N
    // back to stable component UUIDs for this specific draw submission.
    return u32(uniforms.flags.z);
}
