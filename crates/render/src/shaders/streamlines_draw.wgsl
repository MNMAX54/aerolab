@group(2) @binding(2) var<storage, read> path: array<vec4<f32>>;

struct Tube {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) side: vec3<f32>,
    @location(2) across: f32,
    @location(3) speed: f32,
}
@vertex fn vs_main(@builtin(vertex_index) i: u32, @builtin(instance_index) line: u32) -> Tube {
    let k = i / 2u;
    let base = line * params.points;
    let here = path[base + k];
    let before = path[base + max(k, 1u) - 1u].xyz;
    let after = path[base + min(k + 1u, params.points - 1u)].xyz;
    let tangent = after - before;
    let v = to_eye(here.xyz);
    let normal = cross(tangent, v);
    let size = length(normal);
    let side = select(frame.right.xyz, normal / size, size > 1e-12);
    let across = select(-1.0, 1.0, (i & 1u) == 1u);
    // Pointe effilée au départ.
    let taper = smoothstep(0.0, 1.0, (f32(k) + 1.0) / 14.0);
    let radius = max(params.radius, params.min_pixels * metres_per_pixel(here.xyz)) * mix(0.35, 1.0, taper);
    let world = here.xyz + side * (across * radius);
    return Tube(frame.view_proj * vec4<f32>(world, 1.0), world, side, across, here.w);
}
@fragment fn fs_main(in: Tube) -> @location(0) vec4<f32> {
    let v = to_eye(in.world);
    let x = clamp(in.across, -1.0, 1.0);
    let n = normalize(normalize(in.side) * x + v * sqrt(max(1.0 - x * x, 0.0)));
    let lit = mix(0.45, 1.0, key_visibility_fast(in.world));
    let color = shade_data(speed_color(in.speed), n, v, lit, 1.0) * mix(0.55, 1.0, sqrt(max(1.0 - x * x, 0.0)));
    return vec4<f32>(color + vec3<f32>(0.10 * lit * pow(max(dot(n, normalize(KEY_DIR + v)), 0.0), 40.0)), 1.0);
}
