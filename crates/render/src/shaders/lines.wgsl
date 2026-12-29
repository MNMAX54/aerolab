// Segments fins : arêtes de la veine, sens du vent, cadre des coupes.

struct Segment { a: vec4<f32>, b: vec4<f32>, color: vec4<f32> }
@group(2) @binding(0) var<storage, read> segments: array<Segment>;

struct Line {
    @builtin(position) clip: vec4<f32>,
    @location(0) across: f32,
    @location(1) world: vec3<f32>,
    @location(2) @interpolate(flat) color: vec4<f32>,
    @location(3) @interpolate(flat) width: f32,
}
@vertex fn vs_main(@builtin(vertex_index) i: u32, @builtin(instance_index) k: u32) -> Line {
    let s = segments[k];
    let corner = quad_corner(i);
    let mark = stroke(s.a.xyz, s.b.xyz, corner, s.a.w);
    return Line(mark.clip, mark.across, select(s.a.xyz, s.b.xyz, (corner & 1u) == 1u), s.color, s.a.w);
}
@fragment fn fs_main(in: Line) -> @location(0) vec4<f32> {
    let alpha = in.color.a * stroke_coverage(in.across, in.width) * above_platform(in.world - vec3<f32>(0.0, 0.0, -1e-4 * frame.platform.x));
    return vec4<f32>(in.color.rgb * alpha, alpha);
}
