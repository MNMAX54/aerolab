@group(2) @binding(1) var volume: texture_storage_3d<rgba16float, write>;

@compute @workgroup_size(4, 4, 4)
fn main(@builtin(global_invocation_id) id: vec3<u32>) {
    if (any(id >= textureDimensions(volume))) { return; }
    let p = vortex.origin.xyz + (vec3<f32>(id) + 0.5) * vortex.size.w;
    let h = max(flow_cell(p), 0.75 * vortex.size.w);
    let e = vec2<f32>(h, 0.0);
    let around = array<vec3<f32>, 6>(flow_at(p + e.xyy).xyz, flow_at(p - e.xyy).xyz, flow_at(p + e.yxy).xyz, flow_at(p - e.yxy).xyz,
        flow_at(p + e.yyx).xyz, flow_at(p - e.yyx).xyz);
    let here = flow_at(p).xyz;
    var slowest = dot(here, here);
    for (var i = 0; i < 6; i++) { slowest = min(slowest, dot(around[i], around[i])); }
    // Q = 1/2 (|rotation|^2 - |déformation|^2) = -1/2 trace(J J) en écoulement incompressible.
    let j = mat3x3<f32>(around[0] - around[1], around[2] - around[3], around[4] - around[5]) * (0.5 * vortex.level.z / h);
    let t = transpose(j);
    var q = -0.5 * (dot(t[0], j[0]) + dot(t[1], j[1]) + dot(t[2], j[2]));
    // Contre une paroi, les différences traversent le solide et n'ont pas de sens.
    if (slowest < 1e-6 || !is_finite(q)) { q = 0.0; }
    // Compression : l'interpolation reste lisse même quand Q s'étale sur plusieurs décades.
    let packed = sign(q) * log2(1.0 + abs(q));
    let speed = length(here);
    textureStore(volume, id, vec4<f32>(packed, select(0.0, speed, is_finite(speed)), 0.0, 0.0));
}
