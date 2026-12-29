// Occultation ambiante de l'objet par lui-même : une carte de profondeur par direction du ciel, cumulée sur les sommets.

struct Direction {
    // repère objet -> carte : uv en xy, profondeur en z
    projection: mat4x4<f32>,
    // vers la lumière ; w = décalage le long de la normale, m
    toward: vec4<f32>,
    // nombre de sommets
    count: vec4<u32>,
}
@group(0) @binding(0) var<uniform> direction: Direction;
@group(0) @binding(1) var<storage, read> points: array<f32>;
@group(0) @binding(2) var<storage, read> corners: array<vec2<u32>>;
@group(0) @binding(3) var<storage, read_write> sky: array<vec4<f32>>;
@group(0) @binding(4) var depth_map: texture_depth_2d;

fn unpacked(n: u32) -> vec3<f32> {
    let e = unpack2x16snorm(n);
    let z = 1.0 - abs(e.x) - abs(e.y);
    let t = max(-z, 0.0);
    return normalize(vec3<f32>(e - select(vec2<f32>(-t), vec2<f32>(t), e >= vec2<f32>(0.0)), z));
}

@compute @workgroup_size(256)
fn main(@builtin(workgroup_id) group: vec3<u32>, @builtin(num_workgroups) groups: vec3<u32>, @builtin(local_invocation_index) local: u32) {
    let i = (group.y * groups.x + group.x) * 256u + local;
    if (i >= direction.count.x) { return; }
    let corner = corners[i];
    let n = unpacked(corner.y);
    let facing = dot(n, direction.toward.xyz);
    let p = vec3<f32>(points[3u * corner.x], points[3u * corner.x + 1u], points[3u * corner.x + 2u]);
    let q = (direction.projection * vec4<f32>(p + n * (sign(facing) * direction.toward.w), 1.0)).xyz;
    let size = vec2<f32>(textureDimensions(depth_map));
    let open = select(0.0, abs(facing), q.z <= textureLoad(depth_map, vec2<i32>(q.xy * size), 0));
    sky[i] += select(vec4<f32>(0.0, 0.0, open, -facing), vec4<f32>(open, facing, 0.0, 0.0), facing > 0.0);
}
