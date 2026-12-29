@group(0) @binding(0) var<uniform> lv: Level;
@group(0) @binding(1) var<storage, read> flags: array<u32>;
@group(0) @binding(2) var<storage, read> fa: array<f32>;
@group(0) @binding(3) var<storage, read_write> fb: array<f32>;
@group(0) @binding(5) var<storage, read_write> mb: array<vec4<f32>>;

// première couche de la tranche à traiter
var<immediate> first: u32;

@compute @workgroup_size(8, 4, 4)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    let q = gid + vec3<u32>(0u, 0u, first);
    if (any(q >= lv.dims)) { return; }
    let sy = lv.dims.x; let sz = lv.dims.x * lv.dims.y; let n = lv.n;
    let id = q.x + sy * q.y + sz * q.z;
    let flag = flags[id];
    if ((flag & 7u) != BULK) { return; }
    //%PULL
    //%MOMENTS
    let tau0 = lv.tau0 + lv.sponge * f32((flag >> 8u) & 255u) / 255.0;
    let om = 1.0 / tau_from_moments(tau0, lv.smag2, ir, vec3<f32>(cxx, cyy, czz), vec3<f32>(cxy, cxz, cyz));
    //%RELAX
    //%STORE
    mb[id] = vec4<f32>(u, dr);
}
