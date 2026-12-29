// Remplit des cellules à l'équilibre : tout le niveau (`init`) ou la face de sortie (`outlet`, pression imposée, vitesse recopiée).
@group(0) @binding(0) var<uniform> lv: Level;
@group(0) @binding(1) var<storage, read_write> f: array<f32>;
@group(0) @binding(2) var<storage, read_write> m: array<vec4<f32>>;
@group(0) @binding(3) var<storage, read> flags: array<u32>;

fn put(id: u32, u: vec3<f32>) {
    let n = lv.n; let dr = 0.0; let ax = 0.0; let ay = 0.0; let az = 0.0; let pxy = 0.0; let pxz = 0.0; let pyz = 0.0;
    //%STORE
    m[id] = vec4<f32>(u, 0.0);
}
@compute @workgroup_size(8, 4, 4)
fn init(@builtin(global_invocation_id) q: vec3<u32>) {
    if (any(q >= lv.dims)) { return; }
    let id = q.x + lv.dims.x * (q.y + lv.dims.y * q.z);
    put(id, select(lv.u_in, vec3<f32>(0.0), (flags[id] & 7u) == SOLID));
}
@compute @workgroup_size(8, 8)
fn outlet(@builtin(global_invocation_id) q: vec3<u32>) {
    if (q.x >= lv.dims.y || q.y >= lv.dims.z) { return; }
    let id = lv.dims.x - 1u + lv.dims.x * (q.x + lv.dims.y * q.y);
    let u = m[id - 1u].xyz;
    put(id, vec3<f32>(max(u.x, 0.0), u.yz));
}
