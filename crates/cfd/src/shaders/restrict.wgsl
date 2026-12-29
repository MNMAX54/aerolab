// Retour grille fine -> grille grossière : moyenne des 8 enfants (filtre à l'échelle grossière) et déformation par différences.
@group(0) @binding(0) var<uniform> fine: Level;
@group(0) @binding(1) var<uniform> coarse: Level;
@group(0) @binding(2) var<storage, read> cells: array<vec2<u32>>;
@group(0) @binding(3) var<storage, read> mf: array<vec4<f32>>;
@group(0) @binding(4) var<storage, read_write> f: array<f32>;
@group(0) @binding(5) var<storage, read_write> m: array<vec4<f32>>;

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    if (gid.x >= arrayLength(&cells)) { return; }
    let id = cells[gid.x].x; let c = cells[gid.x].y; let n = coarse.n;
    let sy = fine.dims.x; let sz = fine.dims.x * fine.dims.y;
    let a = mf[c]; let b = mf[c + 1u]; let d = mf[c + sy]; let e = mf[c + sy + 1u];
    let a1 = mf[c + sz]; let b1 = mf[c + sz + 1u]; let d1 = mf[c + sz + sy]; let e1 = mf[c + sz + sy + 1u];
    let s = 0.125 * (a + b + d + e + a1 + b1 + d1 + e1);
    // gradients par cellule grossière (deux cellules fines)
    let gx = 0.5 * (b + e + b1 + e1 - a - d - a1 - d1).xyz;
    let gy = 0.5 * (d + e + d1 + e1 - a - b - a1 - b1).xyz;
    let gz = 0.5 * (a1 + b1 + d1 + e1 - a - b - d - e).xyz;
    let u = s.xyz; let dr = s.w; let lv_tau0 = coarse.tau0; let lv_smag2 = coarse.smag2;
    //%FROM_GRADIENT
    //%STORE
    m[id] = s;
}
