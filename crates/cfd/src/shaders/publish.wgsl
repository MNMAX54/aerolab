// Publie un niveau vers sa texture d'affichage : (u/V, Cp). Les cellules solides reprennent la pression de leurs voisines
// fluides pour que l'interpolation près de la surface ne montre pas de liseré.
@group(0) @binding(0) var<uniform> lv: Level;
@group(0) @binding(1) var<storage, read> flags: array<u32>;
@group(0) @binding(2) var<storage, read> m: array<vec4<f32>>;
@group(0) @binding(3) var out: texture_storage_3d<rgba16float, write>;

@compute @workgroup_size(8, 4, 4)
fn main(@builtin(global_invocation_id) q: vec3<u32>) {
    if (any(q >= lv.dims)) { return; }
    let sy = lv.dims.x; let sz = lv.dims.x * lv.dims.y; let id = q.x + sy * q.y + sz * q.z;
    let u2 = dot(lv.u_in, lv.u_in);
    var v = m[id];
    if ((flags[id] & 7u) == SOLID) {
        var s = 0.0; var c = 0.0;
        for (var a = 0u; a < 3u; a++) {
            let st = array<u32, 3>(1u, sy, sz)[a];
            if (q[a] > 0u && (flags[id - st] & 7u) != SOLID) { s += m[id - st].w; c += 1.0; }
            if (q[a] + 1u < lv.dims[a] && (flags[id + st] & 7u) != SOLID) { s += m[id + st].w; c += 1.0; }
        }
        v = vec4<f32>(0.0, 0.0, 0.0, s / max(c, 1.0));
    }
    textureStore(out, q, vec4<f32>(v.xyz / sqrt(u2), v.w * (2.0 / 3.0) / u2));
}
