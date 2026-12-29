// Pression et frottement en des points de surface, lus dans le fluide juste au-dessus de la paroi.
struct Probe { px: f32, py: f32, pz: f32, nx: f32, ny: f32, nz: f32 }
@group(0) @binding(0) var<uniform> lv: Level;
@group(0) @binding(1) var<storage, read> flags: array<u32>;
@group(0) @binding(2) var<storage, read> m: array<vec4<f32>>;
@group(0) @binding(3) var<storage, read> probes: array<Probe>;
@group(0) @binding(4) var<storage, read_write> out: array<vec4<f32>>;

// Interpolation qui ignore les cellules solides et celles situées derrière la paroi (paroi mince). w = poids total.
fn sample(p: vec3<f32>, origin: vec3<f32>, nrm: vec3<f32>) -> array<vec4<f32>, 2> {
    let g = p - vec3<f32>(0.5); let b = floor(g); let t = g - b;
    var s = vec4<f32>(0.0); var w = 0.0;
    for (var k = 0u; k < 8u; k++) {
        let o = vec3<f32>(vec3<u32>(k & 1u, (k >> 1u) & 1u, k >> 2u));
        let c = b + o;
        if (any(c < vec3<f32>(0.0)) || any(c >= vec3<f32>(lv.dims))) { continue; }
        let i = vec3<u32>(c); let id = i.x + lv.dims.x * (i.y + lv.dims.y * i.z);
        let ty = flags[id] & 7u;
        if (ty != BULK && ty != WALL) { continue; }
        if (dot(c + vec3<f32>(0.5) - origin, nrm) <= 0.05) { continue; }
        let f = mix(vec3<f32>(1.0) - t, t, o); let q = f.x * f.y * f.z;
        s += m[id] * q; w += q;
    }
    return array<vec4<f32>, 2>(s, vec4<f32>(w));
}
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) wg: vec3<u32>) {
    let i = gid.x + gid.y * wg.x * 64u;
    if (i >= arrayLength(&probes)) { return; }
    let pr = probes[i]; let nrm = vec3<f32>(pr.nx, pr.ny, pr.nz);
    let p = (vec3<f32>(pr.px, pr.py, pr.pz) - lv.origin) / lv.h;
    let u2 = dot(lv.u_in, lv.u_in);
    var r = vec4<f32>(0.0);
    for (var k = 0; k < 4; k++) {
        let s = sample(p + nrm * (0.8 + 0.6 * f32(k)), p, nrm);
        if (s[1].x > 0.25) { r = vec4<f32>(s[0].w / s[1].x * (2.0 / 3.0) / u2, 0.0, 0.0, 0.0); break; }
    }
    let far = sample(p + nrm * 2.0, p, nrm);
    if (far[1].x > 0.25) {
        var v = far[0].xyz / far[1].x; v -= nrm * dot(v, nrm);
        let speed = length(v);
        // Werner et Wengle : suffisant pour un vecteur de frottement d'affichage et de chargement
        let lam = 2.0 * lv.nu * speed / 2.0;
        let tur = 2.0 * pow(speed / 8.3 * pow(lv.nu / 2.0, 1.0 / 7.0), 1.75);
        if (speed > 1e-9) { r = vec4<f32>(r.x, v / speed * (max(lam, tur) / u2)); }
    }
    out[i] = r;
}
