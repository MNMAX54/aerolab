// Couche d'interpolation d'une grille fine : développement de Taylor d'ordre 2 des champs de la grille grossière
// (19 points), dont on tire densité, vitesse et taux de déformation, puis les populations après collision.
struct Run { time: f32 }
@group(0) @binding(0) var<uniform> fine: Level;
@group(0) @binding(1) var<uniform> coarse: Level;
// cellule grossière parente, premier enfant fin, masque des enfants à remplir, 1 si la parente touche le sol
@group(0) @binding(2) var<storage, read> parents: array<vec4<u32>>;
@group(0) @binding(3) var<storage, read> m_old: array<vec4<f32>>;
@group(0) @binding(4) var<storage, read> m_new: array<vec4<f32>>;
@group(0) @binding(5) var<storage, read_write> f: array<f32>;
@group(0) @binding(6) var<storage, read_write> m: array<vec4<f32>>;
var<immediate> run: Run;

fn at(i: u32) -> vec4<f32> { return mix(m_old[i], m_new[i], run.time); }

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    if (gid.x >= arrayLength(&parents)) { return; }
    let p = parents[gid.x]; let c = p.x; let ground = p.w == 1u;
    let cy = coarse.dims.x; let cz = coarse.dims.x * coarse.dims.y;
    let v = at(c);
    let xp = at(c + 1u); let xm = at(c - 1u); let yp = at(c + cy); let ym = at(c - cy); let zp = at(c + cz);
    let xpzp = at(c + 1u + cz); let xmzp = at(c - 1u + cz); let ypzp = at(c + cy + cz); let ymzp = at(c - cy + cz);
    var zm = 2.0 * v - zp; var xpzm = 2.0 * xp - xpzp; var xmzm = 2.0 * xm - xmzp; var ypzm = 2.0 * yp - ypzp; var ymzm = 2.0 * ym - ymzp;
    if (!ground) { zm = at(c - cz); xpzm = at(c + 1u - cz); xmzm = at(c - 1u - cz); ypzm = at(c + cy - cz); ymzm = at(c - cy - cz); }
    let dx = 0.5 * (xp - xm); let dy = 0.5 * (yp - ym); let dz = 0.5 * (zp - zm);
    let dxx = xp - 2.0 * v + xm; let dyy = yp - 2.0 * v + ym; let dzz = zp - 2.0 * v + zm;
    let dxy = 0.25 * (at(c + 1u + cy) - at(c + 1u - cy) - at(c - 1u + cy) + at(c - 1u - cy));
    let dxz = 0.25 * (xpzp - xpzm - xmzp + xmzm); let dyz = 0.25 * (ypzp - ypzm - ymzp + ymzm);
    let n = fine.n;
    for (var k = 0u; k < 8u; k++) {
        if (((p.z >> k) & 1u) == 0u) { continue; }
        let b = vec3<u32>(k & 1u, (k >> 1u) & 1u, k >> 2u);
        let e = vec3<f32>(b) * 0.5 - 0.25;
        let s = v + e.x * dx + e.y * dy + e.z * dz + 0.5 * (e.x * e.x * dxx + e.y * e.y * dyy + e.z * e.z * dzz)
            + e.x * e.y * dxy + e.x * e.z * dxz + e.y * e.z * dyz;
        // gradients par cellule fine
        let gx = 0.5 * (dx + e.x * dxx + e.y * dxy + e.z * dxz).xyz;
        let gy = 0.5 * (dy + e.y * dyy + e.x * dxy + e.z * dyz).xyz;
        let gz = 0.5 * (dz + e.z * dzz + e.x * dxz + e.y * dyz).xyz;
        let id = p.y + b.x + fine.dims.x * (b.y + fine.dims.y * b.z);
        let u = s.xyz; let dr = s.w; let lv_tau0 = fine.tau0; let lv_smag2 = fine.smag2;
        //%FROM_GRADIENT
        //%STORE
        m[id] = s;
    }
}
