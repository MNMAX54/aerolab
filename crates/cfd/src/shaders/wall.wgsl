// Cellules voisines d'une paroi : rebond interpolé (Bouzidi) sur une paroi qui glisse à la vitesse donnée par la loi de paroi.
//
// La grille est trop grosse pour voir la couche limite. On lit la vitesse de l'écoulement à deux cellules au-dessus de la surface, la
// loi de Reichardt en déduit le frottement, et on cherche la vitesse de glissement pour laquelle l'air perd exactement cette impulsion
// (principe de la méthode iMEM d'Asmuth et al., 2021, étendu ici aux parois obliques). Cet équilibre est neutre : il conserve la
// vitesse de la cellule, bonne ou mauvaise. Derrière une marche de la grille, où l'air arrive de la rangée du dessus sans que la
// cellule le voie, on impose donc la vitesse d'amont ; sinon il s'y figerait, et une aile perdrait les deux tiers de sa portance.
struct Wall {
    cell: u32,
    // liens coupés par le sol (bit i = direction i), les autres le sont par l'objet
    ground: u32,
    // fraction de lien par direction, un octet chacune (0 = lien libre)
    q: array<u32, 7>,
    // 0 = objet, 1 = sol seul
    kind: u32,
    dist: f32,
    // distance à la paroi du point où la loi de paroi lit la vitesse (0 = pas assez de place)
    reach: f32,
    nx: f32, ny: f32, nz: f32,
    // direction depuis l'arête vive la plus proche (0 = aucune)
    edge: u32,
}
struct Acc { force: vec4<f32>, shear: vec4<f32> }
// wall_model : 0 = adhérence, 1 = loi de paroi, 2 = loi de paroi pour un corps ramassé
struct Run { body: vec3<f32>, wall_model: f32 }

@group(0) @binding(0) var<uniform> lv: Level;
@group(0) @binding(2) var<storage, read> fa: array<f32>;
@group(0) @binding(3) var<storage, read_write> fb: array<f32>;
@group(0) @binding(4) var<storage, read> ma: array<vec4<f32>>;
@group(0) @binding(5) var<storage, read_write> mb: array<vec4<f32>>;
@group(1) @binding(0) var<storage, read> walls: array<Wall>;
@group(1) @binding(1) var<storage, read_write> acc: array<Acc>;
var<immediate> run: Run;

// Loi de Reichardt u+(y+) et sa dérivée : valable de la sous-couche visqueuse à la zone logarithmique.
fn reichardt(y: f32) -> vec2<f32> {
    let a = exp(-y / 11.0); let b = exp(-y / 3.0);
    return vec2<f32>(
        log(1.0 + 0.41 * y) / 0.41 + 7.8 * (1.0 - a - y / 11.0 * b),
        1.0 / (1.0 + 0.41 * y) + 7.8 / 11.0 * (a - b + y / 3.0 * b));
}
fn friction_velocity(u: f32, y: f32) -> f32 {
    var ut = sqrt(u * lv.nu / y);
    if (y * ut / lv.nu > 11.8) { ut = pow(u / 8.3 * pow(lv.nu / y, 1.0 / 7.0), 0.875); }
    for (var k = 0; k < 4; k++) {
        let yp = y * ut / lv.nu;
        let r = reichardt(yp);
        ut = max(ut - (ut * r.x - u) / (r.x + yp * r.y), 0.1 * ut);
    }
    return ut;
}
// Vitesse interpolée au point `cell + r` (r en cellules, depuis le centre).
fn velocity_at(cell: vec3<f32>, r: vec3<f32>) -> vec3<f32> {
    let p = clamp(cell + r, vec3<f32>(0.0), vec3<f32>(lv.dims) - vec3<f32>(1.001));
    let b = vec3<u32>(p); let t = p - vec3<f32>(b); let s = vec3<f32>(1.0) - t;
    let sy = lv.dims.x; let sz = sy * lv.dims.y; let i = b.x + b.y * sy + b.z * sz;
    let c00 = ma[i].xyz * s.x + ma[i + 1u].xyz * t.x;
    let c10 = ma[i + sy].xyz * s.x + ma[i + sy + 1u].xyz * t.x;
    let c01 = ma[i + sz].xyz * s.x + ma[i + sz + 1u].xyz * t.x;
    let c11 = ma[i + sy + sz].xyz * s.x + ma[i + sy + sz + 1u].xyz * t.x;
    return (c00 * s.y + c10 * t.y) * s.z + (c01 * s.y + c11 * t.y) * t.z;
}

fn times(d: vec3<f32>, o: vec3<f32>, x: vec3<f32>) -> vec3<f32> {
    return d * x + vec3<f32>(o.x * x.y + o.y * x.z, o.x * x.x + o.z * x.z, o.y * x.x + o.z * x.y);
}
// Vitesse tangentielle x telle que la partie tangentielle de M x vaille b (M symétrique, b tangentiel). Le système est restreint au
// plan de la paroi (P M P + n nT) et régularisé, car une cellule de coin peut n'avoir qu'un seul lien coupé ; quelques raffinements
// effacent l'effet de cette régularisation, sinon bien plus grand que la contrainte de paroi elle-même.
fn solve(d: vec3<f32>, o: vec3<f32>, nn: vec3<f32>, b: vec3<f32>) -> vec3<f32> {
    let mn = times(d, o, nn);
    let k = dot(nn, mn) + 1.0;
    let a = d - 2.0 * nn * mn + k * nn * nn + vec3<f32>(0.01 * (d.x + d.y + d.z) + 1e-6);
    let xy = o.x - nn.x * mn.y - nn.y * mn.x + k * nn.x * nn.y;
    let xz = o.y - nn.x * mn.z - nn.z * mn.x + k * nn.x * nn.z;
    let yz = o.z - nn.y * mn.z - nn.z * mn.y + k * nn.y * nn.z;
    let cx = vec3<f32>(a.y * a.z - yz * yz, xz * yz - xy * a.z, xy * yz - xz * a.y);
    let cy = vec3<f32>(cx.y, a.x * a.z - xz * xz, xy * xz - a.x * yz);
    let cz = vec3<f32>(cx.z, cy.z, a.x * a.y - xy * xy);
    let inv = mat3x3<f32>(cx, cy, cz) * (1.0 / (a.x * cx.x + xy * cx.y + xz * cx.z));
    var x = vec3<f32>(0.0); var r = b;
    for (var i = 0; i < 4; i++) {
        var s = inv * r; s -= nn * dot(s, nn);
        x += s;
        let m = times(d, o, s);
        r -= m - nn * dot(m, nn);
    }
    return x;
}

// L'air qui longe la paroi vient-il d'une arête vive qu'il a quittée en s'écartant de la surface ? Il y a alors décollé, et la loi de
// paroi (couche limite attachée) ne vaut plus.
fn detached(cell: vec3<f32>, w: Wall, nrm: vec3<f32>, dist: f32, us: vec3<f32>, base: vec3<f32>) -> bool {
    if (w.edge == 0u) { return false; }
    let e = unpack4x8snorm(w.edge); // direction arête -> cellule, distance / 2,5 cellules
    if (dot(e.xyz, us) <= 0.0) { return false; }
    let v = velocity_at(cell, nrm * (1.0 - dist) - e.xyz * (2.5 * e.w + 0.5)) - base;
    return dot(v, nrm) > 0.25 * length(v);
}

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    if (gid.x >= lv.walls) { return; }
    let w = walls[gid.x]; let id = w.cell;
    let sy = lv.dims.x; let sz = lv.dims.x * lv.dims.y; let n = lv.n;
    let m0 = ma[id]; let r0 = 1.0 + m0.w; let nrm = vec3<f32>(w.nx, w.ny, w.nz);
    let cell = vec3<f32>(f32(id % sy), f32((id / sy) % lv.dims.y), f32(id / sz));
    let base = select(run.body, lv.ground, w.kind == 1u);

    // Loi de paroi au droit de la cellule : frottement visé, part de vitesse restant à la paroi, viscosité qui le transmet.
    let dist = max(w.dist, 0.02); let y = select(dist, w.reach, w.reach > 0.0);
    var us = m0.xyz;
    if (w.reach > 0.0) { us = velocity_at(cell, nrm * (y - dist)); }
    us -= base; us -= nrm * dot(us, nrm);
    let speed = length(us);
    var keep = 0.0; var nu_wall = lv.nu; var stress = vec3<f32>(0.0); var yplus = 0.0;
    if (speed > 1e-7) {
        let ut = friction_velocity(speed, y); let yp = y * ut / lv.nu; let law = reichardt(yp);
        stress = us / speed * (ut * ut * r0);
        yplus = dist * ut / lv.nu;
        // sans recul suffisant pour lire l'écoulement (fente, coin rentrant), la loi de paroi n'a pas de sens : adhérence
        if (run.wall_model > 0.0 && w.reach > 0.0 && !detached(cell, w, nrm, dist, us, base)) {
            keep = max(1.0 - yp * law.y / law.x, 0.0);
            nu_wall = lv.nu / law.y;
        }
    }

    // Rebond sur la paroi sans glissement, et bilans par rapport à la surface principale : impulsion et masse échangées, partie paire de
    // l'équilibre (pression, flux rho*u*u), aire vectorielle, matrice qui relie une vitesse de paroi à l'impulsion.
    var force = vec3<f32>(0.0); var mass = 0.0; var even = vec3<f32>(0.0); var area = vec3<f32>(0.0); var open = vec3<f32>(0.0);
    var md = vec3<f32>(0.0); var mo = vec3<f32>(0.0);
    let uu = 1.5 * dot(m0.xyz, m0.xyz);
    //%BOUNCE

    let shear = stress * max(-dot(area, nrm), 0.0);
    var slip = vec3<f32>(0.0);
    // sous-couche visqueuse vue par la grille : adhérence simple ; zone logarithmique : glissement
    let sliding = smoothstep(0.15, 0.4, keep);
    if (sliding > 0.0) {
        var d = force - even - shear; d -= nrm * dot(d, nrm);
        slip = solve(md, mo, nrm, d);
        slip *= min(1.0, 1.2 * speed / max(length(slip), 1e-9));
        // face bloquée du côté d'où vient l'air : la cellule est derrière une marche
        let along = us / speed; let side = area - nrm * dot(area, nrm);
        let behind = smoothstep(0.15, 0.5, -dot(side, along) / max(length(area), 1e-6));
        // un corps ramassé décolle de lui-même : lui rendre de la vitesse l'en empêcherait
        if (behind > 0.0 && run.wall_model < 1.5) {
            var up = velocity_at(cell, nrm * (1.2 - dist) - along) - base; up -= nrm * dot(up, nrm);
            slip = mix(slip, up, behind);
        }
        slip *= sliding;
    }
    // Échange d'impulsion en version invariante par changement de repère (Wen et al., 2014) : l'impulsion que l'air transporte à
    // travers les marches de la grille, à la vitesse de glissement, n'est pas un effort sur l'objet.
    force -= times(md, mo, slip);
    force -= (base + slip) * (mass + dot(open, slip));
    acc[gid.x].force += vec4<f32>(force, m0.w / 3.0);
    acc[gid.x].shear += vec4<f32>(shear, yplus);
    //%SLIP

    //%MOMENTS
    let om = 1.0 / tau_from_moments(0.5 + 3.0 * nu_wall, lv.smag2, ir, vec3<f32>(cxx, cyy, czz), vec3<f32>(cxy, cxz, cyz));
    //%RELAX
    //%STORE
    mb[id] = vec4<f32>(u, dr);
}
