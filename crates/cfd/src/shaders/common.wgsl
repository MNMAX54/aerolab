// Paramètres d'un niveau de grille, en unités de réseau (cellule = 1, pas de temps = 1, masse volumique au repos = 1).
struct Level {
    dims: vec3<u32>, n: u32,
    u_in: vec3<f32>, tau0: f32,
    ground: vec3<f32>, nu: f32,
    // carré de la constante de Smagorinsky ; surcroît de temps de relaxation dans l'éponge ; nombre de cellules de paroi (objet, total)
    smag2: f32, sponge: f32, body_walls: u32, walls: u32,
    // passage monde -> grille
    origin: vec3<f32>, h: f32,
}
const BULK = 0u; const WALL = 1u; const SOLID = 2u; const GHOST = 3u; const COVERED = 4u; const HIDDEN = 5u; const OUTER = 6u;

// Temps de relaxation total (moléculaire + sous-maille) à partir de la norme du tenseur hors équilibre.
fn tau_from_moments(tau0: f32, smag2: f32, ir: f32, d: vec3<f32>, o: vec3<f32>) -> f32 {
    if (smag2 == 0.0) { return tau0; }
    let e = d - vec3<f32>((d.x + d.y + d.z) / 3.0);
    let q = 2.1213203 * ir * sqrt(dot(e, e) + 2.0 * dot(o, o));
    return 0.5 * (tau0 + sqrt(tau0 * tau0 + 12.0 * smag2 * q));
}

// Garde-fou : au-delà de 0,3 (quatre fois le vent) le réseau n'est plus stable. Un écoulement réel n'y arrive pas ; une cellule prise
// dans une fente plus étroite qu'elle, si, et elle ferait diverger tout le calcul.
fn bounded(u: vec3<f32>) -> vec3<f32> { return u * min(1.0, 0.3 / max(length(u), 1e-6)); }
