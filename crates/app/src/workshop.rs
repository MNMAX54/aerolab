//! Banc d'essai d'une pièce : appui, poussée, torsion, chute, bascule, chaleur, soleil et contrôle avant impression 3D.

use crate::cli::Options;
use crate::diagnostic::{Diagnosis, Finding, Level};
use crate::engine::{Model, StructSettings, load_model, solve_reinforced, upright};
use crate::format as f;
use crate::placement::Pose;
use crate::report::{Figure, Report};
use aero_cfd::Gpu;
use aero_fem::{FemInput, Fill, FixedRegion, LoadCase, Material, PointForce, Supports};
use aero_geom::{Bvh, Progress, TriMesh, mass_properties};
use aero_render::{Camera, Renderer, SurfaceColor, ViewSettings};
use anyhow::{Context, Result, ensure};
use glam::{DVec2, DVec3, Vec3};
use std::sync::Arc;

const G: f64 = 9.806_65;
/// Plateau de référence (Bambu Lab P1/X1/P2), mm
const BED: f64 = 256.0;

/// Tenue à la chaleur : température où la matière perd sa rigidité (°C) et dilatation (1/K). Ordres de grandeur de fiches techniques.
fn thermal(m: &Material) -> (f64, f64) {
    let table = [
        ("LW-PLA", 50.0, 68e-6),
        ("LW-ASA", 90.0, 95e-6),
        ("PLA", 55.0, 68e-6),
        ("PETG", 68.0, 60e-6),
        ("ABS", 88.0, 90e-6),
        ("Nylon", 95.0, 100e-6),
        ("Résine", 55.0, 80e-6),
        ("Aluminium", 200.0, 23.6e-6),
        ("Acier", 400.0, 12e-6),
        ("Titane", 400.0, 8.6e-6),
        ("Carbone", 100.0, 2e-6),
        ("carbone", 100.0, 1e-6),
        ("verre", 100.0, 12e-6),
        ("Balsa", 100.0, 6e-6),
        ("Contreplaqué", 90.0, 8e-6),
        ("EPP", 90.0, 80e-6),
    ];
    table.iter().find(|t| m.name.contains(t.0)).map_or((80.0, 50e-6), |t| (t.1, t.2))
}

/// Part de la résistance gardée à `t` °C : baisse lente, puis effondrement au ramollissement.
fn retention(t: f64, limit: f64) -> f64 {
    let slow = 1.0 - 0.5 * ((t - 23.0) / (limit - 23.0)).clamp(0.0, 1.0);
    slow * (1.0 - ((t - limit) / 8.0).clamp(0.0, 0.95))
}

/// Température d'une face au soleil : rayonnement absorbé = convection (petit vent) + rayonnement + un quart perdu par l'arrière.
fn in_the_sun(air: f64, absorbed: f64) -> f64 {
    let sun = 0.75 * 900.0 * absorbed;
    let loss = |t: f64| 12.0 * (t - air) + 0.9 * 5.67e-8 * ((t + 273.15).powi(4) - (air + 273.15).powi(4));
    let (mut lo, mut hi) = (air, air + 100.0);
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        if loss(mid) < sun { lo = mid } else { hi = mid }
    }
    lo
}

/// Taux de rupture d'un état de contrainte (1 = casse) et s'il s'agit d'un décollement entre couches.
fn failure(s: [f64; 6], layers: usize, m: &Material, weak: f64) -> (f64, bool) {
    let [xx, yy, zz, xy, yz, zx] = s;
    let mises = (0.5 * ((xx - yy).powi(2) + (yy - zz).powi(2) + (zz - xx).powi(2)) + 3.0 * (xy * xy + yz * yz + zx * zx)).sqrt();
    let bulk = mises / m.ultimate_strength;
    let (pull, shear) = match layers {
        0 => (xx, xy.hypot(zx)),
        1 => (yy, xy.hypot(yz)),
        _ => (zz, yz.hypot(zx)),
    };
    let split = (pull.max(0.0) / weak).max(shear / (0.75 * weak)) / m.ultimate_strength;
    (bulk.max(split), split > bulk)
}

pub struct Trial {
    pub name: &'static str,
    /// Effort appliqué, N (ou N·m pour la torsion)
    pub load: f64,
    pub unit: &'static str,
    /// Effort qui casse la pièce
    pub breaks_at: f64,
    /// Déplacement sous l'effort appliqué, m
    pub give: f64,
    pub place: String,
    pub between_layers: bool,
    /// Taux de rupture par sommet, pour l'image
    pub ratio: Vec<f32>,
    pub displacement: Vec<[f32; 3]>,
}

impl Trial {
    /// Effort de rupture, lisible
    pub fn limit(&self) -> String {
        shown(self.breaks_at, self.unit)
    }
    /// Amplification du dessin pour une pièce de taille `size` (m).
    pub fn amplify(&self, size: f32) -> f32 {
        (0.06 * size / (self.give as f32).max(1e-9)).min(1e4)
    }
}

fn shown(v: f64, unit: &str) -> String {
    if v > 1e5 { format!("plus de {}", f::unit("100 000".to_string(), unit)) } else { f::unit(f::sig(v, 2), unit) }
}

/// Réglages du banc.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    /// Effort appliqué, N
    pub force: f64,
    /// Axe d'empilement des couches (0 = x, 1 = y, 2 = z)
    pub layers: usize,
    /// Pièce sombre, claire, ou entre les deux
    pub dark: Option<bool>,
    /// Éléments sur la plus grande dimension
    pub resolution: u32,
}

impl Default for Settings {
    fn default() -> Self {
        Self { force: 100.0, layers: 2, dark: None, resolution: 110 }
    }
}

pub struct Bench {
    pub trials: Vec<Trial>,
    pub diagnosis: Diagnosis,
    pub sections: Vec<(&'static str, Vec<(String, String)>)>,
    pub mass: f64,
    pub size: DVec3,
    pub warnings: Vec<String>,
}

/// Enveloppe convexe d'un nuage de points du plan, sens direct.
fn hull(mut p: Vec<DVec2>) -> Vec<DVec2> {
    p.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    let half = |points: &mut dyn Iterator<Item = &DVec2>| {
        let mut h: Vec<DVec2> = Vec::new();
        for &q in points {
            while h.len() > 1 && (h[h.len() - 1] - h[h.len() - 2]).perp_dot(q - h[h.len() - 1]) <= 0.0 {
                h.pop();
            }
            h.push(q);
        }
        h.pop();
        h
    };
    let mut out = half(&mut p.iter());
    out.extend(half(&mut p.iter().rev()));
    out
}

fn place(p: DVec3, lo: DVec3, hi: DVec3) -> String {
    let (s, q) = (hi - lo, p - lo);
    let side = |v: f64, size: f64, a: &str, b: &str| match v / size.max(1e-12) {
        r if r < 0.33 => a.to_string(),
        r if r > 0.67 => b.to_string(),
        _ => "au milieu".into(),
    };
    format!(
        "à {} de hauteur, {} en X, {} en Y (x {}, y {})",
        f::length(q.z),
        side(q.x, s.x, "côté bas", "côté haut"),
        side(q.y, s.y, "côté bas", "côté haut"),
        f::length(q.x),
        f::length(q.y)
    )
}

/// Finesse demandée, réduite pour une pièce massive : un cube à 110 éléments par côté dépasserait la mémoire du calcul.
fn fitting(wanted: u32, mesh: &TriMesh, fill: &Fill) -> u32 {
    /// Sous la limite du calcul (700 000 éléments), avec de la marge.
    const TARGET: f64 = 600_000.0;
    if matches!(fill, Fill::Shell { infill, .. } if *infill <= 0.0) {
        return wanted; // vide à l'intérieur : seule la peau compte
    }
    let (volume, area) = (mass_properties(mesh).volume.abs(), mesh.surface_area());
    let longest = f64::from(mesh.aabb().size().max_element());
    let count = |n: u32| {
        let h = longest / f64::from(n);
        volume / h.powi(3) + 0.5 * area / h.powi(2)
    };
    (20..=wanted).rev().find(|&n| count(n) <= TARGET).unwrap_or(wanted.min(20))
}

/// Fait tous les essais sur l'objet droit, posé sur sa base.
pub fn bench(model: &Model, pose: &Pose, settings: &StructSettings, o: &Settings, progress: &Progress) -> Result<Bench> {
    let material = settings.material.clone();
    let mut pose = upright(model, pose).0;
    pose.set_height(&model.source, 0.0);
    let (_, lo, hi) = upright(model, &pose);
    let size = hi - lo;
    let world = |m: &TriMesh| m.transformed(&pose.matrix());
    let (source, display) = (Arc::new(world(&model.source)), world(&model.display));
    let bvh = Bvh::build(source.clone());
    let weak = material.layer_strength();
    let layers = o.layers;

    // surface du dessus : là où l'on appuie, tire, pousse et tord
    let faces: Vec<(Vec3, Vec3)> = (0..display.triangles.len())
        .map(|t| {
            let [a, b, c] = display.triangle(t);
            ((a + b + c) / 3.0, display.area_vector(t))
        })
        .collect();
    let top = |depth: f64| {
        faces.iter().filter(move |(p, a)| f64::from(p.z) > hi.z - depth && a.z > 0.5 * a.length()).collect::<Vec<_>>()
    };
    let mut contact = top(0.02 * size.z);
    if contact.is_empty() {
        contact = top(0.15 * size.z);
    }
    ensure!(!contact.is_empty(), "Aucune face tournée vers le haut : tourne la pièce avec --tourner.");
    let area: f32 = contact.iter().map(|(_, a)| a.length()).sum();
    let middle = contact.iter().map(|(p, a)| *p * a.length()).sum::<Vec3>() / area;
    let spread = |force: &dyn Fn(Vec3) -> Vec3| {
        contact.iter().map(|(p, a)| PointForce { position: *p, force: force(*p) * (a.length() / area) }).collect::<Vec<_>>()
    };
    let push = o.force as f32;
    let torque = f64::from(push) * 0.25 * size.x.max(size.y);
    let arm2: f32 = contact.iter().map(|(p, a)| (*p - middle).truncate().length_squared() * a.length()).sum::<f32>() / area;
    let twist = torque as f32 / arm2.max(1e-12);
    let case = |name: &str, forces| LoadCase { name: name.into(), forces, body_acceleration: DVec3::ZERO };
    let cases = vec![
        case("appui", spread(&|_| Vec3::NEG_Z * push)),
        case("x", spread(&|_| Vec3::X * push)),
        case("y", spread(&|_| Vec3::Y * push)),
        case("torsion", spread(&|p| Vec3::Z.cross((p - middle).truncate().extend(0.0)) * twist)),
    ];
    let fill = if settings.shell { Fill::Shell { thickness: settings.thickness, infill: settings.infill } } else { Fill::Solid };
    let base = FixedRegion::Below { z: (0.02 * size.z) as f32 };
    let input = FemInput {
        bvh: &bvh,
        material: material.clone(),
        fill,
        infill_exponent: 2.0,
        supports: Supports::Fixed(vec![base]),
        cases,
        resolution: fitting(o.resolution, &source, &fill),
        samples: &display.positions,
    };
    let fem = solve_reinforced(&input, &settings.inserts, &pose, progress).context("Le calcul de résistance n'a pas abouti")?;

    // le calcul est linéaire : un essai se lit dans les deux sens, et la rupture s'obtient par proportion
    let trial = |name, index: usize, sign: f64, load: f64, unit| {
        let c = &fem.cases[index];
        let rate = |s: &[f32; 6]| failure(s.map(|v| f64::from(v) * sign), layers, &material, weak);
        let ratio: Vec<f32> = c.stress.iter().map(|s| rate(s).0 as f32).collect();
        let worst = (0..ratio.len()).filter(|&i| !fem.singular[i]).max_by(|&a, &b| ratio[a].total_cmp(&ratio[b])).unwrap_or(0);
        let give = c.displacement.iter().map(|d| Vec3::from_array(*d).length()).fold(0.0, f32::max);
        Trial {
            name,
            load,
            unit,
            breaks_at: load / f64::from(ratio[worst]).max(1e-12),
            give: f64::from(give),
            place: place(display.positions[worst].as_dvec3(), lo, hi),
            between_layers: rate(&c.stress[worst]).1,
            ratio,
            displacement: c.displacement.iter().map(|d| d.map(|v| v * sign as f32)).collect(),
        }
    };
    let f0 = f64::from(push);
    let weakest = |a: Trial, b: Trial| if a.breaks_at < b.breaks_at { a } else { b };
    let trials = vec![
        trial("Appui sur le dessus", 0, 1.0, f0, "N"),
        trial("Arrachement vers le haut", 0, -1.0, f0, "N"),
        weakest(
            trial("Poussée en haut, dans la longueur", 1, 1.0, f0, "N"),
            trial("Poussée en haut, dans la longueur", 1, -1.0, f0, "N"),
        ),
        weakest(
            trial("Poussée en haut, dans la largeur", 2, 1.0, f0, "N"),
            trial("Poussée en haut, dans la largeur", 2, -1.0, f0, "N"),
        ),
        weakest(trial("Torsion", 3, 1.0, torque, "N·m"), trial("Torsion", 3, -1.0, torque, "N·m")),
    ];

    let mut d = Diagnosis::default();
    let mut find = |level, text: String, idea: Option<String>| d.findings.push(Finding { level, text, idea });
    let weight = fem.mass * G;

    // --- équilibre et bascule
    let com = fem.center_of_mass;
    let feet: Vec<DVec2> =
        source.positions.iter().filter(|p| f64::from(p.z) < 0.005 * size.z + 2e-5).map(|p| p.as_dvec3().truncate()).collect();
    let feet = hull(feet);
    let edge = |i: usize| (feet[i], feet[(i + 1) % feet.len()]);
    let mut balance = vec![(
        "Centre de gravité".to_string(),
        format!("x {}, y {}, à {} de hauteur", f::length(com.x - lo.x), f::length(com.y - lo.y), f::length(com.z)),
    )];
    if feet.len() > 2 {
        let distance = |i: usize| {
            let (a, b) = edge(i);
            (b - a).normalize_or_zero().perp_dot(com.truncate() - a)
        };
        let side = (0..feet.len()).min_by(|&a, &b| distance(a).total_cmp(&distance(b))).unwrap_or(0);
        let (gap, (a, b)) = (distance(side), edge(side));
        let out = -(b - a).normalize_or_zero().perp();
        let heading = match (out.x.abs() > out.y.abs(), out.x > 0.0, out.y > 0.0) {
            (true, true, _) => "+X",
            (true, false, _) => "-X",
            (_, _, true) => "+Y",
            _ => "-Y",
        };
        let angle = gap.atan2(com.z).to_degrees();
        let tip = (weight * gap / size.z).max(0.0);
        balance.push((
            "Point de bascule".into(),
            format!("penche de {} vers {heading} et elle tombe", f::unit(f::num(angle, 1), "°")),
        ));
        balance.push(("Poussée qui la renverse, en haut".into(), shown(tip, "N")));
        match angle {
            a if a <= 0.0 => find(
                Level::Fault,
                format!("Posée comme ça, elle tombe toute seule vers {heading}."),
                Some(format!("Élargis la base de {} vers {heading}, ou alourdis le bas.", f::length(-gap + 0.2 * com.z))),
            ),
            a if a < 12.0 => find(
                Level::Watch,
                format!("Elle bascule facilement : {} d'inclinaison vers {heading} suffisent.", f::unit(f::num(a, 0), "°")),
                Some(format!(
                    "Élargis la base de {} vers {heading} pour tenir jusqu'à 20°.",
                    f::length((com.z * 20f64.to_radians().tan() - gap).max(0.0))
                )),
            ),
            a => find(
                Level::Good,
                format!("Stable posée : il faut la pencher de {} pour qu'elle tombe.", f::unit(f::num(a, 0), "°")),
                None,
            ),
        }
    }

    // --- résistance
    let mut strength = Vec::new();
    for t in &trials {
        let how = if t.between_layers { "les couches se décollent" } else { "la matière cède" };
        strength.push((
            t.name.to_string(),
            format!(
                "casse vers {}, {} : {how} ; bouge de {} sous {}",
                shown(t.breaks_at, t.unit),
                t.place,
                f::length(t.give),
                shown(t.load, t.unit)
            ),
        ));
    }
    let asked = |t: &&Trial| t.breaks_at / t.load;
    let first = trials.iter().min_by(|a, b| asked(a).total_cmp(&asked(b))).context("aucun essai")?;
    let rib = format!(
        "Épaissis cet endroit, ajoute un congé d'au moins {} dans l'angle ou une nervure.",
        f::length((0.05 * size.min_element()).max(1e-3))
    );
    let axes = ["X", "Y", "Z"];
    let idea = if first.between_layers {
        format!("{rib} Ou imprime la pièce couchée : ici l'effort tire sur les couches (empilées selon {}).", axes[layers])
    } else {
        rib
    };
    let force = shown(first.load, first.unit);
    match asked(&first) {
        r if r < 1.0 => find(
            Level::Fault,
            format!("Elle casse avant {force} en « {} », {}.", first.name.to_lowercase(), first.place),
            Some(idea),
        ),
        r if r < 2.0 => find(
            Level::Watch,
            format!(
                "Peu de marge à {force} en « {} » : rupture vers {}, {}.",
                first.name.to_lowercase(),
                shown(first.breaks_at, first.unit),
                first.place
            ),
            Some(idea),
        ),
        r => find(
            Level::Good,
            format!(
                "Elle tient {force} dans tous les sens, avec une marge de {} au moins (point faible : {}, {}).",
                f::sig(r, 2),
                first.name.to_lowercase(),
                first.place
            ),
            (r > 20.0).then(|| "Tu peux l'alléger : moins de remplissage ou parois plus fines.".into()),
        ),
    }
    // chute : l'énergie se transforme en écrasement, à la raideur mesurée pendant l'appui
    let press = &trials[0];
    let stiffness = press.load / press.give.max(1e-12);
    let drop = press.breaks_at.powi(2) / (2.0 * stiffness * weight);
    strength.push((
        "Chute sur le dessus".into(),
        if drop > 5.0 {
            "tient plus de 5 m (choc à plat)".into()
        } else {
            format!("casse au-delà de {} environ (choc à plat ; sur un coin, compte trois fois moins)", f::length(drop))
        },
    ));

    // --- chaleur
    let (limit, expansion) = thermal(&material);
    let absorbed = match o.dark {
        Some(true) => 0.95,
        Some(false) => 0.3,
        None => 0.6,
    };
    let shade = ["couleur moyenne", "pièce claire", "pièce noire"][match o.dark {
        None => 0,
        Some(false) => 1,
        Some(true) => 2,
    }];
    let places = [
        ("À l'ombre, 25 °C".to_string(), 25.0),
        (format!("Plein soleil d'été, {shade}"), in_the_sun(32.0, absorbed)),
        (format!("Voiture fermée au soleil, {shade}"), in_the_sun(60.0, 0.6 * absorbed)),
    ];
    let mut heat = vec![("Ramollit vers".to_string(), f::unit(f::num(limit, 0), "°C"))];
    for (name, t) in &places {
        let keep = retention(*t, limit);
        let state = if *t > limit {
            "elle ramollit et se déforme".into()
        } else {
            format!(
                "garde {} % de sa résistance, casse vers {}",
                f::num(100.0 * keep, 0),
                shown(first.breaks_at * keep, first.unit)
            )
        };
        heat.push((name.clone(), format!("{} : {state}", f::unit(f::num(*t, 0), "°C"))));
    }
    let grow = expansion * size.max_element() * (places[1].1 - 23.0);
    heat.push(("Dilatation au soleil".into(), format!("{} sur la plus grande longueur", f::length(grow))));
    heat.push((
        "Si elle est bloquée entre deux appuis".into(),
        format!("contrainte de {}", f::si(material.young * expansion * (places[1].1 - 23.0), "Pa")),
    ));
    let tougher = if limit < 60.0 { "PETG, ABS ou ASA" } else { "ABS, ASA ou nylon" };
    let better =
        format!("Passe à une matière qui tient mieux la chaleur ({tougher}), choisis une couleur claire ou mets-la à l'ombre.");
    match (places[1].1 > limit, places[2].1 > limit) {
        (true, _) => find(
            Level::Fault,
            format!("Au soleil, elle monte à {} et ramollit.", f::unit(f::num(places[1].1, 0), "°C")),
            Some(better),
        ),
        (_, true) => find(
            Level::Watch,
            format!("Elle tient dehors au soleil, mais pas dans une voiture fermée ({}).", f::unit(f::num(places[2].1, 0), "°C")),
            Some(better),
        ),
        _ => find(Level::Good, "Elle supporte le soleil et une voiture fermée en été.".into(), None),
    }

    // --- impression
    let total: f64 = faces.iter().map(|(_, a)| f64::from(a.length())).sum();
    let axis = |v: Vec3| match layers {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    };
    let floor = faces.iter().map(|(p, _)| axis(*p)).fold(f32::INFINITY, f32::min);
    let height = f64::from(faces.iter().map(|(p, _)| axis(*p)).fold(f32::NEG_INFINITY, f32::max) - floor);
    let on_bed = |p: Vec3| f64::from(axis(p) - floor) < 0.004 * height + 1e-4;
    let (mut hanging, mut bed) = (0.0, 0.0);
    for (p, a) in &faces {
        let down = -axis(*a) / a.length().max(1e-20);
        if down > 0.95 && on_bed(*p) {
            bed += f64::from(a.length())
        } else if down > 0.71 {
            hanging += f64::from(a.length())
        }
    }
    let step = (faces.len() / 4000).max(1);
    let mut walls: Vec<f64> = faces
        .iter()
        .step_by(step)
        .filter_map(|(p, a)| {
            let n = a.normalize_or_zero();
            bvh.raycast(*p - n * 1e-5, -n, size.max_element() as f32).map(|h| f64::from(h.t))
        })
        .filter(|t| *t > 5e-5)
        .collect();
    walls.sort_by(f64::total_cmp);
    let thin = walls.get(walls.len() / 50).copied().unwrap_or(0.0);
    // les tubes et tiges noyés dans la pièce s'achètent, ils ne s'impriment pas
    let bought: f64 = settings.inserts.iter().map(|i| i.mass(&pose)).sum();
    let printed = (fem.mass - bought).max(0.0);
    let volume = printed / material.density;
    let mut print = vec![
        (
            "Matière".to_string(),
            format!("{} g, soit environ {} € à 20 €/kg", f::sig(printed * 1e3, 3), f::num(printed * 20.0, 2)),
        ),
        ("Durée estimée".into(), format!("{} h (débit moyen de 10 mm³/s)", f::num(volume * 1e9 / 10.0 / 3600.0, 1))),
        ("Surplombs de plus de 45°".into(), format!("{} % de la surface", f::num(100.0 * hanging / total, 0))),
        ("Contact avec le plateau".into(), format!("{} cm²", f::num(bed * 1e4, 1))),
        ("Paroi la plus fine".into(), f::length(thin)),
    ];
    print.push((
        "Taille".into(),
        if size.max_element() * 1e3 > BED {
            format!("trop grande pour un plateau de {BED:.0} mm : à couper")
        } else {
            "tient sur un plateau de 256 mm".into()
        },
    ));
    if size.max_element() * 1e3 > BED {
        find(
            Level::Watch,
            "Elle dépasse un plateau de 256 mm.".into(),
            Some("Coupe-la en deux avec un emboîtement (tenon de 0,2 mm de jeu) loin de la zone la plus sollicitée.".into()),
        );
    }
    if weak < 1.0 && thin < 0.8e-3 {
        find(
            Level::Watch,
            format!("Paroi très fine : {}. Une buse de 0,4 mm a besoin de 0,8 mm.", f::length(thin)),
            Some("Porte les parois à 1,2 mm au moins.".into()),
        );
    }
    if hanging / total > 0.08 {
        find(
            Level::Watch,
            format!("{} % de la surface est en surplomb : il faudra des supports.", f::num(100.0 * hanging / total, 0)),
            Some("Tourne la pièce, ou remplace ces dessous plats par des pentes à 45°.".into()),
        );
    }
    if bed * 1e4 < 1.0 {
        find(
            Level::Watch,
            "Elle touche à peine le plateau : elle risque de se décoller.".into(),
            Some("Ajoute une bordure (brim) ou une face plate dessous.".into()),
        );
    }

    d.findings.sort_by_key(|x| x.level);
    d.maxima = strength;
    let sections = vec![("Équilibre et bascule", balance), ("Chaleur et soleil", heat), ("Impression 3D", print)];
    Ok(Bench { trials, diagnosis: d, sections, mass: fem.mass, size, warnings: fem.warnings })
}

/// Commande `aerolab piece` : tous les essais, le rapport et les images.
pub fn run(o: &Options) -> Result<()> {
    let progress = Progress::new();
    let model = load_model(o.origin.clone(), &progress)?;
    let mut settings = o.structure()?;
    settings.inserts = o.reinforcements(&model)?;
    let (pose, _) = o.placement(&model);
    let default = Settings::default();
    let bench_settings =
        Settings { force: o.force.unwrap_or(default.force), layers: o.layers.unwrap_or(default.layers), dark: o.dark, ..default };
    let b = bench(&model, &pose, &settings, &bench_settings, &progress)?;
    let (name, size) = (&settings.material.name, b.size);
    println!(
        "{} : {} × {} × {}, {name}, {} g",
        model.name,
        f::length(size.x),
        f::length(size.y),
        f::length(size.z),
        f::sig(b.mass * 1e3, 3)
    );
    b.diagnosis.print();
    for (title, rows) in &b.sections {
        println!("\n{}", title.to_uppercase());
        rows.iter().for_each(|(l, v)| println!("  {} : {}", f::typo(l), f::typo(v)));
    }
    let Some(folder) = &o.folder else { return Ok(()) };
    std::fs::create_dir_all(folder).with_context(|| format!("impossible de créer {}", folder.display()))?;
    let mut report = Report::new(&model, &pose, 0.0);
    report.summary = b.diagnosis.findings.iter().take(2).map(|x| x.text.clone()).collect();
    for (i, (image, t)) in pictures(&model, &pose, &b.trials)?.into_iter().zip(&b.trials).enumerate() {
        image.save(folder.join(format!("essai-{}.png", i + 1)))?;
        let caption = format!("{} : plus c’est chaud, plus c’est près de casser. Rupture vers {}.", t.name, t.limit());
        report.figures.push(Figure::new(&caption, &image)?);
    }
    let mut json = b.diagnosis.to_json();
    for (title, rows) in &b.sections {
        json[*title] = rows.iter().map(|(l, v)| (l.clone(), v.clone().into())).collect::<serde_json::Map<_, _>>().into();
    }
    std::fs::write(folder.join("essais.json"), serde_json::to_string_pretty(&json)?)?;
    report.sections.extend(b.sections.into_iter().map(|(title, rows)| crate::report::Section { title, rows }));
    report.warnings.extend(b.warnings);
    report.diagnosis = Some(b.diagnosis);
    std::fs::write(folder.join("rapport.html"), report.to_html())?;
    println!("\nRésultats rangés dans {}", folder.display());
    Ok(())
}

/// Une image par essai : taux de rupture en couleur, déformation amplifiée.
fn pictures(model: &Model, pose: &Pose, trials: &[Trial]) -> Result<Vec<image::RgbaImage>> {
    let mut renderer = Renderer::new(&Gpu::headless()?);
    renderer.set_object(Some(&model.display));
    renderer.set_transform(pose.matrix());
    let bounds = model.display.transformed(&pose.matrix()).aabb();
    let mut camera = Camera::default();
    camera.frame(bounds, 1.6);
    let picture = |t: &Trial| {
        renderer.set_vertex_scalar(&t.ratio);
        renderer.set_vertex_displacement(&t.displacement);
        let view = ViewSettings {
            surface: SurfaceColor::Stress,
            surface_range: (0.0, (t.load / t.breaks_at) as f32),
            deformation: t.amplify(bounds.diagonal()),
            ghost: true,
            show_tunnel: false,
            ..Default::default()
        };
        renderer.capture((1200, 750), &camera, &view, None)
    };
    trials.iter().map(picture).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn heat_model_is_plausible() {
        let black = in_the_sun(32.0, 0.95);
        assert!((55.0..75.0).contains(&black) && in_the_sun(32.0, 0.3) < 46.0, "{black}");
        assert!(retention(23.0, 55.0) == 1.0 && retention(54.0, 55.0) > 0.45 && retention(65.0, 55.0) < 0.05);
    }

    #[test]
    fn layers_fail_before_the_bulk_when_pulled_apart() {
        let pla = aero_fem::material_library().remove(0);
        let pull = |s| failure(s, 2, &pla, 0.45);
        assert!(pull([0.0, 0.0, 1e7, 0.0, 0.0, 0.0]).1);
        assert!(!pull([1e7, 0.0, 0.0, 0.0, 0.0, 0.0]).1 && !pull([0.0, 0.0, -1e7, 0.0, 0.0, 0.0]).1);
    }

    #[test]
    fn a_solid_block_gets_a_coarser_grid_and_a_thin_part_does_not() {
        let block = aero_geom::samples::cuboid(Vec3::splat(0.05));
        let n = fitting(110, &block, &Fill::Solid);
        assert!((60..90).contains(&n), "{n}");
        let flat = block.transformed(&glam::Affine3A::from_scale(Vec3::new(1.0, 1.0, 0.05)));
        assert_eq!(fitting(110, &flat, &Fill::Solid), 110);
        assert_eq!(fitting(110, &block, &Fill::Shell { thickness: 1e-3, infill: 0.0 }), 110);
    }

    #[test]
    fn hull_of_a_square() {
        let p = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.5, 0.5), (0.5, 0.0)].map(|(x, y)| DVec2::new(x, y));
        assert_eq!(hull(p.into()).len(), 4);
    }
}
