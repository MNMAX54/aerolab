//! Modèles d'exemple générés par le programme (en mètres, nez vers -X, Z vers le haut) et primitives de validation.

use crate::shape::{Foil, cap_fan, lathe, loft, outward, strip};
use crate::{TriMesh, models, refine_for_display};
use glam::{Affine3A, Quat, Vec2, Vec3};
use std::collections::HashMap;
use std::f32::consts::FRAC_PI_2;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Sample {
    Airplane,
    Wing,
    Car,
    Rocket,
    Drone,
    Sphere,
    Cube,
}

/// Réglages conseillés quand on charge l'exemple.
#[derive(Clone, Copy, Debug)]
pub struct SampleHints {
    /// m/s
    pub speed: f64,
    /// L'objet roule au sol (sol défilant) plutôt que de voler.
    pub on_ground: bool,
    /// Incidence de départ en degrés.
    pub pitch_deg: f64,
}

impl Sample {
    pub const ALL: [Sample; 7] =
        [Sample::Airplane, Sample::Wing, Sample::Car, Sample::Rocket, Sample::Drone, Sample::Sphere, Sample::Cube];
    pub fn label(self) -> &'static str {
        match self {
            Sample::Airplane => "Avion",
            Sample::Wing => "Aile",
            Sample::Car => "Voiture",
            Sample::Rocket => "Fusée",
            Sample::Drone => "Drone",
            Sample::Sphere => "Sphère",
            Sample::Cube => "Cube",
        }
    }
    /// Une phrase : taille et particularité.
    pub fn description(self) -> &'static str {
        match self {
            Sample::Airplane => "Monoplace de sport au format modèle réduit, 1,6 m d'envergure, aile basse.",
            Sample::Wing => "Aile droite de 1,2 m, profil NACA 2412, allongement 6.",
            Sample::Car => "Coupé fastback à l'échelle 1, 4,4 m de long, posé sur ses roues.",
            Sample::Rocket => "Fusée miniature de 1 m, ogive et quatre ailerons.",
            Sample::Drone => "Quadricoptère en X de 45 cm, hélices carénées.",
            Sample::Sphere => "Sphère de 20 cm, le cas d'école du décollement.",
            Sample::Cube => "Cube de 20 cm face au vent, traînée très forte.",
        }
    }
    pub fn hints(self) -> SampleHints {
        let (speed, on_ground, pitch_deg) = match self {
            Sample::Airplane => (20.0, false, 3.0),
            Sample::Wing => (20.0, false, 5.0),
            Sample::Car => (33.0, true, 0.0),
            Sample::Rocket => (50.0, false, 0.0),
            Sample::Drone => (12.0, false, -10.0),
            Sample::Sphere | Sample::Cube => (15.0, false, 0.0),
        };
        SampleHints { speed, on_ground, pitch_deg }
    }
    /// Maillage fermé (un ou plusieurs corps qui se recouvrent), centré en x et y, posé sur z = 0.
    pub fn build(self) -> TriMesh {
        let mesh = match self {
            Sample::Airplane => models::airplane(),
            Sample::Wing => wing(&WingSpec {
                naca: 2412,
                root_chord: 0.2,
                tip_chord: 0.2,
                span: 1.2,
                sweep_deg: 0.0,
                dihedral_deg: 0.0,
                chord_points: 40,
                span_sections: 40,
            }),
            Sample::Car => models::car(),
            Sample::Rocket => models::rocket(),
            Sample::Drone => models::drone(),
            Sample::Sphere => icosphere(0.1, 5),
            Sample::Cube => refine_for_display(&cuboid(Vec3::splat(0.2)), 0.01, 60_000).mesh,
        };
        let b = mesh.aabb();
        mesh.transformed(&Affine3A::from_translation(-Vec3::new(b.center().x, b.center().y, b.min.z)))
    }
}

// Primitives (maillages fermés, orientés vers l'extérieur), utilisées aussi par les tests et la validation.

/// Sphère centrée à l'origine, `subdivisions` = 0 pour l'icosaèdre.
pub fn icosphere(radius: f32, subdivisions: u32) -> TriMesh {
    let g = (1.0 + 5.0_f32.sqrt()) / 2.0;
    let mut positions: Vec<Vec3> = (0..12)
        .map(|i| {
            let (a, b) = (if i & 1 == 0 { 1.0 } else { -1.0 }, if i & 2 == 0 { g } else { -g });
            [Vec3::new(a, b, 0.0), Vec3::new(0.0, a, b), Vec3::new(b, 0.0, a)][i / 4].normalize()
        })
        .collect();
    // les faces de l'icosaèdre sont les triplets de sommets à distance d'une arête
    let edge = 2.0 / (g * g + 1.0).sqrt();
    let close = |i: usize, j: usize| positions[i].distance(positions[j]) < 1.01 * edge;
    let mut triangles = Vec::new();
    for i in 0..12 {
        for j in (i + 1..12).filter(|&j| close(i, j)) {
            for k in (j + 1..12).filter(|&k| close(i, k) && close(j, k)) {
                let out = (positions[j] - positions[i]).cross(positions[k] - positions[i]).dot(positions[i]) > 0.0;
                triangles.push(if out { [i, j, k] } else { [i, k, j] }.map(|v| v as u32));
            }
        }
    }
    for _ in 0..subdivisions {
        let mut middle = HashMap::new();
        let mut mid = |a: u32, b: u32| {
            *middle.entry((a.min(b), a.max(b))).or_insert_with(|| {
                positions.push((positions[a as usize] + positions[b as usize]).normalize());
                positions.len() as u32 - 1
            })
        };
        triangles = triangles
            .iter()
            .flat_map(|&[a, b, c]| {
                let [p, q, r] = [mid(a, b), mid(b, c), mid(c, a)];
                [[a, p, r], [p, b, q], [r, q, c], [p, q, r]]
            })
            .collect();
    }
    positions.iter_mut().for_each(|p| *p *= radius);
    TriMesh { positions, triangles }
}
/// Pavé centré à l'origine.
pub fn cuboid(size: Vec3) -> TriMesh {
    let corner = |i: usize| Vec3::new((i & 1) as f32 - 0.5, (i >> 1 & 1) as f32 - 0.5, (i >> 2) as f32 - 0.5) * size;
    let faces = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    TriMesh {
        positions: (0..8).map(corner).collect(),
        triangles: faces.iter().flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]]).collect(),
    }
}
/// Cylindre d'axe Y centré à l'origine.
pub fn cylinder(radius: f32, length: f32, segments: u32) -> TriMesh {
    let half = length * 0.5;
    lathe(&[Vec2::new(0.0, -half), Vec2::new(radius, -half), Vec2::new(radius, half), Vec2::new(0.0, half)], segments.max(3))
        .transformed(&Affine3A::from_quat(Quat::from_rotation_z(FRAC_PI_2)))
}

/// Aile symétrique (deux demi-ailes) à profil NACA 4 chiffres. Bord d'attaque vers -X, envergure selon Y,
/// origine au quart de corde de la section centrale.
#[derive(Clone, Copy, Debug)]
pub struct WingSpec {
    /// Ex. `2412`
    pub naca: u32,
    pub root_chord: f32,
    pub tip_chord: f32,
    pub span: f32,
    /// Flèche de la ligne du quart de corde, degrés
    pub sweep_deg: f32,
    pub dihedral_deg: f32,
    /// Points le long de la corde (par face) et sections en envergure (par demi-aile)
    pub chord_points: u32,
    pub span_sections: u32,
}
/// Bord de fuite fin et saumons plats.
pub fn wing(spec: &WingSpec) -> TriMesh {
    let n = spec.span_sections.max(1) as i32;
    let foil = Foil::naca(spec.naca, spec.chord_points.max(4) as usize);
    let rings: Vec<Vec<Vec3>> = (-n..=n)
        .map(|i| {
            let s = i as f32 / n as f32;
            let (y, reach) = (s * spec.span * 0.5, s.abs() * spec.span * 0.5);
            let chord = spec.root_chord + (spec.tip_chord - spec.root_chord) * s.abs();
            let quarter = Vec3::new(reach * spec.sweep_deg.to_radians().tan(), y, reach * spec.dihedral_deg.to_radians().tan());
            foil.ring(quarter - Vec3::X * (0.25 * chord), chord, Vec3::Z, 1.0)
        })
        .collect();
    loft(&rings, strip)
}

/// Corps d'Ahmed (1044 x 389 x 288 mm, garde au sol 50 mm), lunette inclinée de `slant_deg`, nez vers -X,
/// dessous à z = 0,05 m, sans les quatre pieds. L'angle est borné à 0..60°.
pub fn ahmed_body(slant_deg: f32) -> TriMesh {
    const LENGTH: f32 = 1.044;
    const HALF_WIDTH: f32 = 0.1945;
    const HEIGHT: f32 = 0.288;
    const CLEARANCE: f32 = 0.05;
    const NOSE_RADIUS: f32 = 0.1;
    const SLANT: f32 = 0.222;
    let (sin, cos) = slant_deg.clamp(0.0, 60.0).to_radians().sin_cos();
    let shoulder = LENGTH - SLANT * cos;
    let mut stations: Vec<f32> = (0..=12).map(|i| NOSE_RADIUS * (1.0 - (i as f32 / 12.0 * FRAC_PI_2).cos())).collect();
    stations.extend((1..=24).map(|i| NOSE_RADIUS + (shoulder - NOSE_RADIUS) * i as f32 / 24.0));
    stations.extend((1..=8).map(|i| shoulder + (LENGTH - shoulder) * i as f32 / 8.0));
    let rings: Vec<Vec<Vec3>> = stations
        .iter()
        .map(|&x| {
            // les quatre arêtes de la face avant sont arrondies, les arêtes longitudinales restent vives
            let inset = NOSE_RADIUS - (NOSE_RADIUS.powi(2) - (NOSE_RADIUS - x).max(0.0).powi(2)).max(0.0).sqrt();
            let drop = (x - shoulder).max(0.0) / cos * sin;
            let (w, lo, hi) = (HALF_WIDTH - inset, CLEARANCE + inset, CLEARANCE + HEIGHT - inset - drop);
            let corners = [Vec2::new(-w, lo), Vec2::new(w, lo), Vec2::new(w, hi), Vec2::new(-w, hi)];
            let side = |k: usize| (0..8).map(move |i| corners[k].lerp(corners[(k + 1) % 4], i as f32 / 8.0));
            (0..4).flat_map(side).map(|p| Vec3::new(x - 0.5 * LENGTH, p.x, p.y)).collect()
        })
        .collect();
    outward(loft(&rings, cap_fan))
}
