//! Les quatre modèles composés : avion, voiture, fusée, drone. Chacun est une réunion de corps fermés qui se recouvrent.

use crate::samples::icosphere;
use crate::shape::{Foil, cap_fan, curve, lathe, loft, spaced, strip, superellipse};
use crate::{TriMesh, clean};
use glam::{Affine3A, Quat, Vec2, Vec3};
use std::f32::consts::{FRAC_PI_2, PI, TAU};

fn union(parts: impl IntoIterator<Item = TriMesh>) -> TriMesh {
    let mut all = TriMesh::default();
    parts.into_iter().for_each(|p| all.append(&p));
    all
}

/// Symétrique par rapport au plan y = 0.
fn mirrored(mesh: &TriMesh) -> TriMesh {
    mesh.transformed(&Affine3A::from_scale(Vec3::new(1.0, -1.0, 1.0)))
}

fn ellipsoid(center: Vec3, radii: Vec3, subdivisions: u32) -> TriMesh {
    icosphere(1.0, subdivisions).transformed(&Affine3A::from_scale_rotation_translation(radii, Quat::IDENTITY, center))
}

/// Surface portante définie par une courbe `[position en envergure, bord d'attaque x, corde, hauteur]`, avec un bout arrondi.
/// `place` transforme (x, envergure, hauteur) en point et `up` donne la direction de l'épaisseur.
struct Blade<'a> {
    foil: Foil,
    table: &'a [[f32; 4]],
    sections: usize,
}

impl Blade<'_> {
    /// Largeur de l'arrondi du bout, en fraction de la dernière corde.
    const TIP: f32 = 0.35;

    fn rings(&self, up: Vec3, place: impl Fn(Vec3) -> Vec3) -> Vec<Vec<Vec3>> {
        let (root, tip) = (self.table[0][0], self.table[self.table.len() - 1][0]);
        let [_, _, tip_chord, _] = self.table[self.table.len() - 1];
        let round = Self::TIP * tip_chord;
        let inner = spaced(root, tip - round, self.sections, 1.0).map(|s| (s, 1.0));
        let outer = (1..=10).map(|i| {
            let a = i as f32 / 10.0 * 0.97 * FRAC_PI_2;
            (tip - round + round * a.sin(), a.cos())
        });
        inner
            .chain(outer)
            .map(|(s, scale)| {
                let [_, nose, chord, height] = curve(self.table, s);
                // le bout se referme surtout vers l'arrière du bord d'attaque, comme un saumon elliptique
                let short = chord * scale.powf(0.8);
                self.foil.ring(place(Vec3::new(nose + 0.4 * (chord - short), s, height)), short, up, scale.powf(0.4))
            })
            .collect()
    }

    /// Aile d'un seul tenant, d'un bout à l'autre.
    fn symmetric(&self) -> TriMesh {
        let right = self.rings(Vec3::Z, |p| p);
        let left = right[1..].iter().rev().map(|r| r.iter().map(|p| Vec3::new(p.x, -p.y, p.z)).collect());
        loft(&left.chain(right.iter().cloned()).collect::<Vec<_>>(), strip)
    }

    /// Dérive : l'envergure est verticale.
    fn upright(&self) -> TriMesh {
        loft(&self.rings(Vec3::Y, |p| Vec3::new(p.x, p.z, p.y)), strip)
    }
}

/// Monoplace de voltige, 1,6 m d'envergure.
pub(crate) fn airplane() -> TriMesh {
    // x, demi-largeur, bas, haut, exposant
    const FUSELAGE: [[f32; 5]; 14] = [
        [0.066, 0.038, -0.040, 0.038, 2.0],
        [0.072, 0.047, -0.051, 0.046, 2.1],
        [0.090, 0.0555, -0.062, 0.053, 2.2],
        [0.140, 0.062, -0.071, 0.060, 2.4],
        [0.240, 0.066, -0.078, 0.069, 2.6],
        [0.360, 0.067, -0.081, 0.077, 2.6],
        [0.500, 0.064, -0.079, 0.082, 2.5],
        [0.650, 0.056, -0.069, 0.080, 2.4],
        [0.800, 0.045, -0.053, 0.073, 2.3],
        [0.950, 0.033, -0.034, 0.063, 2.2],
        [1.080, 0.022, -0.016, 0.055, 2.1],
        [1.180, 0.013, 0.000, 0.048, 2.0],
        [1.225, 0.008, 0.009, 0.043, 2.0],
        [1.240, 0.004, 0.016, 0.036, 2.0],
    ];
    const CANOPY: [[f32; 4]; 9] = [
        [0.330, 0.006, 0.070, 0.076],
        [0.350, 0.022, 0.050, 0.088],
        [0.400, 0.040, 0.040, 0.112],
        [0.460, 0.050, 0.040, 0.133],
        [0.530, 0.053, 0.040, 0.142],
        [0.610, 0.049, 0.040, 0.135],
        [0.700, 0.037, 0.040, 0.112],
        [0.780, 0.021, 0.045, 0.088],
        [0.810, 0.007, 0.060, 0.076],
    ];
    const WING: [[f32; 4]; 3] = [[0.0, 0.300, 0.300, -0.050], [0.40, 0.327, 0.232, -0.022], [0.80, 0.354, 0.164, 0.006]];
    const TAIL: [[f32; 4]; 3] = [[0.0, 1.040, 0.160, 0.030], [0.15, 1.062, 0.128, 0.030], [0.29, 1.082, 0.098, 0.030]];
    // le bas de la dérive s'étire vers l'avant pour se raccorder au dos du fuselage
    const FIN: [[f32; 4]; 7] = [
        [0.030, 0.780, 0.460, 0.0],
        [0.062, 0.880, 0.360, 0.0],
        [0.080, 0.960, 0.281, 0.0],
        [0.105, 1.012, 0.230, 0.0],
        [0.140, 1.037, 0.206, 0.0],
        [0.200, 1.068, 0.176, 0.0],
        [0.285, 1.112, 0.132, 0.0],
    ];
    let stations =
        spaced(0.066, 0.14, 12, 1.5).chain(spaced(0.14, 1.18, 60, 1.0).skip(1)).chain(spaced(1.18, 1.24, 6, 1.0).skip(1));
    let fuselage: Vec<_> = stations
        .map(|x| {
            let [x, width, bottom, top, exponent] = curve(&FUSELAGE, x);
            superellipse(x, width, bottom, top, exponent, 64)
        })
        .collect();
    let canopy: Vec<_> = (0..=44)
        .map(|i| {
            let [x, width, bottom, top] = curve(&CANOPY, 0.57 - 0.24 * (PI * i as f32 / 44.0).cos());
            superellipse(x, width, bottom, top, 2.1, 48)
        })
        .collect();
    let spinner: Vec<Vec2> = (0..=16)
        .map(|i| {
            let s = i as f32 / 16.0;
            Vec2::new(0.040 * (1.0 - (1.0 - s).powf(1.9)).powf(0.75), 0.086 * s.powf(1.3) - 0.004)
        })
        .chain([Vec2::new(0.0, 0.082)])
        .collect();
    union([
        loft(&fuselage, cap_fan),
        loft(&canopy, cap_fan),
        lathe(&spinner, 48),
        Blade { foil: Foil::naca(2413, 28), table: &WING, sections: 34 }.symmetric(),
        Blade { foil: Foil::naca(9, 18), table: &TAIL, sections: 16 }.symmetric(),
        Blade { foil: Foil::naca(9, 20), table: &FIN, sections: 22 }.upright(),
    ])
}

const FRONT_AXLE: f32 = 0.90;
const REAR_AXLE: f32 = 3.47;
const WHEEL_RADIUS: f32 = 0.335;
const ARCH_RADIUS: f32 = 0.375;

/// Coupé fastback, 4,4 m.
pub(crate) fn car() -> TriMesh {
    // x, demi-largeur, bas, haut, exposant
    const CABIN: [[f32; 5]; 11] = [
        [1.240, 0.560, 0.700, 0.800, 2.6],
        [1.400, 0.640, 0.640, 0.905, 2.6],
        [1.650, 0.705, 0.600, 1.045, 2.6],
        [1.950, 0.745, 0.600, 1.190, 2.7],
        [2.250, 0.760, 0.600, 1.275, 2.7],
        [2.550, 0.760, 0.600, 1.300, 2.7],
        [2.900, 0.745, 0.600, 1.275, 2.7],
        [3.250, 0.710, 0.600, 1.195, 2.6],
        [3.600, 0.655, 0.600, 1.085, 2.5],
        [3.950, 0.580, 0.620, 0.970, 2.4],
        [4.200, 0.500, 0.680, 0.880, 2.3],
    ];
    let body = loft(&car_stations().map(|(x, side)| car_section(x, side)).collect::<Vec<_>>(), cap_fan);
    let cabin: Vec<_> = spaced(1.24, 4.2, 64, 1.0)
        .map(|x| {
            let [x, width, bottom, top, exponent] = curve(&CABIN, x);
            // les flancs vitrés se resserrent vers le toit
            let lean = |p: Vec3| 1.0 - 0.17 * ((p.z - 0.80) / 0.50).max(0.0);
            superellipse(x, width, bottom, top, exponent, 88).into_iter().map(|p| p * Vec3::new(1.0, lean(p), 1.0)).collect()
        })
        .collect();
    let wheel = wheel();
    let wheels = [FRONT_AXLE, REAR_AXLE].into_iter().flat_map(|x| {
        let right = wheel.transformed(&Affine3A::from_translation(Vec3::new(x, 0.785, WHEEL_RADIUS)));
        [mirrored(&right), right]
    });
    let mirror = union([
        ellipsoid(Vec3::new(1.71, 0.925, 0.955), Vec3::new(0.062, 0.105, 0.064), 3),
        ellipsoid(Vec3::new(1.72, 0.790, 0.925), Vec3::new(0.036, 0.170, 0.024), 3),
    ]);
    // les colonnes repliées hors des passages de roue sont soudées et disparaissent
    let (body, _) = clean(&body);
    union([body, loft(&cabin, cap_fan), mirrored(&mirror), mirror].into_iter().chain(wheels))
}

/// Abscisses des sections, avec le côté (avant ou après) à choisir au bord vertical d'un passage de roue, où il y en a deux.
fn car_stations() -> impl Iterator<Item = (f32, bool)> {
    let arch = |axle: f32| (0..=20).map(move |i| (axle - ARCH_RADIUS * (PI * i as f32 / 20.0).cos(), true));
    let span = |a: f32, b: f32, n: usize| spaced(a, b, n, 1.0).map(|x| (x, false));
    spaced(0.0, 0.2, 10, 1.6)
        .map(|x| (x, false))
        .chain(span(0.2, FRONT_AXLE - ARCH_RADIUS, 6).skip(1))
        .chain(arch(FRONT_AXLE))
        .chain(span(FRONT_AXLE + ARCH_RADIUS, REAR_AXLE - ARCH_RADIUS, 32))
        .chain(arch(REAR_AXLE))
        .chain(span(REAR_AXLE + ARCH_RADIUS, 4.2, 6))
        .chain(spaced(4.4, 4.2, 10, 1.6).collect::<Vec<_>>().into_iter().rev().skip(1).map(|x| (x, false)))
}

/// Contour de la caisse : fond plat, puis paroi et plafond du passage de roue (repliés ailleurs), flanc, épaule et capot.
fn car_section(x: f32, in_arch: bool) -> Vec<Vec3> {
    // x, demi-largeur, bas, haut
    const BODY: [[f32; 4]; 15] = [
        [0.000, 0.500, 0.345, 0.470],
        [0.025, 0.640, 0.270, 0.545],
        [0.080, 0.745, 0.215, 0.605],
        [0.200, 0.825, 0.180, 0.665],
        [0.450, 0.890, 0.165, 0.735],
        [0.900, 0.922, 0.160, 0.805],
        [1.400, 0.908, 0.160, 0.850],
        [2.000, 0.895, 0.160, 0.880],
        [2.700, 0.905, 0.160, 0.900],
        [3.470, 0.930, 0.160, 0.920],
        [3.900, 0.910, 0.180, 0.925],
        [4.200, 0.865, 0.235, 0.938],
        [4.310, 0.825, 0.275, 0.950],
        [4.370, 0.770, 0.315, 0.935],
        [4.400, 0.690, 0.370, 0.890],
    ];
    const WELL_DEPTH: f32 = 0.30;
    let [_, width, bottom, top] = curve(&BODY, x);
    let axle = if x < 2.0 { FRONT_AXLE } else { REAR_AXLE };
    let rise = (ARCH_RADIUS.powi(2) - (x - axle).powi(2)).max(0.0).sqrt();
    let edge = if in_arch { WHEEL_RADIUS + rise } else { bottom };
    let inner = (width - WELL_DEPTH).max(0.4 * width);
    // plus grande largeur aux deux cinquièmes de la hauteur ; superellipse au-dessus, léger retrait en dessous
    let waist = bottom + 0.42 * (top - bottom);
    let outline = |z: f32| {
        if z < waist {
            let s = (waist - z) / (waist - bottom);
            width * (1.0 - 0.055 * s * s - 0.05 * s.powi(8))
        } else {
            let s = ((z - waist) / (top - waist)).min(1.0);
            width * (1.0 - s.powf(4.2)).powf(1.0 / 2.8)
        }
    };
    // au-dessus de cette hauteur les points ne dépendent plus du passage de roue
    let fixed = waist + 0.80 * (top - waist);
    let line = |a: Vec2, b: Vec2, n: usize| (0..n).map(move |i| a.lerp(b, i as f32 / n as f32));
    let side = (0..14)
        .map(|i| edge + (fixed.max(edge) - edge) * (1.0 - (1.0 - i as f32 / 14.0).powf(1.6)))
        .map(|z| Vec2::new(outline(z), z));
    let from = Vec2::new(outline(fixed), fixed);
    // épaule et capot : points répartis selon l'angle vu du centre de la section ; le rayon y^2,8 + z^4,2 = 1 se trouve
    // par dichotomie
    let first_angle = (fixed - waist).atan2(from.x * (top - waist) / width);
    let deck = (0..=26).map(|i| {
        let (sin, cos) = (first_angle + (FRAC_PI_2 - first_angle) * i as f32 / 26.0).sin_cos();
        let beyond = |r: f32| (r * cos).max(0.0).powf(2.8) + (r * sin).powf(4.2) > 1.0;
        let (lo, _) = (0..24).fold((0.0, 1.5), |(lo, hi), _| {
            let r = 0.5 * (lo + hi);
            if beyond(r) { (lo, r) } else { (r, hi) }
        });
        Vec2::new(if i == 26 { 0.0 } else { width * lo * cos }, waist + (top - waist) * lo * sin)
    });
    let half: Vec<Vec2> = line(Vec2::new(0.0, bottom), Vec2::new(inner, bottom), 10)
        .chain(line(Vec2::new(inner, bottom), Vec2::new(inner, edge), 6))
        .chain(line(Vec2::new(inner, edge), Vec2::new(outline(edge), edge), 6))
        .chain(side)
        .chain(deck)
        .collect();
    let right = half.iter().map(|p| Vec3::new(x, p.x, p.y));
    let left = half[1..half.len() - 1].iter().rev().map(|p| Vec3::new(x, -p.x, p.y));
    right.chain(left).collect()
}

/// Roue côté droit (+Y dehors) : pneu aux épaules arrondies, jante en creux à cinq branches.
fn wheel() -> TriMesh {
    const HALF_WIDTH: f32 = 0.115;
    let shoulder = |i: usize, side: f32| {
        let (sin, cos) = (i as f32 / 5.0 * FRAC_PI_2).sin_cos();
        Vec2::new(WHEEL_RADIUS - 0.045 * (1.0 - cos), side * (HALF_WIDTH - 0.035 * (1.0 - sin)))
    };
    let point = Vec2::new;
    let mut profile = vec![point(0.0, -HALF_WIDTH), point(0.12, -HALF_WIDTH), point(0.21, -HALF_WIDTH)];
    profile.extend((0..=5).rev().map(|i| shoulder(i, -1.0)));
    profile.push(point(WHEEL_RADIUS, 0.0));
    profile.extend((0..=5).map(|i| shoulder(i, 1.0)));
    let rim = [(0.245, 0.112), (0.232, 0.095), (0.205, 0.070), (0.130, 0.062), (0.065, 0.075), (0.045, 0.092), (0.0, 0.095)];
    profile.extend(rim.map(|(r, y)| point(r, y)));
    // l'axe de révolution X devient Y
    let tyre = lathe(&profile, 56).transformed(&Affine3A::from_quat(Quat::from_rotation_z(FRAC_PI_2)));
    let spoke = ellipsoid(Vec3::new(0.0, 0.078, 0.135), Vec3::new(0.040, 0.022, 0.100), 2);
    let spokes = (0..5).map(|i| spoke.transformed(&Affine3A::from_rotation_y(TAU * i as f32 / 5.0)));
    union([tyre].into_iter().chain(spokes))
}

/// Fusée miniature : 1 m de long, 7 cm de diamètre.
pub(crate) fn rocket() -> TriMesh {
    const RADIUS: f32 = 0.035;
    const NOSE: f32 = 0.24;
    // ogive tangente : arc de cercle de rayon rho raccordé au tube
    let rho = (RADIUS * RADIUS + NOSE * NOSE) / (2.0 * RADIUS);
    let ogive = (0..=30).map(|i| {
        let x = NOSE * (i as f32 / 30.0).powf(1.3);
        Vec2::new((rho * rho - (NOSE - x).powi(2)).sqrt() + RADIUS - rho, x)
    });
    let tube = spaced(NOSE, 0.93, 46, 1.0).skip(1).map(|x| Vec2::new(RADIUS, x));
    let tail = spaced(0.0, 1.0, 8, 1.0).skip(1).map(|s| Vec2::new(RADIUS - 0.010 * s * s, 0.93 + 0.06 * s));
    // tuyère creuse
    let nozzle = [(0.020, 0.990), (0.017, 0.975), (0.011, 0.950), (0.0, 0.945)].map(|(r, x)| Vec2::new(r, x));
    let mut profile: Vec<Vec2> = ogive.chain(tube).chain(tail).chain(nozzle).collect();
    profile[0] = Vec2::ZERO;
    let table = [[0.020, 0.735, 0.190, 0.0], [0.080, 0.808, 0.140, 0.0], [0.145, 0.888, 0.085, 0.0]];
    let fin = Blade { foil: Foil::naca(6, 14), table: &table, sections: 16 }.upright();
    let fins = (0..4).map(|i| fin.transformed(&Affine3A::from_rotation_x(TAU * (i as f32 + 0.5) / 4.0)));
    union([lathe(&profile, 72)].into_iter().chain(fins))
}

/// Quadricoptère en X, 45 cm hors tout.
pub(crate) fn drone() -> TriMesh {
    const ROTOR: Vec3 = Vec3::new(0.138, 0.138, 0.030);
    // x, demi-largeur, bas, haut, exposant
    const SHELL: [[f32; 5]; 9] = [
        [-0.105, 0.012, -0.006, 0.010, 2.0],
        [-0.098, 0.026, -0.014, 0.018, 2.2],
        [-0.075, 0.040, -0.021, 0.027, 2.5],
        [-0.035, 0.048, -0.025, 0.036, 2.8],
        [0.010, 0.048, -0.025, 0.038, 2.8],
        [0.055, 0.042, -0.023, 0.033, 2.7],
        [0.090, 0.031, -0.017, 0.024, 2.4],
        [0.108, 0.020, -0.010, 0.016, 2.2],
        [0.114, 0.010, -0.004, 0.010, 2.0],
    ];
    let shell: Vec<_> = (0..=40)
        .map(|i| {
            let [x, width, bottom, top, exponent] = curve(&SHELL, 0.0045 - 0.1095 * (PI * i as f32 / 40.0).cos());
            superellipse(x, width, bottom, top, exponent, 48)
        })
        .collect();
    // axe de révolution X redressé à la verticale
    let upright = Affine3A::from_quat(Quat::from_rotation_y(-FRAC_PI_2));
    let point = |(r, z): (f32, f32)| Vec2::new(r, z);
    let motor = [
        (0.0, -0.030),
        (0.009, -0.030),
        (0.0125, -0.026),
        (0.0135, -0.018),
        (0.0135, 0.002),
        (0.0125, 0.006),
        (0.0060, 0.008),
        (0.0060, 0.016),
        (0.0040, 0.019),
        (0.0, 0.020),
    ];
    let motor = lathe(&motor.map(point), 32).transformed(&upright);
    // carénage : profil d'aile refermé en anneau, bord d'attaque en haut
    let duct: Vec<Vec2> =
        Foil::naca(15, 14).ring(Vec3::ZERO, 0.036, Vec3::Y, 1.0).iter().map(|p| Vec2::new(0.0815 + p.y, 0.022 - p.x)).collect();
    let duct = lathe(&duct, 72).transformed(&upright);
    let blade = propeller_blade();
    let blades = (0..3).map(|i| blade.transformed(&Affine3A::from_rotation_z(TAU * i as f32 / 3.0)));
    let rotor = union([motor, duct].into_iter().chain(blades)).transformed(&Affine3A::from_translation(ROTOR));
    let arm = tube(Vec3::new(0.02, 0.02, 0.004), ROTOR - Vec3::Z * 0.018, [0.0105, 0.0065], 20);
    // le bras se prolonge jusqu'au carénage qu'il porte
    let outward = Vec3::new(0.0815, 0.0815, 0.0) * std::f32::consts::FRAC_1_SQRT_2;
    let strut = tube(ROTOR - Vec3::Z * 0.018, ROTOR + outward - Vec3::Z * 0.007, [0.0055, 0.0030], 16);
    let foot = tube(ROTOR - Vec3::Z * 0.025, ROTOR + outward * 0.15 - Vec3::Z * 0.085, [0.0065, 0.0040], 16);
    let quarter = union([rotor, arm, strut, foot]);
    let quarters = (0..4).map(|i| {
        let sign = |bit: i32| if i & bit == 0 { 1.0 } else { -1.0 };
        quarter.transformed(&Affine3A::from_scale(Vec3::new(sign(1), sign(2), 1.0)))
    });
    let camera = ellipsoid(Vec3::new(-0.092, 0.0, -0.020), Vec3::splat(0.016), 3);
    let lens = lathe(&[(0.0, -0.022), (0.0085, -0.022), (0.0095, -0.020), (0.0095, 0.0), (0.0, 0.0)].map(point), 28)
        .transformed(&Affine3A::from_translation(Vec3::new(-0.092, 0.0, -0.020)));
    union([loft(&shell, cap_fan), camera, lens].into_iter().chain(quarters))
}

/// Pale d'hélice vrillée de 7,4 cm, le long de +X.
fn propeller_blade() -> TriMesh {
    let foil = Foil::naca(4410, 10);
    let rings: Vec<_> = (0..=18)
        .map(|i| {
            let s = i as f32 / 18.0;
            let r = 0.004 + 0.070 * s;
            let chord = 0.0165 * (1.0 - 0.45 * s) * (1.0 - s.powi(8)).sqrt().max(0.25);
            let twist = Quat::from_rotation_x((38.0 - 24.0 * s).to_radians());
            let section = foil.ring(Vec3::X * (-0.35 * chord), chord, Vec3::Y, 1.0);
            section.iter().map(|p| twist * Vec3::new(0.0, p.x, p.y) + Vec3::new(r, 0.0, 0.010)).collect()
        })
        .collect();
    loft(&rings, strip)
}

/// Tube conique plein de `a` à `b`.
fn tube(a: Vec3, b: Vec3, radii: [f32; 2], segments: u32) -> TriMesh {
    let length = a.distance(b);
    let n = (length / radii[0]).ceil().max(2.0) as usize;
    let side = (0..=n).map(|i| {
        let s = i as f32 / n as f32;
        Vec2::new(radii[0] + (radii[1] - radii[0]) * s, length * s)
    });
    let profile: Vec<Vec2> = [Vec2::ZERO].into_iter().chain(side).chain([Vec2::new(0.0, length)]).collect();
    let turn = Quat::from_rotation_arc(Vec3::X, (b - a) / length);
    lathe(&profile, segments).transformed(&Affine3A::from_rotation_translation(turn, a))
}
