//! Validation contre des solutions analytiques (théorie des poutres, Lamé, Peterson).

mod common;
use aero_fem::*;
use common::*;
use glam::{DMat3, DVec3};

/// Poutre verticale encastrée en bas, effort latéral `P` en bout : flèche du modèle de Timoshenko à la cote `s`.
fn timoshenko(material: &Material, length: f64, thickness: f64, width: f64, load: f64, s: f64) -> f64 {
    let inertia = width * thickness.powi(3) / 12.0;
    let shear = material.young / (2.0 * (1.0 + material.poisson));
    load * (3.0 * length * s * s - s.powi(3)) / (6.0 * material.young * inertia)
        + load * s / (5.0 / 6.0 * shear * thickness * width)
}

fn cantilever(length: f64, thickness: f64, width: f64, resolution: u32, material: Material) -> [f64; 4] {
    let beam = Block::new(DVec3::new(0.0, 0.0, 0.5 * length), DVec3::new(thickness, width, length));
    let load = 100.0;
    let mut s = Setup::new(&beam, resolution);
    s.material = material.clone();
    s.cases = vec![case(on_face(&beam, 2, 1.0, load * DVec3::X, 24))];
    s.samples = vec![beam.at(DVec3::Z), beam.at(DVec3::X), beam.at(-DVec3::X)];
    let r = s.run();
    let bending = load * 0.5 * length * 0.5 * thickness / (width * thickness.powi(3) / 12.0);
    let tip = f64::from(r.cases[0].displacement[0][0]);
    [
        tip,
        timoshenko(&material, length, thickness, width, load, length),
        0.5 * (f64::from(r.cases[0].stress[2][2]) - f64::from(r.cases[0].stress[1][2])),
        bending,
    ]
}

#[test]
fn axial_bar_with_cut_cells_is_exact() {
    // section non multiple de la maille ; efforts aux points de Gauss de chaque facette, donc cohérents
    let bar = Block::new(DVec3::new(0.0, 0.0, 0.5), DVec3::new(0.13, 0.17, 1.0));
    let mut s = Setup::new(&bar, 20);
    s.material.poisson = 0.0;
    let cuts = |low: f64, high: f64, first: f64| {
        let mut c = vec![low];
        c.extend((0..10).map(|i| first + 0.05 * f64::from(i)).filter(|x| *x > low + 1e-9 && *x < high - 1e-9));
        c.push(high);
        c
    };
    let gauss = |c: &[f64]| -> Vec<(f64, f64)> {
        let g = 0.5 / 3f64.sqrt();
        c.windows(2).flat_map(|w| [-g, g].map(|t| (w[0] + (w[1] - w[0]) * (0.5 + t), 0.5 * (w[1] - w[0])))).collect()
    };
    let stress = 1e6;
    let xs = gauss(&cuts(-0.065, 0.065, -0.065));
    let ys = gauss(&cuts(-0.085, 0.085, -0.1));
    let forces = xs
        .iter()
        .flat_map(|&(x, wx)| {
            ys.iter().map(move |&(y, wy)| PointForce {
                position: DVec3::new(x, y, 1.0).as_vec3(),
                force: (stress * wx * wy * DVec3::Z).as_vec3(),
            })
        })
        .collect();
    s.cases = vec![case(forces)];
    s.samples = vec![bar.at(DVec3::Z), bar.at(DVec3::X), bar.at(DVec3::new(1.0, 1.0, 0.3)), bar.at(DVec3::new(-1.0, 0.2, -0.4))];
    let r = s.run();
    close("allongement", f64::from(r.cases[0].displacement[0][2]), stress / 200e9, 1e-3);
    for t in &r.cases[0].stress[1..] {
        close("contrainte axiale", f64::from(t[2]), stress, 2e-3);
        assert!([0, 1, 3, 4, 5].iter().all(|&k| f64::from(t[k]).abs() < 1e-3 * stress), "{t:?}");
    }
    close("masse", r.mass, 0.13 * 0.17 * 7800.0, 1e-3);
}

#[test]
fn cantilever_one_two_four_cells_thick() {
    for resolution in [20, 40, 80] {
        let [tip, tip_ref, stress, stress_ref] = cantilever(1.0, 0.05, 0.05, resolution, steel());
        close(&format!("flèche, {} élément(s)", resolution / 20), tip, tip_ref, 0.02);
        close("contrainte à mi-portée", stress, stress_ref, 0.04);
    }
}

#[test]
fn thin_plate_under_half_a_cell() {
    let mut material = steel();
    material.poisson = 0.0;
    for ratio in [0.4, 0.2] {
        let [tip, tip_ref, stress, stress_ref] = cantilever(1.0, ratio / 40.0, 0.2, 40, material.clone());
        close(&format!("plaque de {ratio} élément, flèche"), tip, tip_ref, 0.10);
        close("contrainte", stress, stress_ref, 0.10);
    }
}

#[test]
fn rotated_cantilever() {
    // environ 4 puis 5,5 éléments dans l'épaisseur
    for (degrees, resolution, bend, peak) in [
        (30.0f64, 72, 0.055, 0.05),
        (30.0, 100, 0.03, 0.03),
        (45.0, 100, 0.03, 0.05),
        (17.0, 72, 0.03, 0.03),
        (5.0, 24, 0.03, 0.03),
    ] {
        let (length, thickness, width, load) = (1.0, 0.05, 0.05, 100.0);
        let mut beam = Block::new(DVec3::new(0.0, 0.0, 0.5), DVec3::new(thickness, width, length));
        beam.rotation = DMat3::from_rotation_y(degrees.to_radians());
        let root = beam.at(-DVec3::Z);
        let mut s = Setup::new(&beam, resolution);
        s.supports =
            Supports::Fixed(vec![FixedRegion::Sphere { center: (root - beam.rotation.z_axis * 50.0).as_vec3(), radius: 50.05 }]);
        let across = beam.rotation.x_axis;
        s.cases = vec![case(on_face(&beam, 2, 1.0, load * across, 24))];
        // flèche du bout par rapport à la tangente au quart de la portée : indépendante de la position exacte de l'encastrement
        let line = [1.0, -0.5, -0.4, -0.6].map(|z| beam.at(z * DVec3::Z));
        s.samples = line.into_iter().chain([beam.at(DVec3::X), beam.at(-DVec3::X)]).collect();
        let r = s.run();
        let relative = |w: [f64; 4]| w[0] - w[1] - (w[2] - w[3]) / 0.1 * 0.75;
        let measured = relative(std::array::from_fn(|i| d(r.cases[0].displacement[i]).dot(across)));
        let expected = relative([1.0, 0.25, 0.3, 0.2].map(|z| timoshenko(&s.material, length, thickness, width, load, z)));
        close("masse", r.mass, 7800.0 * 0.0025, 2e-3);
        close(&format!("poutre à {degrees}°, flèche"), measured, expected, bend);
        let axis = beam.rotation.z_axis;
        let along = |[xx, yy, zz, xy, yz, zx]: [f32; 6]| {
            let m = DMat3::from_cols_array(&[xx, xy, zx, xy, yy, yz, zx, yz, zz].map(f64::from));
            axis.dot(m * axis)
        };
        let stress = 0.5 * (along(r.cases[0].stress[5]) - along(r.cases[0].stress[4]));
        close("contrainte", stress, load * 0.5 * 0.025 / (width * thickness.powi(3) / 12.0), peak);
    }
}

#[test]
fn self_weight_and_balance() {
    let bar = Block::new(DVec3::new(0.0, 0.0, 0.5), DVec3::new(0.11, 0.13, 1.0));
    let mut s = Setup::new(&bar, 30);
    s.material.poisson = 0.0;
    let mut weight = case(vec![]);
    weight.body_acceleration = DVec3::new(0.0, 0.0, -9.80665);
    let push = case(on_face(&bar, 0, 1.0, DVec3::new(3.0, -40.0, 12.0), 9));
    s.cases = vec![weight, push];
    s.samples = vec![bar.at(DVec3::Z), bar.at(DVec3::X)];
    let r = s.run();
    let expected = 7800.0 * 9.80665 / 200e9 / 2.0;
    close("tassement", -f64::from(r.cases[0].displacement[0][2]), expected, 2e-3);
    close("contrainte à mi-hauteur", -f64::from(r.cases[0].stress[1][2]), 7800.0 * 9.80665 * 0.5, 0.01);
    close("masse", r.mass, 0.11 * 0.13 * 7800.0, 1e-3);
    close("poids", -r.cases[0].applied_force.z, r.mass * 9.80665, 1e-9);
    assert!(r.cases[1].applied_force.distance(DVec3::new(3.0, -40.0, 12.0)) < 1e-5);
    for c in &r.cases {
        let gap = (c.applied_force + c.reaction_force).length() / c.applied_force.length();
        eprintln!("bilan {gap:.1e}");
        assert!(gap < 1e-6);
    }
}

#[test]
fn plate_with_a_hole() {
    let mut plate = Block::new(DVec3::new(0.0, 0.0, 1.0), DVec3::new(0.05, 1.0, 2.0));
    plate.hole = 0.1;
    let mut s = Setup::new(&plate, 100);
    let stress = 1e6;
    s.cases = vec![case(on_face(&plate, 2, 1.0, stress * 0.05 * DVec3::Z, 80))];
    s.samples = [-0.02, 0.0, 0.02].into_iter().flat_map(|x| [0.1, -0.1].map(|y| DVec3::new(x, y, 1.0))).collect();
    let r = s.run();
    assert!(r.singular.iter().all(|s| !s));
    let peak = r.cases[0].stress.iter().map(|t| f64::from(t[2])).sum::<f64>() / 6.0;
    // Heywood : Kt sur la section nette = 2 + (1 - d/W)³
    close("trou, contrainte de pointe", peak, stress * (2.0 + 0.8f64.powi(3)) / 0.8, 0.08);
    close("masse", r.mass, 7800.0 * 0.05 * (2.0 - std::f64::consts::PI * 0.01), 1e-3);
}

#[test]
fn hollow_sphere_under_internal_pressure() {
    let (a, b, p) = (0.5f64, 1.0f64, 1e6);
    let sphere = HollowSphere { inner: a, outer: b };
    let mut s = Setup::new(&sphere, 40);
    s.supports = Supports::FreeFlight;
    let spiral = |n: usize| {
        (0..n).map(move |i| {
            let z = 1.0 - (2 * i + 1) as f64 / n as f64;
            let angle = i as f64 * std::f64::consts::PI * (3.0 - 5f64.sqrt());
            let r = (1.0 - z * z).sqrt();
            DVec3::new(r * angle.cos(), r * angle.sin(), z)
        })
    };
    let n = 40_000;
    let force = p * 4.0 * std::f64::consts::PI * a * a / n as f64;
    s.cases = vec![case(spiral(n).map(|u| PointForce { position: (a * u).as_vec3(), force: (force * u).as_vec3() }).collect())];
    let probes: Vec<DVec3> = spiral(200).collect();
    s.samples = probes.iter().map(|u| a * u).chain(probes.iter().map(|u| b * u)).collect();
    let r = s.run();
    let mean = |range: std::ops::Range<usize>, f: &dyn Fn(usize, DVec3) -> f64| {
        let n = range.len() as f64;
        range.map(|i| f(i, probes[i % 200])).sum::<f64>() / n
    };
    let normal = |i: usize, u: DVec3| {
        let [xx, yy, zz, xy, yz, zx] = r.cases[0].stress[i].map(f64::from);
        u.dot(DMat3::from_cols_array(&[xx, xy, zx, xy, yy, yz, zx, yz, zz]) * u)
    };
    let hoop = |i: usize, u: DVec3| {
        let t = r.cases[0].stress[i];
        0.5 * (f64::from(t[0] + t[1] + t[2]) - normal(i, u))
    };
    let radial = |i: usize, u: DVec3| d(r.cases[0].displacement[i]).dot(u);
    let k = p * a.powi(3) / (b.powi(3) - a.powi(3));
    close("sphère, tangentielle dedans", mean(0..200, &hoop), k * (1.0 + 0.5 * (b / a).powi(3)), 0.05);
    close("sphère, tangentielle dehors", mean(200..400, &hoop), 1.5 * k, 0.03);
    close("sphère, radiale dedans", mean(0..200, &normal), -p, 0.10);
    let nu = 0.3;
    let expected = k / 200e9 * a * ((1.0 - 2.0 * nu) + (1.0 + nu) * 0.5 * (b / a).powi(3));
    close("sphère, gonflement dedans", mean(0..200, &radial), expected, 0.02);
    let worst = (200..400).map(|i| (hoop(i, probes[i % 200]) / (1.5 * k) - 1.0).abs()).fold(0.0, f64::max);
    eprintln!("écart local maximal dehors {:.1} %", 100.0 * worst);
    assert!(worst < 0.15);
    close("masse", r.mass, 7800.0 * 4.0 / 3.0 * std::f64::consts::PI * (1.0 - 0.125), 5e-3);
}

/// Poutre-caisson : peau seule (creuse), puis peau et cœur allégé.
#[test]
fn shell_box_beam() {
    let (length, side, load) = (1.0, 0.1, 100.0);
    for (thickness, infill, resolution) in
        [(0.01, 0.0, 60), (0.01, 0.0, 33), (0.004, 0.0, 60), (0.01, 0.4, 60), (0.0008, 0.0, 60), (0.0008, 0.03, 45)]
    {
        let beam = Block::new(DVec3::new(0.0, 0.0, 0.5), DVec3::new(side, side, length));
        let mut s = Setup::new(&beam, resolution);
        s.fill = Fill::Shell { thickness, infill };
        s.cases = vec![case(on_face(&beam, 2, 1.0, load * DVec3::X, 40))];
        s.samples = vec![beam.at(DVec3::Z * 0.8), beam.at(DVec3::X), beam.at(-DVec3::X)];
        let r = s.run();
        let inner: f64 = side - 2.0 * thickness;
        let (skin, core) = ((side.powi(4) - inner.powi(4)) / 12.0, inner.powi(4) / 12.0);
        let core_factor = infill * infill;
        let inertia = skin + core_factor * core;
        let shear = 200e9 / 2.6;
        // aire de cisaillement : les deux âmes portent presque tout l'effort tranchant (Cowper : 0,44 A environ)
        let area = 0.44 * (side * side - inner * inner) + 5.0 / 6.0 * core_factor * inner * inner;
        let z = 0.9 * length;
        let tip = load * (3.0 * length * z * z - z.powi(3)) / (6.0 * 200e9 * inertia) + load * z / (shear * area);
        close(&format!("caisson e = {thickness}, cœur {infill}, flèche"), f64::from(r.cases[0].displacement[0][0]), tip, 0.04);
        let stress = 0.5 * f64::from(r.cases[0].stress[2][2] - r.cases[0].stress[1][2]);
        close("contrainte de peau", stress, load * 0.5 * 0.5 * side / inertia, 0.06);
        let lid = thickness * inner * inner * 2.0;
        let hollow = side * side * length - inner * inner * length + lid;
        let mass = 7800.0 * (hollow + infill * (side * side * length - hollow));
        close("masse", r.mass, mass, 5e-3);
    }
}

/// Poutre libre, portance uniforme et masse concentrée au centre : le moment au centre vient de la seule inertie.
#[test]
fn free_beam_with_lift_and_central_mass() {
    let (span, side) = (2.0, 0.08);
    let wing = Block::new(DVec3::ZERO, DVec3::new(side, span, side));
    let body = Block::new(DVec3::ZERO, DVec3::new(0.4, side, 0.4));
    let shape = Pair(&wing, &body);
    let mut s = Setup::new(&shape, 100);
    s.supports = Supports::FreeFlight;
    let lift = 1000.0;
    let n = 400;
    let y = |i: usize| ((2 * i + 1) as f64 / n as f64 - 1.0) * 0.5 * span;
    let forces = (0..n)
        .map(|i| PointForce { position: DVec3::new(0.0, y(i), 0.04).as_vec3(), force: (lift / n as f64 * DVec3::Z).as_vec3() })
        .collect();
    s.cases =
        vec![case(forces), LoadCase { name: "chute".into(), forces: vec![], body_acceleration: DVec3::new(0.0, 0.0, -9.8) }];
    let quarter = 0.25 * span;
    s.samples = vec![
        DVec3::new(0.0, quarter, 0.04),
        DVec3::new(0.0, quarter, -0.04),
        DVec3::new(0.0, 0.5 * span, 0.0),
        DVec3::new(0.0, -0.5 * span, 0.0),
        DVec3::ZERO,
    ];
    let r = s.run();
    let c = &r.cases[0];
    let wing_line = 7800.0 * side * side;
    close("masse", r.mass, 7800.0 * side * (side * span + 0.4 * 0.4 - side * side), 1e-3);
    close("accélération", c.rigid_acceleration.z, lift / r.mass, 1e-6);
    assert!((c.applied_force + c.reaction_force).length() < 1e-6 * lift);
    // charge nette par mètre d'aile : portance moins inertie ; moment à y : q (b/2 - y)² / 2
    let net = lift / span - wing_line * lift / r.mass;
    let moment = net * (0.5 * span - quarter).powi(2) / 2.0;
    let stress = 0.5 * f64::from(c.stress[1][1] - c.stress[0][1]);
    close("vol libre, contrainte de flexion", stress, moment * 0.5 * side / (side.powi(4) / 12.0), 0.04);
    assert!((c.displacement[2][2] - c.displacement[3][2]).abs() < 1e-4 * c.displacement[2][2].abs());
    assert!(c.displacement[2][2] > 0.0 && c.displacement[4][2] < 0.0);
    // chute libre : aucune déformation
    assert!(r.cases[1].stress.iter().flatten().all(|s| *s == 0.0));
    close("chute libre", r.cases[1].rigid_acceleration.z, -9.8, 1e-9);
}
