//! Bout en bout sur des maillages triangulaires : composants qui se recouvrent, morceaux détachés, erreurs.

mod common;
use aero_fem::*;
use aero_geom::{Bvh, Progress, TriMesh};
use common::{case, close, d, steel};
use glam::{DVec3, Vec3};
use std::sync::Arc;

/// Ellipsoïde fermé (méridiens et parallèles), normales sortantes.
fn ellipsoid(center: Vec3, radii: Vec3, n: u32) -> TriMesh {
    let mut mesh = TriMesh::default();
    mesh.positions.push(center + radii * Vec3::NEG_Z);
    for i in 1..n {
        let (s, c) = (std::f32::consts::PI * i as f32 / n as f32).sin_cos();
        for j in 0..2 * n {
            let (sj, cj) = (std::f32::consts::PI * j as f32 / n as f32).sin_cos();
            mesh.positions.push(center + radii * Vec3::new(s * cj, s * sj, -c));
        }
    }
    mesh.positions.push(center + radii * Vec3::Z);
    let at = |i: u32, j: u32| 1 + (i - 1) * 2 * n + j % (2 * n);
    let top = 1 + (n - 1) * 2 * n;
    for j in 0..2 * n {
        mesh.triangles.push([0, at(1, j + 1), at(1, j)]);
        mesh.triangles.push([top, at(n - 1, j), at(n - 1, j + 1)]);
        for i in 1..n - 1 {
            mesh.triangles.push([at(i, j), at(i, j + 1), at(i + 1, j + 1)]);
            mesh.triangles.push([at(i, j), at(i + 1, j + 1), at(i + 1, j)]);
        }
    }
    mesh
}

/// Fuselage, aile élancée et empennage qui se recouvrent, comme un STL assemblé sans union.
fn airplane() -> TriMesh {
    let mut mesh = ellipsoid(Vec3::ZERO, Vec3::new(0.6, 0.07, 0.07), 48);
    mesh.append(&ellipsoid(Vec3::new(-0.05, 0.0, 0.03), Vec3::new(0.1, 0.8, 0.012), 64));
    mesh.append(&ellipsoid(Vec3::new(0.52, 0.0, 0.02), Vec3::new(0.05, 0.25, 0.007), 48));
    mesh.append(&ellipsoid(Vec3::new(0.52, 0.0, 0.1), Vec3::new(0.05, 0.007, 0.1), 48));
    mesh
}

/// Pression uniforme sur l'intrados (triangles tournés vers le bas), résultante `lift`.
fn lift_forces(mesh: &TriMesh, lift: f64) -> Vec<PointForce> {
    let down: Vec<usize> = (0..mesh.triangles.len()).filter(|&t| mesh.area_vector(t).z < 0.0).collect();
    let area: f32 = down.iter().map(|&t| -mesh.area_vector(t).z).sum();
    let force = |&t: &usize| PointForce {
        position: mesh.triangle(t).iter().sum::<Vec3>() / 3.0,
        force: Vec3::Z * (lift as f32 * -mesh.area_vector(t).z / area),
    };
    down.iter().map(force).collect()
}

fn aluminium() -> Material {
    material_library().into_iter().find(|m| m.name.contains("6061")).unwrap()
}

fn gravity() -> LoadCase {
    LoadCase { name: "pesanteur".into(), forces: vec![], body_acceleration: DVec3::new(0.0, 0.0, -9.80665) }
}

fn input<'a>(bvh: &'a Bvh, samples: &'a [Vec3], supports: Supports, cases: Vec<LoadCase>, resolution: u32) -> FemInput<'a> {
    FemInput { bvh, material: aluminium(), fill: Fill::Solid, infill_exponent: 2.0, supports, cases, resolution, samples }
}

fn report(what: &str, r: &FemResult) {
    let iterations: Vec<usize> = r.cases.iter().map(|c| c.iterations).collect();
    eprintln!(
        "{what} : {} éléments, {} nœuds, {iterations:?} itérations, {:.2} s, {:?}",
        r.elements, r.nodes, r.seconds, r.warnings
    );
    for c in &r.cases {
        assert!(c.relative_residual <= 1e-8);
        let scale = c.applied_force.length().max(1e-12);
        assert!((c.applied_force + c.reaction_force).length() < 1e-6 * scale);
    }
}

fn fuselage_clamp() -> Supports {
    Supports::Fixed(vec![FixedRegion::Sphere { center: Vec3::new(-0.05, 0.0, 0.0), radius: 0.06 }])
}

#[test]
fn overlapping_airplane_clamped_and_free() {
    let mesh = Arc::new(airplane());
    let bvh = Bvh::build(mesh.clone());
    let cases = vec![case(lift_forces(&mesh, 200.0)), gravity()];
    let progress = Progress::new();
    let clamped = solve(&input(&bvh, &mesh.positions, fuselage_clamp(), cases.clone(), 160), &progress).unwrap();
    report("avion encastré", &clamped);
    let free = solve(&input(&bvh, &mesh.positions, Supports::FreeFlight, cases, 160), &progress).unwrap();
    report("avion libre", &free);
    close("accélération libre", free.cases[0].rigid_acceleration.z, 200.0 / free.mass, 1e-4);
    close("chute libre", free.cases[1].rigid_acceleration.z, -9.80665, 1e-9);
    // symétrie gauche-droite de l'aile
    let tip = |r: &FemResult, side: f32| {
        let i = (0..mesh.positions.len())
            .max_by(|&a, &b| (side * mesh.positions[a].y).total_cmp(&(side * mesh.positions[b].y)))
            .unwrap();
        d(r.cases[0].displacement[i]).z
    };
    close("symétrie encastré", tip(&clamped, 1.0), tip(&clamped, -1.0), 1e-3);
    close("symétrie libre", tip(&free, 1.0), tip(&free, -1.0), 1e-3);
    // les efforts d'air répartis ne créent aucune zone singulière
    assert!(free.singular.iter().all(|s| !s));
    let combined = combine(&clamped, &[1.0, 1.0], &aluminium());
    assert!(combined.safety_factor > 1.0 && combined.max_von_mises <= combined.max_von_mises_raw);
}

#[test]
fn mass_properties_of_a_sphere_mesh() {
    let mesh = Arc::new(ellipsoid(Vec3::new(0.3, -0.1, 0.5), Vec3::splat(0.2), 64));
    let volume: f64 = (0..mesh.triangles.len())
        .map(|t| {
            let [a, b, c] = mesh.triangle(t).map(|p| p.as_dvec3());
            a.cross(b).dot(c) / 6.0
        })
        .sum();
    let bvh = Bvh::build(mesh.clone());
    let r = solve(&input(&bvh, &[], Supports::FreeFlight, vec![], 25), &Progress::new()).unwrap();
    close("masse", r.mass, 2700.0 * volume, 2e-4);
    assert!(r.center_of_mass.distance(DVec3::new(0.3, -0.1, 0.5)) < 1e-4);
    for i in 0..3 {
        close("inertie", r.inertia.col(i)[i], 0.4 * r.mass * 0.04, 5e-3);
        assert!(r.inertia.col(i)[(i + 1) % 3].abs() < 1e-3 * r.inertia.col(i)[i]);
    }
}

#[test]
fn detached_pieces_are_dropped_with_a_warning() {
    let mut mesh = ellipsoid(Vec3::new(0.0, 0.0, 0.5), Vec3::splat(0.5), 24);
    mesh.append(&ellipsoid(Vec3::new(2.0, 0.0, 0.5), Vec3::splat(0.2), 16));
    let far = mesh.positions.len() - 1;
    let mesh = Arc::new(mesh);
    let bvh = Bvh::build(mesh.clone());
    let loads = vec![LoadCase {
        name: "vent".into(),
        forces: vec![
            PointForce { position: Vec3::new(-0.5, 0.0, 0.5), force: Vec3::X },
            PointForce { position: Vec3::new(2.0, 0.0, 0.7), force: Vec3::X },
        ],
        body_acceleration: DVec3::ZERO,
    }];
    for supports in [Supports::FreeFlight, Supports::Fixed(vec![FixedRegion::Below { z: 0.1 }])] {
        let r = solve(&input(&bvh, &mesh.positions, supports.clone(), loads.clone(), 60), &Progress::new()).unwrap();
        report("deux morceaux", &r);
        close("masse gardée", r.mass, 2700.0 * 4.0 / 3.0 * std::f64::consts::PI * 0.125, 0.01);
        assert!((r.cases[0].applied_force - DVec3::X).length() < 1e-6);
        assert!(r.warnings.iter().any(|w| w.contains("1 morceau(x)")) && r.warnings.iter().any(|w| w.contains("ignorée")));
        assert!(r.singular[far] && r.cases[0].stress[far] == [0.0; 6]);
        // la force isolée est concentrée : le point le plus proche est marqué
        let near = (0..mesh.positions.len()).min_by(|&a, &b| mesh.positions[a].x.total_cmp(&mesh.positions[b].x)).unwrap();
        assert!(r.singular[near]);
    }
}

#[test]
fn superposition_and_combination() {
    let mesh = Arc::new(ellipsoid(Vec3::new(0.0, 0.0, 0.5), Vec3::new(0.1, 0.2, 0.5), 32));
    let bvh = Bvh::build(mesh.clone());
    let clamp = Supports::Fixed(vec![FixedRegion::Below { z: 0.2 }]);
    let push =
        |factor: f32| lift_forces(&mesh, 100.0).into_iter().map(move |f| PointForce { force: Vec3::X * factor * f.force.z, ..f });
    let both =
        LoadCase { name: "ensemble".into(), forces: push(2.0).collect(), body_acceleration: 3.0 * gravity().body_acceleration };
    let cases = vec![case(push(1.0).collect()), gravity(), both];
    let r = solve(&input(&bvh, &mesh.positions, clamp, cases, 40), &Progress::new()).unwrap();
    report("superposition", &r);
    let sum = combine(&r, &[2.0, 3.0, 0.0], &steel());
    let direct = combine(&r, &[0.0, 0.0, 1.0], &steel());
    close("superposition, contrainte", sum.max_von_mises.into(), direct.max_von_mises.into(), 1e-4);
    close("superposition, déplacement", sum.max_displacement.into(), direct.max_displacement.into(), 1e-4);
    assert_eq!(direct.max_von_mises_at, sum.max_von_mises_at);
    assert!(!r.singular[direct.max_von_mises_at]);
    close("coefficient de sécurité", direct.safety_factor.into(), 250e6 / f64::from(direct.max_von_mises), 1e-6);
    let nothing = combine(&r, &[], &steel());
    assert!(nothing.max_von_mises == 0.0 && nothing.safety_factor.is_infinite());
}

#[test]
fn combination_is_fast_enough_for_a_slider() {
    let n = 200_000;
    let one = |name: &str| CaseResult {
        name: name.into(),
        displacement: vec![[1e-3, 0.0, 0.0]; n],
        stress: vec![[3e6, 0.0, 0.0, 4e6, 0.0, 0.0]; n],
        applied_force: DVec3::ZERO,
        reaction_force: DVec3::ZERO,
        rigid_acceleration: DVec3::ZERO,
        rigid_angular_acceleration: DVec3::ZERO,
        iterations: 0,
        relative_residual: 0.0,
    };
    let r = FemResult {
        cases: ["a", "b", "c"].map(one).to_vec(),
        mass: 1.0,
        center_of_mass: DVec3::ZERO,
        inertia: glam::DMat3::IDENTITY,
        elements: 0,
        nodes: 0,
        element_size: 1.0,
        singular: vec![false; n],
        warnings: vec![],
        seconds: 0.0,
    };
    combine(&r, &[1.0, 1.0, -1.0], &steel());
    let clock = std::time::Instant::now();
    let c = combine(&r, &[1.0, 1.0, -1.0], &steel());
    let elapsed = clock.elapsed();
    eprintln!("combinaison de 3 cas, {n} points : {:.1} ms", 1e3 * elapsed.as_secs_f64());
    // von Mises de (σ, τ) = √(σ² + 3 τ²)
    close("von Mises", c.max_von_mises.into(), (9f64 + 48.0).sqrt() * 1e6, 1e-6);
    assert!(elapsed.as_millis() < 100);
}

#[test]
fn bad_settings_are_explained() {
    let mesh = Arc::new(ellipsoid(Vec3::new(0.0, 0.0, 0.5), Vec3::splat(0.5), 16));
    let bvh = Bvh::build(mesh.clone());
    let fails = |change: &dyn Fn(&mut FemInput), expected: &str| {
        let mut i = input(&bvh, &[], Supports::FreeFlight, vec![gravity()], 20);
        change(&mut i);
        let message = solve(&i, &Progress::new()).unwrap_err().to_string();
        eprintln!("{message}");
        assert!(message.contains(expected), "{message}");
    };
    fails(&|i| i.supports = Supports::Fixed(vec![FixedRegion::Below { z: -1.0 }]), "Aucune attache");
    fails(&|i| i.supports = Supports::Fixed(vec![]), "Aucune attache");
    fails(&|i| i.supports = Supports::Fixed(vec![FixedRegion::Below { z: 5.0 }]), "Tout l'objet");
    fails(&|i| i.resolution = 400, "trop fine");
    fails(&|i| i.resolution = u32::MAX, "trop fine");
    fails(&|i| i.resolution = 0, "résolution");
    fails(&|i| i.material.young = f64::NAN, "module d'Young");
    fails(&|i| i.fill = Fill::Shell { thickness: 0.0, infill: 0.0 }, "épaisseur");
    let empty = Bvh::build(Arc::new(TriMesh::default()));
    let error = solve(&input(&empty, &[], Supports::FreeFlight, vec![], 20), &Progress::new()).unwrap_err();
    assert!(error.to_string().contains("vide"));

    let progress = Progress::new();
    progress.cancel();
    assert!(solve(&input(&bvh, &[], Supports::FreeFlight, vec![gravity()], 20), &progress).is_err());
}

/// Une attache ponctuelle plus petite qu'un élément tient quand même l'objet.
#[test]
fn small_clamp_still_holds() {
    let mesh = Arc::new(ellipsoid(Vec3::new(0.0, 0.0, 0.5), Vec3::splat(0.5), 16));
    let bvh = Bvh::build(mesh.clone());
    let clamp = Supports::Fixed(vec![FixedRegion::Sphere { center: Vec3::new(0.0, 0.0, 0.001), radius: 1e-4 }]);
    report("petite attache", &solve(&input(&bvh, &mesh.positions, clamp, vec![gravity()], 20), &Progress::new()).unwrap());
}
