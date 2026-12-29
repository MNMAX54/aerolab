//! Bout en bout sur les modèles d'exemple : vrai maillage, vraie recherche de paroi, points de mesure de l'affichage.

mod common;
use aero_fem::*;
use aero_geom::samples::{Sample, cuboid, icosphere};
use aero_geom::{Bvh, Progress, TriMesh, mass_properties, refine_for_display};
use common::{case, close, d, on_face, steel};
use glam::{Affine3A, DVec3, Vec3};
use std::sync::Arc;

fn aluminium() -> Material {
    material_library().into_iter().find(|m| m.name.contains("6061")).unwrap()
}

/// Dépression sur l'extrados et surpression sur l'intrados : une force verticale par triangle, résultante `lift`.
fn lift_forces(mesh: &TriMesh, lift: f32) -> Vec<PointForce> {
    let area: f32 = (0..mesh.triangles.len()).map(|t| mesh.area_vector(t).z.abs()).sum();
    let force = |t: usize| PointForce {
        position: mesh.triangle(t).iter().sum::<Vec3>() / 3.0,
        force: Vec3::Z * (lift * mesh.area_vector(t).z.abs() / area),
    };
    (0..mesh.triangles.len()).map(force).collect()
}

fn gravity() -> LoadCase {
    LoadCase { name: "pesanteur".into(), forces: vec![], body_acceleration: DVec3::new(0.0, 0.0, -9.80665) }
}

fn report(what: &str, r: &FemResult) {
    let iterations: Vec<usize> = r.cases.iter().map(|c| c.iterations).collect();
    eprintln!(
        "{what} : {} éléments, {} nœuds, {iterations:?} itérations, {:.2} s, {:?}",
        r.elements, r.nodes, r.seconds, r.warnings
    );
    for c in &r.cases {
        assert!(c.relative_residual <= 1e-8, "{what}");
        assert!((c.applied_force + c.reaction_force).length() < 1e-6 * c.applied_force.length().max(1e-12), "{what}");
        assert!(c.stress.iter().flatten().all(|s| s.is_finite()) && c.displacement.iter().flatten().all(|u| u.is_finite()));
    }
}

/// Avion encastré au fuselage puis libre, plein puis en coque. `resolution` éléments en longueur.
fn airplane(resolution: u32, fills: &[Fill]) {
    let mesh = Sample::Airplane.build();
    let size = mesh.aabb().size();
    let display = refine_for_display(&mesh, size.max_element() / 150.0, 150_000).mesh;
    let bvh = Bvh::build(Arc::new(mesh.clone()));
    let center = mass_properties(&mesh).centroid.as_vec3();
    let weight = 9.80665 * 2700.0 * mass_properties(&mesh).volume;
    let clamp = Supports::Fixed(vec![FixedRegion::Sphere { center, radius: 0.06 * size.max_element() }]);
    for &fill in fills {
        for (what, supports) in [("encastré", clamp.clone()), ("libre", Supports::FreeFlight)] {
            let input = FemInput {
                bvh: &bvh,
                material: aluminium(),
                fill,
                infill_exponent: 2.0,
                supports,
                cases: vec![case(lift_forces(&display, 3.0 * weight as f32)), gravity()],
                resolution,
                samples: &display.positions,
            };
            let r = solve(&input, &Progress::new()).unwrap();
            report(&format!("avion {what}, {fill:?}"), &r);
            let c = combine(&r, &[1.0, 1.0], &input.material);
            eprintln!(
                "  masse {:.3} kg, contrainte max {:.3e} Pa en {:?} (brute {:.3e}), déplacement max {:.3e} m, {} points singuliers sur {}",
                r.mass,
                c.max_von_mises,
                display.positions[c.max_von_mises_at],
                c.max_von_mises_raw,
                c.max_displacement,
                r.singular.iter().filter(|s| **s).count(),
                r.singular.len()
            );
            if input.supports == Supports::FreeFlight {
                assert!(r.singular.iter().all(|s| !s), "les efforts d'air répartis ne sont pas concentrés");
            }
        }
    }
}

#[test]
fn airplane_clamped_and_free() {
    let shell =
        |infill| Fill::Shell { thickness: 0.004 * f64::from(Sample::Airplane.build().aabb().size().max_element()), infill };
    airplane(120, &[Fill::Solid, shell(0.0), shell(0.2)]);
}

/// `RESOLUTION=300 cargo test --release -p aero_fem --test samples -- --ignored --nocapture`
#[test]
#[ignore = "mesure de temps"]
fn airplane_timing() {
    airplane(std::env::var("RESOLUTION").ok().and_then(|r| r.parse().ok()).unwrap_or(200), &[Fill::Solid]);
}

/// Tous les exemples passent, en vol libre, avec la masse du maillage quand il est fait d'un seul volume.
#[test]
fn every_sample_solves_in_free_flight() {
    for sample in Sample::ALL {
        let mesh = Arc::new(sample.build());
        let bvh = Bvh::build(mesh.clone());
        let input = FemInput {
            bvh: &bvh,
            material: aluminium(),
            fill: Fill::Solid,
            infill_exponent: 2.0,
            supports: Supports::FreeFlight,
            cases: vec![case(lift_forces(&mesh, 10.0))],
            resolution: 70,
            samples: &mesh.positions,
        };
        let r = solve(&input, &Progress::new()).unwrap();
        report(&format!("{sample:?}"), &r);
        eprintln!("  masse {:.4} kg, volume du maillage x densité {:.4} kg", r.mass, 2700.0 * mass_properties(&mesh).volume);
        if matches!(sample, Sample::Wing | Sample::Sphere | Sample::Cube) {
            close("masse", r.mass, 2700.0 * mass_properties(&mesh).volume, 5e-3);
        }
    }
}

/// Coque sphérique : la frontière intérieure vient de la recherche de paroi du maillage.
#[test]
fn spherical_shell_mass() {
    let mesh = Arc::new(icosphere(0.5, 5));
    let bvh = Bvh::build(mesh.clone());
    for (thickness, infill) in [(0.05, 0.0), (0.02, 0.0), (0.05, 0.3)] {
        let input = FemInput {
            bvh: &bvh,
            material: steel(),
            fill: Fill::Shell { thickness, infill },
            infill_exponent: 2.0,
            supports: Supports::FreeFlight,
            cases: vec![],
            resolution: 40,
            samples: &[],
        };
        let r = solve(&input, &Progress::new()).unwrap();
        let ball = |r: f64| 4.0 / 3.0 * std::f64::consts::PI * r.powi(3);
        let outer = mass_properties(&mesh).volume;
        close("masse de coque", r.mass, 7800.0 * (outer - (1.0 - infill) * ball(0.5 - thickness)), 5e-3);
    }
}

/// Le même porte-à-faux qu'avec les formes analytiques, par un maillage : flèche de Timoshenko.
#[test]
fn cantilever_mesh() {
    let size = Vec3::new(0.05, 0.06, 1.0);
    let mesh = Arc::new(cuboid(size).transformed(&Affine3A::from_translation(Vec3::new(0.0, 0.0, 0.5))));
    let bvh = Bvh::build(mesh);
    let block = common::Block::new(DVec3::new(0.0, 0.0, 0.5), size.as_dvec3());
    let load = 100.0;
    let input = FemInput {
        bvh: &bvh,
        material: steel(),
        fill: Fill::Solid,
        infill_exponent: 2.0,
        supports: Supports::Fixed(vec![FixedRegion::Below { z: 0.0 }]),
        cases: vec![case(on_face(&block, 2, 1.0, load * DVec3::X, 24))],
        resolution: 50,
        samples: &[Vec3::new(0.0, 0.0, 1.0)],
    };
    let r = solve(&input, &Progress::new()).unwrap();
    let (e, inertia) = (200e9, 0.06 * 0.05f64.powi(3) / 12.0);
    let expected = load / (3.0 * e * inertia) + load / (5.0 / 6.0 * e / 2.6 * 0.05 * 0.06);
    close("flèche par maillage", d(r.cases[0].displacement[0]).x, expected, 0.02);
}
