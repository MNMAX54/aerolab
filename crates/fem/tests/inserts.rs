//! Renfort d'une autre matière noyé dans la pièce.

use aero_fem::*;
use aero_geom::{Bvh, Progress, samples::cuboid};
use glam::{Affine3A, DVec3, Vec3};
use std::sync::Arc;

/// Poutre souple de section 1 x 1 avec une barre raide de section 0,5 x 0,5 au centre : les raideurs de flexion s'ajoutent.
#[test]
fn stiff_bar_inside_a_soft_beam_bends_with_it() {
    let at = |size: Vec3| {
        let move_up = Affine3A::from_translation(Vec3::new(0.0, 0.0, size.z * 0.5));
        Bvh::build(Arc::new(cuboid(size).transformed(&move_up)))
    };
    let (beam, bar) = (at(Vec3::new(1.0, 1.0, 12.0)), at(Vec3::new(0.5, 0.5, 12.0)));
    let soft = Material {
        name: "souple".into(),
        young: 1e9,
        poisson: 0.3,
        density: 1000.0,
        yield_strength: 1e7,
        ultimate_strength: 1e7,
    };
    let stiff = Material { name: "raide".into(), young: 5e10, density: 1600.0, ..soft.clone() };
    let tip = [Vec3::new(0.0, 0.0, 12.0)];
    let input = FemInput {
        bvh: &beam,
        material: soft.clone(),
        fill: Fill::Solid,
        infill_exponent: 2.0,
        supports: Supports::Fixed(vec![FixedRegion::Below { z: 1e-3 }]),
        cases: vec![LoadCase {
            name: "bout".into(),
            forces: vec![PointForce { position: tip[0], force: Vec3::X * 100.0 }],
            body_acceleration: DVec3::ZERO,
        }],
        resolution: 72,
        samples: &tip,
    };
    let run = |inserts: &[Insert]| {
        let r = solve_with_inserts(&input, inserts, &Progress::new()).unwrap();
        (f64::from(r.cases[0].displacement[0][0]), r.mass)
    };
    let ((alone, light), (reinforced, heavy)) = (run(&[]), run(&[Insert { bvh: &bar, material: &stiff }]));
    // la barre remplace la matière souple : 12 m³ à 1000 kg/m³, dont 3 m³ passent à 1600
    assert!((light / 12_000.0 - 1.0).abs() < 1e-3 && (heavy / 13_800.0 - 1.0).abs() < 1e-3, "masses {light} et {heavy}");
    let expected = 1.0 / (1.0 + 49.0 * 0.5f64.powi(4));
    assert!((reinforced / alone / expected - 1.0).abs() < 0.06, "rapport {:.4}, attendu {expected:.4}", reinforced / alone);
}
