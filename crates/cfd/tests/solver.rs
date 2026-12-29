//! Tests du solveur sur formes analytiques (GPU requis).

use aero_cfd::*;
use aero_geom::{Progress, TriMesh, samples};
use glam::{Affine3A, DVec3, Vec3};
use std::sync::{Arc, LazyLock};

static GPU: LazyLock<Gpu> = LazyLock::new(|| Gpu::headless().expect("GPU"));

/// Multiplie les durées maximales : `AEROLAB_PATIENCE=6` quand un autre programme occupe déjà la carte graphique.
fn patience() -> u64 {
    std::env::var("AEROLAB_PATIENCE").ok().and_then(|p| p.parse().ok()).unwrap_or(1).max(1)
}

fn case(half: Vec3, re: f64, ground: Ground) -> CaseSetup {
    let (speed, density) = (10.0, 1.2);
    let fluid = Fluid { viscosity: density * speed / re, density, ..Fluid::air_at(0.0, 0.0) };
    let up = if ground == Ground::None { Vec3::ZERO } else { Vec3::Z };
    CaseSetup {
        mesh: Arc::new(analytic::bounding_mesh(up - half, up + half)),
        flow: FlowConditions { speed, fluid },
        ground,
        quality: Quality::Preview,
        boundary_layer: BoundaryLayer::Auto,
        moment_point: up.as_dvec3(),
    }
}

/// Sans freinage de l'objet (rampe infinie), tout avance avec le vent : aucune force, champ rigoureusement uniforme.
/// Un défaut de raccord entre grilles, de paroi mobile ou de sol défilant se verrait ici.
#[test]
fn uniform_wind_crosses_nested_grids_untouched() {
    for ground in [Ground::None, Ground::Moving] {
        let c = case(Vec3::splat(0.5), 1e4, ground);
        let center = c.moment_point;
        let p = prepare_with(&c, &Progress::new(), |s| Ok(analytic::voxelize(s, |p| (p - center).length() - 0.5))).unwrap();
        let mut sim = Simulation::with_numerics(&GPU, p, Numerics { ramp: 1e12, ..Default::default() }).unwrap();
        let batch = sim.submit(sim.updates_per_cycle() * 12);
        let loads = sim.collect(batch).unwrap();
        let scale = c.flow.dynamic_pressure();
        let worst = loads.iter().map(|(_, l)| l.force.length() / scale).fold(0.0, f64::max);
        assert!(worst < 2e-3, "force parasite {worst:e} ({ground:?})");
        for (spec, field) in sim.read_field(VisMode::Instant).unwrap() {
            // vitesse exactement nulle : intérieur de l'objet
            let fluid = field.iter().filter(|v| v[0] != 0.0);
            let off = fluid.map(|v| (v[0] - 1.0).abs().max(v[1].abs()).max(v[2].abs())).fold(0.0, f32::max);
            assert!(off < 1e-3, "h = {}, écart de vitesse {off:e}", spec.h);
        }
    }
}

/// Une sphère vue de face ne doit subir ni portance ni force latérale, et sa traînée à Re = 100 est connue (1,09).
#[test]
fn sphere_at_re_100_matches_reference_drag() {
    let c = case(Vec3::splat(0.5), 100.0, Ground::None);
    let p = prepare_with(&c, &Progress::new(), |s| Ok(analytic::voxelize(s, |p| p.length() - 0.5))).unwrap();
    let mut sim = Simulation::new(&GPU, p).unwrap();
    let reference = Reference { area: std::f64::consts::PI / 4.0, length: 1.0 };
    let mut last = Coefficients::default();
    while sim.t_star() < 6.0 {
        let batch = sim.submit(sim.updates_per_cycle() * 16);
        if let Some((_, l)) = sim.collect(batch).unwrap().last() {
            last = Coefficients::new(l, &c.flow, &reference);
        }
    }
    // à t* = 6 la traînée est encore 1,5 % au-dessus de sa valeur finale
    assert!((last.cx - 1.10).abs() < 0.04, "{last:?}");
    assert!(last.cy.abs() < 1e-3 && last.cz.abs() < 1e-3 && last.cm.abs() < 1e-3, "{last:?}");
}

/// Traînée et portance moyennes d'un vrai maillage, rapportées à `area`, après `lengths` longueurs.
fn coefficients(mesh: TriMesh, alpha_deg: f32, area: f64, lengths: f64) -> Coefficients {
    let mut c = case(Vec3::ONE, 3e6, Ground::None);
    c.mesh = Arc::new(mesh.transformed(&Affine3A::from_rotation_y(alpha_deg.to_radians())));
    c.boundary_layer = BoundaryLayer::Turbulent;
    let mut sim = Simulation::new(&GPU, prepare(&c, &Progress::new()).unwrap()).unwrap();
    let mut loads = Vec::new();
    while sim.t_star() < lengths {
        let late = sim.t_star() > 0.6 * lengths;
        let batch = sim.submit(sim.updates_per_cycle() * 16);
        let samples = sim.collect(batch).unwrap();
        loads.extend(samples.into_iter().filter(|_| late).map(|(_, l)| l));
    }
    let force = loads.iter().map(|l| l.force).sum::<DVec3>() / loads.len() as f64;
    Coefficients::new(&Loads { force, ..Default::default() }, &c.flow, &Reference { area, length: 1.0 })
}

/// Feuille d'épaisseur nulle, allongement 6 : bien plus mince qu'une cellule, elle doit porter comme l'annonce la ligne portante.
/// Ce test a échoué tant que l'air glissait à travers la paroi près des bords.
#[test]
fn thin_sheet_lifts_like_theory() {
    let sheet = TriMesh {
        positions: [(-0.25, -3.0), (0.75, -3.0), (0.75, 3.0), (-0.25, 3.0)].map(|(x, y)| Vec3::new(x, y, 0.0)).into(),
        triangles: vec![[0, 1, 2], [0, 2, 3]],
    };
    let c = coefficients(sheet, 2.0, 6.0, 5.0);
    let theory = 2.0 * std::f64::consts::PI * 2f64.to_radians() / (1.0 + 2.0 * 1.05 / 6.0);
    // à t* = 5 la portance atteint environ 87 % de sa valeur finale (démarrage de Wagner)
    assert!(c.cz > 0.78 * theory && c.cz < 1.05 * theory, "Cz = {:.3}, théorie {theory:.3}", c.cz);
    assert!(c.cx > 0.0 && c.cx < 0.03, "Cx = {:.4}", c.cx);
}

/// Aile NACA 0012 d'allongement 6 à 8° : 0,59 à 0,62 en soufflerie (NACA). Bord de fuite plus fin qu'une cellule, nez arrondi.
#[test]
fn wing_lift_matches_wind_tunnel_data() {
    let wing = samples::wing(&samples::WingSpec {
        naca: 12,
        root_chord: 1.0,
        tip_chord: 1.0,
        span: 6.0,
        sweep_deg: 0.0,
        dihedral_deg: 0.0,
        chord_points: 60,
        span_sections: 20,
    });
    let c = coefficients(wing, 8.0, 6.0, 6.0);
    assert!((0.50..0.66).contains(&c.cz), "Cz = {:.3}", c.cz);
    assert!((0.02..0.06).contains(&c.cx), "Cx = {:.4}", c.cx);
}

/// Les charges de paroi moyennes redonnent l'effort total, et le fil de simulation répond à ses ordres.
#[test]
fn runner_reports_and_wall_loads_add_up() {
    let c = case(Vec3::splat(0.5), 1e5, Ground::None);
    let p = prepare_with(&c, &Progress::new(), |s| Ok(analytic::voxelize(s, |p| p.length() - 0.5))).unwrap();
    let sim = SimHandle::spawn(&GPU, p).unwrap();
    sim.set_gpu_budget_ms(30.0);
    let probes: Vec<Probe> =
        [Vec3::NEG_X, Vec3::Y, Vec3::X].map(|n| Probe { position: (n * 0.5).into(), normal: n.into() }).into();
    sim.set_probes(Arc::new(probes)).unwrap();
    let start = std::time::Instant::now();
    let snap = loop {
        let s = sim.snapshot();
        assert!(!matches!(s.state, SimState::Failed(_)), "{:?}", s.state);
        if s.mean.is_some_and(|m| m.window > 1.0) || start.elapsed().as_secs() > 50 * patience() {
            break s;
        }
        std::thread::sleep(std::time::Duration::from_millis(50));
    };
    sim.set_running(false);
    let loads = sim.read_wall_loads().unwrap();
    let total: DVec3 = loads.iter().map(|(_, f)| f.as_dvec3()).sum();
    let mean = snap.mean.expect("moyenne disponible").loads.force;
    assert!((total - mean).length() < 0.15 * mean.length(), "{total:?} contre {mean:?}");
    assert!(loads.iter().all(|(p, _)| (p.length() - 0.5).abs() < 0.01), "points hors de la surface");
    let cp = sim.read_probes().unwrap();
    assert!((cp[0][0] - 1.0).abs() < 0.12, "pression d'arrêt : Cp = {}", cp[0][0]);
    assert!(cp[1][0] < -0.4, "dépression sur le flanc : Cp = {}", cp[1][0]);
}
