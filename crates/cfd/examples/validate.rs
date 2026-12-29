//! Validation sur de vrais maillages, par le même chemin que l'application.
//! `validate <qualité 0..3> [filtre...]` ; ex. `validate 1 sphere ahmed`.
use aero_cfd::*;
use aero_geom::{Progress, TriMesh, projected_area, samples};
use glam::{Affine3A, DVec3, Quat, Vec3};
use std::sync::Arc;
use std::time::{Duration, Instant};

struct Case {
    name: String,
    mesh: TriMesh,
    speed: f64,
    /// Reynolds et longueur sur laquelle il est défini
    re: (f64, f64),
    ground: Ground,
    layer: BoundaryLayer,
    /// `None` = surface frontale
    area: Option<f64>,
    /// Valeurs publiées de Cx et Cz
    cx: Option<(f64, f64)>,
    cz: Option<(f64, f64)>,
}

fn cases() -> Vec<Case> {
    let mut out = Vec::new();
    let mut add = |name: &str, mesh: TriMesh, re: (f64, f64), cx: (f64, f64)| {
        let layer = BoundaryLayer::Auto;
        out.push(Case {
            name: name.into(),
            mesh,
            speed: 20.0,
            re,
            ground: Ground::None,
            layer,
            area: None,
            cx: Some(cx),
            cz: Some((0.0, 0.0)),
        });
    };
    let ball = samples::icosphere(0.5, 5);
    add("sphere Re 100", ball.clone(), (100.0, 1.0), (1.08, 1.10));
    add("sphere Re 1000", ball.clone(), (1e3, 1.0), (0.46, 0.48));
    add("sphere Re 1e4 (laminaire)", ball.clone(), (1e4, 1.0), (0.39, 0.42));
    add("sphere Re 1e5 (laminaire)", ball.clone(), (1e5, 1.0), (0.47, 0.51));
    add("sphere Re 1e6 (turbulent)", ball, (1e6, 1.0), (0.10, 0.20));
    add("cube", samples::cuboid(Vec3::ONE), (1e5, 1.0), (1.05, 1.05));
    add("plaque carree", samples::cuboid(Vec3::new(0.05, 1.0, 1.0)), (1e5, 1.0), (1.12, 1.18));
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
    // NACA 0012, allongement 6 : 0,074 à 0,078 par degré ; Cx = 0,007 à 0,010 + traînée induite
    for alpha in [0.0f64, 4.0, 8.0, 12.0] {
        let turn = Affine3A::from_quat(Quat::from_rotation_y(alpha.to_radians() as f32));
        let induced = |cz: f64| cz * cz / (std::f64::consts::PI * 6.0 * 0.9);
        let cz = (0.074 * alpha, 0.078 * alpha);
        out.push(Case {
            name: format!("aile 0012 {alpha}°"),
            mesh: wing.transformed(&turn),
            speed: 40.0,
            re: (3e6, 1.0),
            ground: Ground::None,
            layer: BoundaryLayer::Auto,
            area: Some(6.0),
            cx: Some((0.007 + induced(cz.0), 0.011 + induced(cz.1))),
            cz: Some(cz),
        });
    }
    for (slant, cx) in [(0.0, (0.25, 0.25)), (25.0, (0.285, 0.299)), (35.0, (0.26, 0.28))] {
        out.push(Case {
            name: format!("ahmed {slant}°"),
            mesh: samples::ahmed_body(slant),
            speed: 40.0,
            re: (2.78e6, 1.044),
            ground: Ground::Fixed,
            layer: BoundaryLayer::Auto,
            area: Some(0.389 * 0.288),
            cx: Some(cx),
            cz: None,
        });
    }
    out
}

fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let quality = Quality::ALL[args.first().map_or(0, |s| s.parse().unwrap())];
    let gpu = Gpu::headless()?;
    println!("| Cas | Cx calculé | Cx publié | Cz calculé | Cz publié | ± | cellules | durée |");
    for c in cases() {
        if args.len() > 1 && !args[1..].iter().any(|f| c.name.contains(f.as_str())) {
            continue;
        }
        let density = 1.2;
        let fluid = Fluid { density, viscosity: density * c.speed * c.re.1 / c.re.0, ..Fluid::air_at(0.0, 0.0) };
        let area = c.area.unwrap_or_else(|| projected_area(&c.mesh, Vec3::X, 1024));
        let flow = FlowConditions { speed: c.speed, fluid };
        let case = CaseSetup {
            mesh: Arc::new(c.mesh),
            flow,
            ground: c.ground,
            quality,
            boundary_layer: c.layer,
            moment_point: DVec3::ZERO,
        };
        let t = Instant::now();
        let prepared = prepare(&case, &Progress::new())?;
        let (cells, laminar) = (prepared.plan.cells as f64 / 1e6, prepared.laminar);
        let sim = SimHandle::spawn(&gpu, prepared)?;
        sim.set_gpu_budget_ms(40.0);
        let snap = loop {
            std::thread::sleep(Duration::from_millis(100));
            let s = sim.snapshot();
            match &s.state {
                SimState::Converged => break s,
                SimState::Failed(m) => anyhow::bail!("{} : {m}", c.name),
                _ => {}
            }
        };
        let mean = snap.mean.unwrap();
        let k = Coefficients::new(&mean.loads, &case.flow, &Reference { area, length: 1.0 });
        let show = |r: Option<(f64, f64)>| {
            r.map_or("-".into(), |(a, b)| if a == b { format!("{a:.3}") } else { format!("{a:.3} à {b:.3}") })
        };
        println!(
            "| {}{} | {:.4} | {} | {:.4} | {} | {:.1} % | {cells:.1} M | {:.0} s (t* {:.0}) |",
            c.name,
            if laminar { " [lam]" } else { "" },
            k.cx,
            show(c.cx),
            k.cz,
            show(c.cz),
            100.0 * mean.relative_error(),
            t.elapsed().as_secs_f64(),
            snap.t_star
        );
    }
    Ok(())
}
