//! Logique de calcul partagée par l'interface et la ligne de commande : du modèle aux résultats, sans affichage.

use crate::assembly::{Assembly, Part, assemble};
use crate::format as f;
use crate::placement::{LengthUnit, Pose};
use aero_cfd::{
    BoundaryLayer, CaseSetup, Coefficients, FlowConditions, Fluid, Gpu, Ground, Probe, Quality, Reference, SimHandle,
    SimSnapshot, SimState, VisMode, prepare,
};
use aero_fem::{FemInput, FemResult, Fill, FixedRegion, LoadCase, Material, PointForce, Supports, combine};
use aero_geom::samples::{Sample, SampleHints};
use aero_geom::{Aabb, Bvh, LoadedMesh, Progress, TriMesh, load_mesh, mass_properties, projected_area, refine_for_display};
use anyhow::{Context, Result, bail, ensure};
use glam::{DVec3, Vec3};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

pub const GRAVITY: f64 = 9.80665;

// ---------------------------------------------------------------- modèle

#[derive(Clone, Debug, PartialEq)]
pub enum Origin {
    File(PathBuf),
    /// Plusieurs pièces déposées ensemble, déjà à leur place dans un repère commun
    Parts(Vec<PathBuf>),
    Sample(Sample),
}

/// Objet importé, en unités du fichier, centré sur l'origine.
pub struct Model {
    pub origin: Origin,
    pub name: String,
    /// Maillage d'origine nettoyé : c'est lui que voient les solveurs.
    pub source: Arc<TriMesh>,
    /// Maillage raffiné : affichage, sondes de pression, points de mesure des contraintes.
    pub display: Arc<TriMesh>,
    pub bvh: Arc<Bvh>,
    pub size: Vec3,
    /// Centre de la boîte englobante, en unités et repère du fichier
    pub center: Vec3,
    /// Centre de gravité (matière homogène)
    pub centroid: Vec3,
    pub triangles_in: usize,
    pub warnings: Vec<String>,
    pub hints: Option<SampleHints>,
}

impl Model {
    pub fn longest(&self) -> f64 {
        f64::from(self.size.max_element())
    }
    pub fn default_scale(&self) -> f64 {
        match self.origin {
            Origin::Sample(_) => 1.0,
            Origin::File(_) | Origin::Parts(_) => LengthUnit::guess(self.longest()).metres(),
        }
    }
}

/// Maillage affiché, assez découpé pour montrer un champ ou une déformation. Un modèle déjà fin garde ses triangles, mais ses pièces
/// longues et simples (tube, longeron) sont découpées aussi : sans points intermédiaires elles resteraient droites quand l'objet plie.
fn display_mesh(source: &TriMesh, longest: f32) -> TriMesh {
    refine_for_display(source, longest / 110.0, 260_000.max(source.triangles.len() + 140_000)).mesh
}

pub fn load_model(origin: Origin, progress: &Progress) -> Result<Model> {
    progress.stage("Lecture du fichier");
    let LoadedMesh { mesh, report, name, warnings } = match &origin {
        Origin::File(path) => load_mesh(path)?,
        Origin::Parts(paths) => {
            let parts: Vec<Part> = paths.iter().map(|p| Part { path: p.clone(), ..Part::default() }).collect();
            let Assembly { mesh, warnings } = assemble(&parts)?;
            let folder = paths[0].parent().and_then(|d| d.file_name()).map_or("Assemblage".into(), |n| n.to_string_lossy());
            let (mesh, report) = aero_geom::clean(&mesh);
            LoadedMesh { mesh, report, name: format!("{folder} ({} pièces)", paths.len()), warnings }
        }
        Origin::Sample(s) => {
            let (mesh, report) = aero_geom::clean(&s.build());
            LoadedMesh { mesh, report, name: s.label().into(), warnings: Vec::new() }
        }
    };
    let b = mesh.aabb();
    ensure!(
        !b.is_empty() && b.diagonal() > 0.0 && b.diagonal().is_finite(),
        "Ce fichier ne contient aucune surface exploitable."
    );
    progress.check()?;
    progress.set(0.4);
    progress.stage("Préparation de l'affichage");
    let center = b.center();
    let mut source = mesh;
    source.positions.iter_mut().for_each(|p| *p -= center);
    let props = mass_properties(&source);
    let centroid = props.centroid.as_vec3();
    let half = b.size() * 0.5;
    let centroid = if props.volume > 0.0 && centroid.abs().cmple(half).all() { centroid } else { Vec3::ZERO };
    let longest = b.size().max_element();
    let display = display_mesh(&source, longest);
    progress.check()?;
    progress.set(0.8);
    let source = Arc::new(source);
    let hints = if let Origin::Sample(s) = &origin { Some(s.hints()) } else { None };
    Ok(Model {
        origin,
        name,
        bvh: Arc::new(Bvh::build(source.clone())),
        source,
        display: Arc::new(display),
        size: b.size(),
        center,
        centroid,
        triangles_in: report.triangles_in,
        warnings,
        hints,
    })
}

/// Normales aux sommets, pondérées par l'aire.
pub fn vertex_normals(mesh: &TriMesh) -> Vec<Vec3> {
    let mut n = vec![Vec3::ZERO; mesh.positions.len()];
    for (i, t) in mesh.triangles.iter().enumerate() {
        let a = mesh.area_vector(i);
        t.iter().for_each(|&v| n[v as usize] += a);
    }
    n.into_iter().map(|v| v.normalize_or(Vec3::Z)).collect()
}

pub fn probes(model: &Model, pose: &Pose) -> Vec<Probe> {
    let world = model.display.transformed(&pose.matrix());
    let normals = vertex_normals(&world);
    world.positions.iter().zip(normals).map(|(p, n)| Probe { position: p.to_array(), normal: n.to_array() }).collect()
}

// ---------------------------------------------------------------- air

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AreaMode {
    Auto,
    Frontal,
    Planform,
    Custom,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AirSettings {
    /// m/s
    pub speed: f64,
    pub water: bool,
    /// m
    pub altitude: f64,
    pub ground: Ground,
    pub quality: Quality,
    pub boundary_layer: BoundaryLayer,
    /// Distance du centre de gravité au nez, m ; `None` = centre du volume. Point de calcul des moments.
    pub cg: Option<f64>,
}

impl Default for AirSettings {
    fn default() -> Self {
        Self {
            speed: 20.0,
            water: false,
            altitude: 0.0,
            ground: Ground::None,
            quality: Quality::Normal,
            boundary_layer: BoundaryLayer::Auto,
            cg: None,
        }
    }
}

impl AirSettings {
    pub fn fluid(&self) -> Fluid {
        if self.water { Fluid::water() } else { Fluid::air_at(self.altitude, 0.0) }
    }
    pub fn flow(&self) -> FlowConditions {
        FlowConditions { speed: self.speed, fluid: self.fluid() }
    }
    pub fn fluid_label(&self) -> String {
        match (self.water, self.altitude.abs() < 1.0) {
            (true, _) => "eau douce".into(),
            (_, true) => "air, niveau de la mer".into(),
            _ => format!("air à {}", f::unit(f::num(self.altitude, 0), "m")),
        }
    }
}

pub fn ground_label(g: Ground) -> &'static str {
    match g {
        Ground::None => "vol libre",
        Ground::Fixed => "posé sur un sol fixe",
        Ground::Moving => "sur route",
    }
}

/// L'objet droit, face au vent, et les coins de sa boîte englobante.
pub fn upright(model: &Model, pose: &Pose) -> (Pose, DVec3, DVec3) {
    let level = Pose { pitch: 0.0, yaw: 0.0, roll: 0.0, ..*pose };
    // le modèle est centré et la pose de base n'a que des quarts de tour : les coins de sa boîte suffisent
    let corner =
        |i: u32| model.size * 0.5 * Vec3::new(1.0 - 2.0 * (i & 1) as f32, 1.0 - (i & 2) as f32, 1.0 - 0.5 * (i & 4) as f32);
    let corners = (0..8).map(|i| level.to_world(corner(i)));
    let (lo, hi) = corners.fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(lo, hi), p| (lo.min(p), hi.max(p)));
    (level, lo, hi)
}

/// Centre de gravité retenu, en coordonnées du modèle.
pub fn center_of_gravity(model: &Model, pose: &Pose, air: &AirSettings) -> Vec3 {
    let Some(distance) = air.cg else { return model.centroid };
    let (level, lo, _) = upright(model, pose);
    let mut p = level.to_world(model.centroid);
    p.x = lo.x + distance;
    level.to_local(p)
}

/// Distance du centre de gravité retenu au nez, m.
pub fn cg_from_nose(model: &Model, pose: &Pose, air: &AirSettings) -> f64 {
    air.cg.unwrap_or_else(|| {
        let (level, lo, _) = upright(model, pose);
        level.to_world(model.centroid).x - lo.x
    })
}

pub fn build_case(model: &Model, pose: &Pose, air: &AirSettings) -> CaseSetup {
    CaseSetup {
        mesh: Arc::new(model.source.transformed(&pose.matrix())),
        flow: air.flow(),
        ground: air.ground,
        quality: air.quality,
        boundary_layer: air.boundary_layer,
        moment_point: pose.to_world(center_of_gravity(model, pose, air)),
    }
}

/// Surfaces projetées, m².
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Areas {
    /// Vue de face, dans la position actuelle
    pub frontal: f64,
    /// Vue de face, objet droit
    pub frontal_upright: f64,
    /// Vue de dessus, objet droit
    pub planform: f64,
}

pub fn areas(mesh: &TriMesh, pose: &Pose) -> Areas {
    let k = pose.scale * pose.scale;
    let along = |pose: &Pose, dir: DVec3| k * projected_area(mesh, (pose.rotation().inverse() * dir).as_vec3(), 1024);
    let up = pose.upright();
    let frontal_upright = along(&up, DVec3::X);
    let straight = up == *pose;
    Areas {
        frontal: if straight { frontal_upright } else { along(pose, DVec3::X) },
        frontal_upright,
        planform: along(&up, DVec3::Z),
    }
}

impl Areas {
    /// Un objet plat vu de dessus (aile, avion) se compare par sa surface alaire, les autres par leur surface de face.
    /// Un objet au sol (voiture) se compare toujours de face, même s'il est plat.
    pub fn choose(&self, mode: AreaMode, custom: f64, ground: Ground) -> (f64, &'static str) {
        match mode {
            AreaMode::Custom => (custom, "valeur choisie"),
            AreaMode::Frontal => (self.frontal, "vue de face"),
            AreaMode::Planform => (self.planform, "vue de dessus"),
            AreaMode::Auto if ground == Ground::None && self.planform > 2.5 * self.frontal_upright => {
                (self.planform, "vue de dessus")
            }
            AreaMode::Auto => (self.frontal, "vue de face"),
        }
    }
}

/// Résultats aérodynamiques prêts à afficher.
#[derive(Clone, Copy, Debug)]
pub struct AeroResult {
    /// Traînée, latérale, portance, N
    pub force: DVec3,
    pub force_ci: DVec3,
    pub friction: DVec3,
    /// Autour du centre de gravité, N·m
    pub moment: DVec3,
    pub coefficients: Coefficients,
    pub coefficients_ci: DVec3,
    pub glide: Option<f64>,
    /// Distance du centre de poussée au nez, m
    pub center_of_pressure: Option<f64>,
    pub dynamic_pressure: f64,
    pub reynolds: f64,
    pub mach: f64,
    pub reference: Reference,
    /// Durée de moyenne, longueurs d'objet
    pub window: f64,
    /// Le vent a eu le temps de s'établir et la moyenne est stable
    pub settled: bool,
}

pub fn aero_result(snap: &SimSnapshot, case: &CaseInfo, area: f64) -> Option<AeroResult> {
    let mean = snap.mean?;
    let reference = Reference { area: area.max(1e-12), length: case.length };
    let force = mean.loads.force;
    let q = case.flow.dynamic_pressure();
    // en dessous de l'incertitude, la portance n'est que du bruit : ni finesse ni centre de poussée
    let lifts = force.z.abs() > mean.force_ci95.z.max(0.05 * force.length());
    let shift = -mean.loads.moment.y / force.z;
    let from_nose = case.moment_point.x + shift - f64::from(case.bounds.min.x);
    let span = f64::from(case.bounds.size().x);
    Some(AeroResult {
        force,
        force_ci: mean.force_ci95,
        friction: mean.loads.friction,
        moment: mean.loads.moment,
        coefficients: Coefficients::new(&mean.loads, &case.flow, &reference),
        coefficients_ci: mean.force_ci95 / (q * reference.area),
        glide: (lifts && force.x > 0.0).then(|| force.z / force.x),
        center_of_pressure: (lifts && (-0.5 * span..=1.5 * span).contains(&from_nose)).then_some(from_nose),
        dynamic_pressure: q,
        reynolds: case.flow.reynolds(reference.length),
        mach: case.flow.mach(),
        reference,
        window: mean.window,
        settled: snap.progress >= 1.0,
    })
}

/// Ce qu'il faut garder d'un cas pour interpréter ses résultats.
#[derive(Clone, Debug)]
pub struct CaseInfo {
    pub pose: Pose,
    pub air: AirSettings,
    pub flow: FlowConditions,
    pub bounds: Aabb,
    pub moment_point: DVec3,
    /// Longueur caractéristique, m
    pub length: f64,
    pub cells: u64,
    pub finest_cell: f64,
    /// Mises à jour de cellules pour avancer d'une longueur d'objet
    pub updates_per_length: f64,
}

/// Simulation lancée, avec ses sondes de surface.
pub struct LiveRun {
    pub handle: SimHandle,
    pub probe_buffer: wgpu::Buffer,
    pub info: CaseInfo,
}

/// Découpe l'espace, envoie le cas au GPU et lance le calcul. À appeler hors du fil d'interface.
pub fn start_run(gpu: &Gpu, model: &Model, pose: &Pose, air: &AirSettings, progress: &Progress) -> Result<LiveRun> {
    let case = build_case(model, pose, air);
    let prepared = prepare(&case, progress)?;
    progress.check()?;
    let info = CaseInfo {
        pose: *pose,
        air: air.clone(),
        flow: case.flow.clone(),
        bounds: case.mesh.aabb(),
        moment_point: case.moment_point,
        length: prepared.plan.body_length,
        cells: prepared.plan.cells,
        finest_cell: prepared.plan.finest_cell(),
        updates_per_length: prepared.plan.updates_per_length,
    };
    progress.stage("Envoi au processeur graphique");
    let handle = SimHandle::spawn(gpu, prepared)?;
    let probe_buffer = handle.set_probes(Arc::new(probes(model, pose)))?;
    Ok(LiveRun { handle, probe_buffer, info })
}

/// Attend un résultat stable. `seen` reçoit chaque instantané ; le calcul est ensuite mis en pause.
pub fn wait_converged(run: &LiveRun, progress: &Progress, mut seen: impl FnMut(&SimSnapshot)) -> Result<Arc<SimSnapshot>> {
    loop {
        progress.check()?;
        let snap = run.handle.snapshot();
        seen(&snap);
        match &snap.state {
            SimState::Failed(message) => bail!("{message}"),
            SimState::Converged => {
                run.handle.set_running(false);
                run.handle.set_vis_mode(VisMode::Mean);
                return Ok(snap);
            }
            _ => std::thread::sleep(Duration::from_millis(40)),
        }
    }
}

// ---------------------------------------------------------------- polaire

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PolarSettings {
    pub from: f64,
    pub to: f64,
    pub step: f64,
    pub quality: Quality,
}

impl Default for PolarSettings {
    fn default() -> Self {
        Self { from: -4.0, to: 16.0, step: 4.0, quality: Quality::Preview }
    }
}

impl PolarSettings {
    pub const MAX_CASES: usize = 60;
    pub fn angles(&self) -> Vec<f64> {
        let (lo, hi) = (self.from.min(self.to), self.from.max(self.to));
        let step = if self.step.is_finite() { self.step.abs().max(0.1) } else { 1.0 };
        let n = (((hi - lo) / step + 1e-6).floor().max(0.0) as usize + 1).min(Self::MAX_CASES);
        (0..n).map(|i| lo + i as f64 * step).collect()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct PolarPoint {
    /// Point de calcul des moments, distance au nez en m, et longueur de référence du coefficient de moment
    pub cg: f64,
    pub length: f64,
    pub angle: f64,
    pub coefficients: Coefficients,
    pub ci: DVec3,
    pub force: DVec3,
}

impl PolarPoint {
    pub fn glide(&self) -> f64 {
        if self.coefficients.cx > 0.0 { self.coefficients.cz / self.coefficients.cx } else { f64::NAN }
    }
}

/// Enchaîne les cas ; `each` reçoit chaque point dès qu'il est connu.
#[expect(clippy::too_many_arguments)]
pub fn run_polar(
    gpu: &Gpu,
    model: &Model,
    pose: &Pose,
    air: &AirSettings,
    settings: &PolarSettings,
    area: f64,
    progress: &Progress,
    mut each: impl FnMut(PolarPoint),
) -> Result<()> {
    let angles = settings.angles();
    let air = AirSettings { quality: settings.quality, ..air.clone() };
    for (i, &angle) in angles.iter().enumerate() {
        let label = format!("Incidence {} ({} sur {})", f::unit(f::trimmed(angle, 1), "°"), i + 1, angles.len());
        progress.stage(label.clone());
        let mut p = *pose;
        p.change_keeping_contact(&model.source, |p| p.pitch = angle);
        let sub = Progress::new();
        let run = start_run(gpu, model, &p, &air, &sub)?;
        progress.check()?;
        run.handle.set_gpu_budget_ms(20.0);
        let snap = wait_converged(&run, progress, |s| progress.set((i as f32 + s.progress) / angles.len() as f32))?;
        if let Some(r) = aero_result(&snap, &run.info, area) {
            let cg = cg_from_nose(model, pose, &air);
            each(PolarPoint {
                angle,
                coefficients: r.coefficients,
                ci: r.coefficients_ci,
                force: r.force,
                cg,
                length: run.info.length,
            });
        }
    }
    Ok(())
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct PolarSummary {
    /// (incidence, finesse)
    pub best_glide: Option<(f64, f64)>,
    /// Incidence de portance maximale si la portance chute ensuite
    pub stall: Option<f64>,
    /// dCm/dα par degré, dans la partie linéaire
    pub stability_slope: Option<f64>,
    /// Foyer aérodynamique, distance au nez en m
    pub neutral_point: Option<f64>,
    pub sentences: Vec<String>,
}

pub fn summarize_polar(points: &[PolarPoint]) -> PolarSummary {
    let mut out = PolarSummary::default();
    if points.len() < 3 {
        return out;
    }
    let deg = |a: f64| f::unit(f::trimmed(a, 1), "°");
    let best = points.iter().filter(|p| p.glide().is_finite()).max_by(|a, b| a.glide().total_cmp(&b.glide()));
    if let Some(b) = best.filter(|b| b.glide() > 0.0) {
        out.best_glide = Some((b.angle, b.glide()));
        let g = f::sig(b.glide(), 2);
        out.sentences.push(format!("Meilleur plané vers {} d'incidence : {g} m parcourus pour 1 m de descente.", deg(b.angle)));
    }
    let top = points.iter().enumerate().max_by(|a, b| a.1.coefficients.cz.total_cmp(&b.1.coefficients.cz));
    if let Some((i, t)) = top {
        let after = points[i + 1..].iter().map(|p| p.coefficients.cz + p.ci.z).fold(f64::INFINITY, f64::min);
        if t.coefficients.cz > 0.0 && after < 0.95 * (t.coefficients.cz - t.ci.z) {
            out.stall = Some(t.angle);
            out.sentences.push(format!("Décrochage à partir de {} environ : au-delà, la portance chute.", deg(t.angle)));
        } else if t.coefficients.cz > 0.0 && i + 1 == points.len() {
            out.sentences.push(format!("Pas de décrochage jusqu'à {}.", deg(t.angle)));
        }
    }
    // pente du moment de tangage sur les points d'avant le décrochage
    let linear: Vec<_> = points.iter().filter(|p| out.stall.is_none_or(|s| p.angle < s)).collect();
    if linear.len() >= 3 {
        let n = linear.len() as f64;
        let mean = |g: &dyn Fn(&PolarPoint) -> f64| linear.iter().map(|p| g(p)).sum::<f64>() / n;
        let (ma, mc) = (mean(&|p| p.angle), mean(&|p| p.coefficients.cm));
        let slope = linear.iter().map(|p| (p.angle - ma) * (p.coefficients.cm - mc)).sum::<f64>()
            / linear.iter().map(|p| (p.angle - ma).powi(2)).sum::<f64>();
        out.stability_slope = Some(slope);
        let first = linear[0];
        let place = format!("avec un centre de gravité à {} du nez", f::length(first.cg));
        out.sentences.push(if slope < -1e-3 {
            format!("Stable en tangage {place} : si le nez monte, l'air le ramène vers le bas.")
        } else if slope > 1e-3 {
            format!("Instable en tangage {place} : si le nez monte, l'air le pousse à monter encore.")
        } else {
            format!("Neutre en tangage {place} : l'air ne redresse pas l'objet et ne le fait pas basculer.")
        });
        // foyer : point où s'applique la portance supplémentaire quand l'incidence change
        let slope_of = |g: &dyn Fn(&PolarPoint) -> f64| {
            let m = mean(g);
            linear.iter().map(|p| (p.angle - ma) * (g(p) - m)).sum::<f64>()
                / linear.iter().map(|p| (p.angle - ma).powi(2)).sum::<f64>()
        };
        let lift_slope = slope_of(&|p| p.coefficients.cz);
        let neutral = first.cg - slope_of(&|p| p.coefficients.cm * p.length) / lift_slope;
        if lift_slope > 5e-3 && neutral.is_finite() {
            out.neutral_point = Some(neutral);
            let at = f::length(neutral);
            out.sentences.push(format!(
                "Foyer à {at} du nez : l'objet n'est stable que si son centre de gravité est en avant de ce point."
            ));
        }
    }
    out
}

// ---------------------------------------------------------------- structure

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Attachment {
    Free,
    Base,
    Zones,
}

/// Zone de fixation, liée à l'objet (repère du fichier).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Zone {
    pub at: Vec3,
    /// m
    pub radius: f64,
}

/// Force ajoutée à la main ; la direction est donnée dans la soufflerie.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AddedForce {
    pub at: Vec3,
    /// Normale sortante au point d'application, repère du fichier
    pub normal: Vec3,
    pub direction: Direction,
    pub newtons: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Direction {
    Down,
    Up,
    Back,
    Front,
    Left,
    Right,
    /// Perpendiculaire à la surface, vers l'intérieur
    Push,
}

impl Direction {
    pub const ALL: [(Direction, &'static str); 7] = [
        (Self::Down, "vers le bas"),
        (Self::Up, "vers le haut"),
        (Self::Back, "vers l’arrière"),
        (Self::Front, "vers l’avant"),
        (Self::Left, "vers la gauche"),
        (Self::Right, "vers la droite"),
        (Self::Push, "appui sur la surface"),
    ];
    pub fn label(self) -> &'static str {
        Self::ALL.iter().find(|d| d.0 == self).map_or("", |d| d.1)
    }
}

impl AddedForce {
    pub fn world_direction(&self, pose: &Pose) -> DVec3 {
        match self.direction {
            Direction::Down => -DVec3::Z,
            Direction::Up => DVec3::Z,
            Direction::Back => DVec3::X,
            Direction::Front => -DVec3::X,
            // vu par un pilote dont le nez pointe vers -X
            Direction::Left => -DVec3::Y,
            Direction::Right => DVec3::Y,
            Direction::Push => -(pose.rotation() * self.normal.as_dvec3()).normalize_or(DVec3::Z),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Detail {
    Quick,
    Normal,
    Fine,
}

impl Detail {
    pub const ALL: [Detail; 3] = [Detail::Quick, Detail::Normal, Detail::Fine];
    pub fn resolution(self) -> u32 {
        match self {
            Detail::Quick => 48,
            Detail::Normal => 90,
            Detail::Fine => 150,
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Detail::Quick => "Rapide",
            Detail::Normal => "Normal",
            Detail::Fine => "Fin",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct StructSettings {
    pub material: Material,
    pub shell: bool,
    /// m
    pub thickness: f64,
    /// 0..1
    pub infill: f64,
    pub attachment: Attachment,
    pub zones: Vec<Zone>,
    pub forces: Vec<AddedForce>,
    pub gravity: bool,
    pub detail: Detail,
    /// Pièces d'une autre matière noyées dans l'objet
    pub inserts: Vec<Reinforcement>,
}

/// Longeron ou tube d'une autre matière, dans le repère du modèle.
#[derive(Clone, Debug)]
pub struct Reinforcement {
    pub name: String,
    pub mesh: Arc<TriMesh>,
    pub material: Material,
}

impl PartialEq for Reinforcement {
    fn eq(&self, o: &Self) -> bool {
        Arc::ptr_eq(&self.mesh, &o.mesh) && self.material == o.material
    }
}

impl Reinforcement {
    /// Masse une fois l'objet placé et mis à l'échelle, kg.
    pub fn mass(&self, pose: &Pose) -> f64 {
        let scale = f64::from(pose.matrix().matrix3.determinant().abs());
        let m = &self.mesh;
        let cone = |t: usize| {
            let [a, b, c] = m.triangle(t).map(|p| p.as_dvec3());
            a.dot(b.cross(c)) / 6.0
        };
        (0..m.triangles.len()).map(cone).sum::<f64>().abs() * scale * self.material.density
    }

    pub fn load(path: &std::path::Path, model: &Model, material: Material) -> Result<Self> {
        let loaded = load_mesh(path)?;
        let mesh = loaded.mesh.transformed(&glam::Affine3A::from_translation(-model.center));
        Ok(Self { name: loaded.name, mesh: Arc::new(mesh), material })
    }
}

/// Résout avec les renforts, placés comme l'objet.
pub fn solve_reinforced(
    input: &aero_fem::FemInput,
    inserts: &[Reinforcement],
    pose: &Pose,
    progress: &Progress,
) -> Result<FemResult> {
    let placed: Vec<Bvh> = inserts.iter().map(|i| Bvh::build(Arc::new(i.mesh.transformed(&pose.matrix())))).collect();
    let inserts: Vec<_> = placed.iter().zip(inserts).map(|(bvh, i)| aero_fem::Insert { bvh, material: &i.material }).collect();
    let mut fem = aero_fem::solve_with_inserts(input, &inserts, progress)?;
    // sur un renfort, la contrainte est ramenée à la limite de la matière principale : le coefficient de sécurité reste juste
    for insert in &inserts {
        let (own, base) = (insert.material, &input.material);
        let factor = (own.young / base.young * base.yield_strength / own.yield_strength) as f32;
        let on: Vec<usize> =
            (0..input.samples.len()).filter(|&i| insert.bvh.closest_point(input.samples[i], 2e-5).is_some()).collect();
        for case in &mut fem.cases {
            on.iter().for_each(|&i| case.stress[i] = case.stress[i].map(|s| s * factor));
        }
    }
    Ok(fem)
}

impl StructSettings {
    /// « longeron_1 (Tube carbone pultrudé) », ou « aucun ».
    pub fn inserts_label(&self) -> String {
        let one = |r: &Reinforcement| format!("{} ({})", r.name, r.material.name.split('(').next().unwrap_or_default().trim());
        if self.inserts.is_empty() { "aucun".into() } else { self.inserts.iter().map(one).collect::<Vec<_>>().join(", ") }
    }

    pub fn new(material: Material) -> Self {
        Self {
            material,
            shell: false,
            thickness: 1.2e-3,
            infill: 0.15,
            attachment: Attachment::Free,
            zones: Vec::new(),
            forces: Vec::new(),
            gravity: true,
            inserts: Vec::new(),
            detail: Detail::Normal,
        }
    }
    pub fn fill(&self) -> Fill {
        if self.shell { Fill::Shell { thickness: self.thickness, infill: self.infill } } else { Fill::Solid }
    }
    pub fn fill_label(&self) -> String {
        if self.shell {
            format!("peau de {}, cœur rempli à {}", f::length(self.thickness), f::unit(f::num(100.0 * self.infill, 0), "%"))
        } else {
            "plein".into()
        }
    }
    pub fn attachment_label(&self) -> &'static str {
        match self.attachment {
            Attachment::Free => "vol libre",
            Attachment::Base => "fixé par sa base",
            Attachment::Zones => "fixé par zones",
        }
    }
}

/// Rôle de chaque cas de charge : il fixe le facteur appliqué par les curseurs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LoadKind {
    Air,
    Gravity,
    Added,
}

/// Efforts de l'air : point d'application et force, dans la position du calcul.
pub type WallLoads = Vec<(Vec3, Vec3)>;

pub struct StructResult {
    pub fem: FemResult,
    pub kinds: Vec<LoadKind>,
    pub settings: StructSettings,
    pub pose: Pose,
    /// Vitesse du vent qui a produit les efforts, m/s (0 = sans air)
    pub speed: f64,
}

impl StructResult {
    pub fn factors(&self, speed: f64, load_factor: f64) -> Vec<f64> {
        let air = if self.speed > 0.0 { (speed / self.speed).powi(2) } else { 0.0 };
        self.kinds
            .iter()
            .map(|k| match k {
                LoadKind::Air => air,
                LoadKind::Gravity => load_factor,
                LoadKind::Added => 1.0,
            })
            .collect()
    }
    pub fn combined(&self, speed: f64, load_factor: f64) -> aero_fem::Combined {
        combine(&self.fem, &self.factors(speed, load_factor), &self.settings.material)
    }
    pub fn has_air(&self) -> bool {
        self.kinds.contains(&LoadKind::Air)
    }
    pub fn speed_limit(&self, load_factor: f64) -> SpeedLimit {
        find_speed_limit(self.speed, |v| f64::from(self.combined(v, load_factor).safety_factor))
    }
}

pub fn solve_structure(
    model: &Model,
    pose: &Pose,
    settings: &StructSettings,
    air: Option<(WallLoads, f64)>,
    progress: &Progress,
) -> Result<StructResult> {
    let m = &settings.material;
    ensure!(
        m.young > 0.0 && m.density > 0.0 && m.yield_strength > 0.0 && (0.0..0.5).contains(&m.poisson),
        "Ce matériau a des valeurs impossibles : rigidité, densité et limite doivent être positives, et Poisson sous 0,5."
    );
    let world = Arc::new(model.source.transformed(&pose.matrix()));
    let bounds = world.aabb();
    let element = f64::from(bounds.size().max_element()) / f64::from(settings.detail.resolution());
    let supports = match settings.attachment {
        Attachment::Free => Supports::FreeFlight,
        Attachment::Base => {
            let layer = (0.01 * f64::from(bounds.size().z)).max(1.05 * element);
            Supports::Fixed(vec![FixedRegion::Below { z: bounds.min.z + layer as f32 }])
        }
        Attachment::Zones => {
            ensure!(
                !settings.zones.is_empty(),
                "Aucune zone de fixation : clique sur l'objet pour en placer une, ou choisis « vol libre »."
            );
            let zone = |z: &Zone| FixedRegion::Sphere { center: pose.to_world(z.at).as_vec3(), radius: z.radius as f32 };
            Supports::Fixed(settings.zones.iter().map(zone).collect())
        }
    };
    let (mut cases, mut kinds, mut speed) = (Vec::new(), Vec::new(), 0.0);
    if let Some((loads, v)) = air {
        let forces = loads.into_iter().map(|(position, force)| PointForce { position, force }).collect();
        cases.push(LoadCase { name: "Air".into(), forces, body_acceleration: DVec3::ZERO });
        kinds.push(LoadKind::Air);
        speed = v;
    }
    if settings.gravity {
        cases.push(LoadCase { name: "Pesanteur".into(), forces: Vec::new(), body_acceleration: DVec3::new(0.0, 0.0, -GRAVITY) });
        kinds.push(LoadKind::Gravity);
    }
    if !settings.forces.is_empty() {
        let force = |a: &AddedForce| PointForce {
            position: pose.to_world(a.at).as_vec3(),
            force: (a.world_direction(pose) * a.newtons).as_vec3(),
        };
        let forces = settings.forces.iter().map(force).collect();
        cases.push(LoadCase { name: "Forces ajoutées".into(), forces, body_acceleration: DVec3::ZERO });
        kinds.push(LoadKind::Added);
    }
    ensure!(!cases.is_empty(), "Rien ne pousse sur l'objet : lance la soufflerie, active la pesanteur ou ajoute une force.");
    let bvh = Bvh::build(world);
    let samples = model.display.transformed(&pose.matrix()).positions;
    let input = FemInput {
        bvh: &bvh,
        material: m.clone(),
        fill: settings.fill(),
        infill_exponent: 2.0,
        supports,
        cases,
        resolution: settings.detail.resolution(),
        samples: &samples,
    };
    let fem = solve_reinforced(&input, &settings.inserts, pose, progress).context("Le calcul des contraintes n'a pas abouti")?;
    Ok(StructResult { fem, kinds, settings: settings.clone(), pose: *pose, speed })
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpeedLimit {
    /// La limite est déjà dépassée sans vent
    Already,
    /// m/s
    At(f64),
    /// Pas atteinte à cette vitesse, m/s
    Beyond(f64),
}

impl SpeedLimit {
    pub fn text(self) -> String {
        match self {
            Self::Already => "dépassée sans vent".into(),
            Self::At(v) => f::unit(f::sig(v, 3), "m/s"),
            Self::Beyond(v) => format!("plus de {}", f::unit(f::num(v, 0), "m/s")),
        }
    }
}

/// Vitesse à laquelle le coefficient de sécurité tombe à 1, par dichotomie.
///
/// Les contraintes sont une fonction convexe de V² : l'ensemble des vitesses sûres est un intervalle, la recherche est donc fiable
/// si l'objet tient sans vent.
pub fn find_speed_limit(reference: f64, safety: impl Fn(f64) -> f64) -> SpeedLimit {
    const CEILING: f64 = 1000.0;
    if reference <= 0.0 {
        return SpeedLimit::Beyond(CEILING);
    }
    if safety(0.0) < 1.0 {
        return SpeedLimit::Already;
    }
    let (mut lo, mut hi) = (0.0, reference.min(CEILING));
    while safety(hi) >= 1.0 {
        if hi >= CEILING {
            return SpeedLimit::Beyond(CEILING);
        }
        lo = hi;
        hi = (hi * 2.0).min(CEILING);
    }
    while hi - lo > 1e-3 * hi {
        let mid = 0.5 * (lo + hi);
        if safety(mid) >= 1.0 { lo = mid } else { hi = mid }
    }
    SpeedLimit::At(lo)
}

/// Verdict en clair sur un coefficient de sécurité.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    Solid,
    Fair,
    Tight,
    Fails,
}

impl StructResult {
    /// Des parois sont plus fines que les éléments : la contrainte peut changer de plusieurs fois avec une autre précision.
    pub fn is_rough(&self) -> bool {
        self.fem.warnings.iter().any(|w| w.starts_with("Parois fines") || w.contains("très mince"))
    }
    /// Phrase affichée avec le coefficient de sécurité.
    pub fn verdict_text(&self, safety: f64) -> &'static str {
        Verdict::of(safety).sentence(self.is_rough())
    }
}

impl Verdict {
    /// Un calcul grossier peut inquiéter, pas rassurer.
    pub fn sentence(self, rough: bool) -> &'static str {
        match self {
            Self::Solid | Self::Fair if rough => {
                "Ça semble tenir, mais ce n’est qu’un ordre de grandeur : les parois sont plus fines que les éléments du calcul."
            }
            v => v.text(),
        }
    }
    pub fn of(safety: f64) -> Self {
        match safety {
            s if s >= 3.0 => Self::Solid,
            s if s >= 1.5 => Self::Fair,
            s if s >= 1.0 => Self::Tight,
            _ => Self::Fails,
        }
    }
    pub fn text(self) -> &'static str {
        match self {
            Self::Solid => "Ça tient, avec une large marge.",
            Self::Fair => "Ça tient, avec une marge correcte.",
            Self::Tight => "Ça tient de justesse : prévois plus solide.",
            Self::Fails => "Ça ne tient pas : l’objet se déforme pour de bon ou casse.",
        }
    }
}

/// Amplification qui rend la déformation visible : environ 5 % de la taille de l'objet, arrondie à 1, 2 ou 5.
pub fn auto_amplification(max_displacement: f64, size: f64) -> f64 {
    if max_displacement <= 0.0 || !max_displacement.is_finite() {
        return 1.0;
    }
    let wanted = 0.05 * size / max_displacement;
    if wanted <= 1.0 {
        return 1.0;
    }
    let decade = 10f64.powf(wanted.log10().floor());
    let step = [5.0, 2.0, 1.0].into_iter().find(|s| s * decade <= wanted).unwrap_or(1.0);
    (step * decade).min(1e6)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_plain_tube_in_a_dense_model_can_bend_on_screen() {
        use aero_geom::samples::{cylinder, icosphere};
        // comme un avion : une coque de 327 680 triangles et un longeron fait de triangles de toute sa longueur
        let (mut mesh, bar) = (icosphere(100.0, 7), cylinder(5.0, 1000.0, 24));
        let first = mesh.positions.len() as u32;
        mesh.positions.extend(&bar.positions);
        mesh.triangles.extend(bar.triangles.iter().map(|t| t.map(|i| i + first)));
        let shown = display_mesh(&mesh, 1000.0);
        let edge = |t: usize| {
            let [a, b, c] = shown.triangle(t);
            a.distance(b).max(b.distance(c)).max(c.distance(a))
        };
        let longest = (0..shown.triangles.len()).map(edge).fold(0.0, f32::max);
        assert!(longest < 15.0, "arête la plus longue : {longest} mm sur 1000");
    }

    #[test]
    fn speed_limit_matches_the_analytic_value() {
        // contrainte = 0,3 + 0,1 (V/10)² (en fraction de la limite) : atteinte pour V = 10 √7
        let safety = |v: f64| 1.0 / (0.3 + 0.1 * (v / 10.0).powi(2));
        let SpeedLimit::At(v) = find_speed_limit(10.0, safety) else { panic!() };
        assert!((v / (10.0 * 7f64.sqrt()) - 1.0).abs() < 2e-3, "{v}");
        assert_eq!(find_speed_limit(10.0, |_| 0.5), SpeedLimit::Already);
        assert_eq!(find_speed_limit(10.0, |_| f64::INFINITY), SpeedLimit::Beyond(1000.0));
        assert_eq!(find_speed_limit(0.0, |_| 5.0), SpeedLimit::Beyond(1000.0));
        // limite sous la vitesse de référence
        assert!(matches!(find_speed_limit(100.0, safety), SpeedLimit::At(v) if (v - 26.46).abs() < 0.1));
    }

    #[test]
    fn amplification_is_round_and_useful() {
        assert_eq!(auto_amplification(0.0, 1.0), 1.0);
        assert_eq!(auto_amplification(0.2, 1.0), 1.0);
        assert_eq!(auto_amplification(1e-3, 1.0), 50.0);
        assert_eq!(auto_amplification(0.9e-4, 1.0), 500.0);
    }

    #[test]
    fn polar_angles_and_summary() {
        let s = PolarSettings { from: -4.0, to: 16.0, step: 4.0, ..Default::default() };
        assert_eq!(s.angles(), [-4.0, 0.0, 4.0, 8.0, 12.0, 16.0]);
        assert_eq!(PolarSettings { step: 0.0, ..s }.angles().len(), PolarSettings::MAX_CASES);
        let point = |a: f64| {
            let cz = if a <= 12.0 { 0.1 * a } else { 0.6 };
            let coefficients = Coefficients { cx: 0.03 + 0.05 * cz * cz, cz, cm: -0.01 * a, ..Default::default() };
            PolarPoint { angle: a, coefficients, ci: DVec3::splat(0.01), force: DVec3::ZERO, cg: 0.3, length: 2.0 }
        };
        let sum = summarize_polar(&s.angles().into_iter().map(point).collect::<Vec<_>>());
        assert_eq!(sum.stall, Some(12.0));
        assert_eq!(sum.best_glide.map(|b| b.0), Some(8.0));
        assert!((sum.stability_slope.unwrap() + 0.01).abs() < 1e-9);
        // le moment baisse de 0,01 × 2 m quand la portance monte de 0,1 : elle s'applique 0,2 m derrière le centre de gravité
        assert!((sum.neutral_point.unwrap() - 0.5).abs() < 1e-9);
        assert!(sum.sentences.iter().any(|s| s.starts_with("Stable")));
        assert!(summarize_polar(&[]).sentences.is_empty());
    }

    #[test]
    fn reference_area_choice() {
        let wing = Areas { frontal: 0.05, frontal_upright: 0.03, planform: 0.25 };
        assert_eq!(wing.choose(AreaMode::Auto, 0.0, Ground::None), (0.25, "vue de dessus"));
        let car = Areas { frontal: 0.11, frontal_upright: 0.11, planform: 0.4 * 0.6 };
        assert_eq!(car.choose(AreaMode::Auto, 0.0, Ground::None), (0.11, "vue de face"));
        // une vraie voiture est plate : posée au sol, elle se juge quand même de face
        let flat = Areas { frontal: 2.0, frontal_upright: 2.0, planform: 7.9 };
        assert_eq!(flat.choose(AreaMode::Auto, 0.0, Ground::Moving).0, 2.0);
        assert_eq!(car.choose(AreaMode::Custom, 0.5, Ground::None).0, 0.5);
    }

    #[test]
    fn verdicts() {
        assert_eq!(Verdict::of(0.99), Verdict::Fails);
        assert_eq!(Verdict::of(1.2), Verdict::Tight);
        assert_eq!(Verdict::of(f64::INFINITY), Verdict::Solid);
        assert!(Verdict::of(70.0).sentence(false).starts_with("Ça tient"));
        assert!(Verdict::of(70.0).sentence(true).contains("ordre de grandeur"));
        assert_eq!(Verdict::of(0.5).sentence(true), Verdict::Fails.text());
    }
}
