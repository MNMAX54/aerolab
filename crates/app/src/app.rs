//! État de l'application et enchaînement des calculs. Les fichiers de `ui/` ne font que l'afficher.

use crate::cli::Options;
use crate::engine::{self, *};
use crate::export;
use crate::gizmo::Gizmo;
use crate::jobs::{Job, take_finished};
use crate::placement::{History, Pose};
use crate::ui::theme;
use aero_cfd::{CaseSetup, Gpu, GridPlan, Ground, Quality, SimSnapshot, SimState, VisMode};
use aero_fem::{Combined, Material, material_library};
use aero_geom::samples::Sample;
use aero_geom::{Aabb, TriMesh};
use aero_render::{Camera, Renderer, SliceAxis, SliceSettings, SmokeSettings, StreamlineSettings, SurfaceColor, VortexSettings};
use anyhow::Result;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tab {
    Air,
    Structure,
    Polar,
    Bench,
}

/// Ce que fait un clic sur l'objet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tool {
    None,
    PlaceZone,
    PlaceForce,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Export {
    Report,
    Csv,
    Image,
    Vtk,
    PolarCsv,
}

/// Réglages d'affichage de la vue 3D.
pub struct ViewState {
    pub surface: SurfaceColor,
    pub smoke_on: bool,
    pub smoke: SmokeSettings,
    pub lines_on: bool,
    pub lines: StreamlineSettings,
    pub slice_on: bool,
    pub slice: SliceSettings,
    pub vortices_on: bool,
    pub vortices: VortexSettings,
    pub handles: bool,
    pub ghost: bool,
    pub deform: bool,
    /// `None` : amplification choisie automatiquement
    pub amplification: Option<f64>,
}

pub struct Toast {
    pub text: String,
    pub error: bool,
    pub until: f64,
    pub open: Option<PathBuf>,
}

/// Balayage d'incidence en cours ou terminé.
#[derive(Default)]
pub struct Polar {
    pub settings: PolarSettings,
    pub points: Arc<Mutex<Vec<PolarPoint>>>,
    pub job: Option<Job<()>>,
    /// Vitesse et référence du balayage affiché
    pub about: String,
}

pub struct App {
    pub gpu: Gpu,
    pub(crate) target: egui_wgpu::RenderState,
    pub renderer: Renderer,
    pub(crate) texture: Option<egui::TextureId>,
    pub(crate) screen_texture: Option<wgpu::Texture>,
    pub(crate) texture_dirty: bool,

    // 1. objet
    pub model: Option<Arc<Model>>,
    pub pose: Pose,
    pub history: History,
    pub loading: Option<Job<Model>>,
    /// Réglages donnés en ligne de commande, appliqués quand l'objet est chargé
    requested: Option<Box<Options>>,
    /// Enchaîner sur les contraintes quand la soufflerie est stable
    then_solve: bool,
    dialog: Option<Job<Option<PathBuf>>>,
    insert_dialog: Option<Job<Option<PathBuf>>>,
    bounds: Option<(Pose, Aabb)>,

    // 2. air
    pub air: AirSettings,
    pub area_mode: AreaMode,
    pub custom_area: f64,
    areas: Option<(Pose, Areas)>,
    areas_job: Option<Job<(Pose, Areas)>>,
    plan: Option<(Pose, AirSettings, GridPlan)>,
    pub live: bool,
    pose_changed: Option<f64>,
    pub preparing: Option<Job<LiveRun>>,
    pub run: Option<LiveRun>,
    pub snapshot: Option<Arc<SimSnapshot>>,
    /// Le résultat est stable : le calcul s'est arrêté tout seul
    pub finished: bool,
    /// Débit du GPU, millions de cellules par seconde, pour estimer les durées
    pub mlups: f64,
    pub polar: Polar,

    // 3. structure
    pub materials: Vec<Material>,
    pub structure: StructSettings,
    pub tool: Tool,
    pub solving: Option<Job<StructResult>>,
    pub solved: Option<Arc<StructResult>>,
    /// Banc d'essai de pièce, et l'essai montré en 3D
    pub bench_settings: crate::workshop::Settings,
    /// Ce avec quoi le dernier banc d'essai a été lancé
    pub benched: Option<(Pose, StructSettings, crate::workshop::Settings)>,
    pub benching: Option<Job<crate::workshop::Bench>>,
    pub bench: Option<Arc<crate::workshop::Bench>>,
    pub bench_shown: usize,
    pub(crate) bench_uploaded: Option<usize>,
    pub combined: Combined,
    combined_for: (f64, f64),
    pub speed: f64,
    pub load_factor: f64,
    pub limit: Option<SpeedLimit>,
    limit_job: Option<Job<SpeedLimit>>,
    limit_for: f64,

    // affichage
    pub view: ViewState,
    pub camera: Camera,
    pub(crate) glide: Option<(Camera, Camera, f64)>,
    pub gizmo: Gizmo,
    pub tab: Tab,
    pub open: [bool; 3],
    pub toast: Option<Toast>,
    export_dialog: Option<(Export, Job<Option<PathBuf>>)>,
    exporting: Option<(PathBuf, Job<()>)>,
    pub(crate) scalar_for: Option<SurfaceColor>,
    /// L'utilisateur manipule la vue ou un réglage : priorité à la fluidité
    pub(crate) interacting: bool,
    /// Dernier rectangle de la vue 3D
    pub viewport: egui::Rect,
    wake: egui::Context,
}

impl App {
    pub fn new(cc: &eframe::CreationContext<'_>, start: Option<Box<Options>>) -> Result<Self> {
        theme::install(&cc.egui_ctx);
        let target = cc.wgpu_render_state.clone().ok_or_else(|| anyhow::anyhow!("Aucun processeur graphique compatible."))?;
        let gpu = Gpu::new(target.adapter.clone(), target.device.clone(), target.queue.clone());
        let renderer = Renderer::new(&gpu);
        let materials = material_library();
        let first = materials.iter().find(|m| m.name.contains("PLA")).or(materials.first()).cloned();
        let material = first.unwrap_or(Material {
            name: "Personnalisé".into(),
            young: 3.5e9,
            poisson: 0.36,
            density: 1240.0,
            yield_strength: 45e6,
            ultimate_strength: 55e6,
        });
        let mut app = Self {
            gpu,
            target,
            renderer,
            texture: None,
            screen_texture: None,
            texture_dirty: false,
            model: None,
            pose: Pose::new(1.0),
            history: History::default(),
            loading: None,
            requested: None,
            then_solve: false,
            dialog: None,
            insert_dialog: None,
            bounds: None,
            air: AirSettings::default(),
            area_mode: AreaMode::Auto,
            custom_area: 0.1,
            areas: None,
            areas_job: None,
            plan: None,
            live: false,
            pose_changed: None,
            preparing: None,
            run: None,
            snapshot: None,
            finished: false,
            mlups: 250.0,
            polar: Polar::default(),
            materials,
            structure: StructSettings::new(material),
            tool: Tool::None,
            solving: None,
            solved: None,
            bench_settings: Default::default(),
            benched: None,
            benching: None,
            bench: None,
            bench_shown: 0,
            bench_uploaded: None,
            combined: Combined::default(),
            combined_for: (0.0, 0.0),
            speed: 20.0,
            load_factor: 1.0,
            limit: None,
            limit_job: None,
            limit_for: 0.0,
            view: ViewState {
                surface: SurfaceColor::Plain,
                smoke_on: true,
                smoke: SmokeSettings { density: 0.5, opacity: 0.7, color_by_speed: true },
                lines_on: false,
                lines: StreamlineSettings { count: 30, height: Some(0.5) },
                slice_on: false,
                slice: SliceSettings { axis: SliceAxis::Y, position: 0.5, quantity: aero_render::Quantity::Speed, opacity: 0.6 },
                vortices_on: false,
                vortices: VortexSettings { threshold: 0.5, opacity: 0.8 },
                handles: true,
                ghost: true,
                deform: true,
                amplification: None,
            },
            camera: Camera::default(),
            glide: None,
            gizmo: Gizmo::default(),
            tab: Tab::Air,
            open: [true, false, false],
            toast: None,
            export_dialog: None,
            exporting: None,
            scalar_for: None,
            interacting: false,
            viewport: egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(800.0, 600.0)),
            wake: cc.egui_ctx.clone(),
        };
        app.renderer.set_object(None);
        if let Some(o) = start {
            app.load(o.origin.clone());
            app.requested = Some(o);
        }
        Ok(app)
    }

    pub(crate) fn waker(&self) -> impl Fn() + Send + 'static + use<> {
        let ctx = self.wake.clone();
        move || ctx.request_repaint()
    }
    fn now(&self) -> f64 {
        self.wake.input(|i| i.time)
    }
    pub fn say(&mut self, text: impl Into<String>, error: bool) {
        let until = self.now() + if error { 12.0 } else { 6.0 };
        self.toast = Some(Toast { text: text.into(), error, until, open: None });
    }

    // ------------------------------------------------------------ objet

    pub fn load(&mut self, origin: Origin) {
        self.loading = Some(Job::spawn(self.waker(), move |p| load_model(origin, p)));
    }

    pub fn pick_file(&mut self) {
        // la fenêtre est créée ici (fil principal), puis attendue ailleurs : l'interface reste vivante
        let dialog =
            rfd::AsyncFileDialog::new().set_title("Choisir un objet 3D").add_filter("Objets 3D", &["stl", "obj", "STL", "OBJ"]);
        let future = dialog.pick_file();
        self.dialog = Some(Job::spawn(self.waker(), move |_| Ok(pollster::block_on(future).map(|h| h.path().to_path_buf()))));
    }

    /// Choisit un tube ou un longeron noyé dans l'objet.
    pub fn pick_insert(&mut self) {
        let dialog =
            rfd::AsyncFileDialog::new().set_title("Choisir le renfort").add_filter("Objets 3D", &["stl", "obj", "STL", "OBJ"]);
        let future = dialog.pick_file();
        self.insert_dialog =
            Some(Job::spawn(self.waker(), move |_| Ok(pollster::block_on(future).map(|h| h.path().to_path_buf()))));
    }

    pub fn add_insert(&mut self, path: &std::path::Path) {
        let Some(model) = &self.model else { return };
        let carbon =
            self.materials.iter().find(|m| m.name.starts_with("Tube carbone")).unwrap_or(&self.structure.material).clone();
        match crate::engine::Reinforcement::load(path, model, carbon) {
            Ok(r) if self.structure.inserts.iter().any(|x| x.mesh.positions == r.mesh.positions) => {
                self.say("Ce renfort est déjà dans la liste.".to_string(), true)
            }
            Ok(r) => self.structure.inserts.push(r),
            Err(e) => self.say(format!("{e:#}"), true),
        }
    }

    fn install(&mut self, model: Model) {
        self.stop_run();
        self.polar = Polar { settings: self.polar.settings, ..Polar::default() };
        self.solving = None;
        self.solved = None;
        self.benching = None;
        self.bench = None;
        self.limit = None;
        self.structure.zones.clear();
        self.structure.forces.clear();
        self.structure.inserts.clear();
        if self.structure.attachment == Attachment::Zones {
            self.structure.attachment = Attachment::Free;
        }
        self.tool = Tool::None;
        self.areas = None;
        self.areas_job = None;
        self.bounds = None;
        self.plan = None;
        self.toast = None;
        self.view.surface = SurfaceColor::Plain;
        self.view.handles = true;
        self.scalar_for = None;
        self.pose = Pose::new(model.default_scale());
        self.air.ground = Ground::None;
        self.air.cg = None;
        if let Some(h) = &model.hints {
            self.air.speed = h.speed;
            self.air.ground = if h.on_ground { Ground::Moving } else { Ground::None };
            self.pose.pitch = h.pitch_deg;
        }
        let lift = if self.air.ground == Ground::None { 0.25 * model.longest() * self.pose.scale } else { 0.0 };
        self.pose.set_height(&model.source, lift);
        self.history.reset(self.pose);
        self.renderer.set_object(Some(&model.display));
        self.renderer.set_transform(self.pose.matrix());
        self.model = Some(Arc::new(model));
        self.open = [true, true, false];
        self.tab = Tab::Air;
        self.then_solve = false;
        if let Some(o) = self.requested.take() {
            self.apply(&o);
        }
        self.frame_object(false);
    }

    /// Applique les réglages de la ligne de commande et, si c'est demandé, lance les calculs.
    fn apply(&mut self, o: &Options) {
        let Some(model) = self.model.clone() else { return };
        (self.pose, self.air) = o.placement(&model);
        (self.area_mode, self.custom_area) = (o.area_mode, o.custom_area);
        let mut ready = true;
        match o.structure() {
            Ok(s) => self.structure = s,
            Err(e) => (ready, _) = (false, self.say(format!("{e:#}"), true)),
        }
        match o.reinforcements(&model) {
            Ok(r) => self.structure.inserts = r,
            Err(e) => (ready, _) = (false, self.say(format!("{e:#}"), true)),
        }
        if let Some(p) = o.polar {
            self.polar.settings = p;
        }
        self.history.reset(self.pose);
        self.renderer.set_transform(self.pose.matrix());
        if o.launch && ready {
            self.start();
            self.then_solve = o.stress;
        }
    }

    pub fn world_bounds(&mut self) -> Aabb {
        let Some(model) = &self.model else { return Aabb::EMPTY };
        match &self.bounds {
            Some((pose, b)) if *pose == self.pose => *b,
            _ => {
                let b = self.pose.bounds(&model.source);
                self.bounds = Some((self.pose, b));
                b
            }
        }
    }
    pub fn height(&mut self) -> f64 {
        f64::from(self.world_bounds().min.z)
    }
    /// Plus grande dimension réelle, m
    pub fn size(&self) -> f64 {
        self.model.as_ref().map_or(1.0, |m| m.longest() * self.pose.scale)
    }

    /// Modifie le placement ; un objet posé reste posé.
    pub fn edit_pose(&mut self, change: impl FnOnce(&mut Pose)) {
        if let Some(model) = &self.model {
            self.pose.change_keeping_contact(&model.source, change);
        }
    }
    pub fn set_height(&mut self, height: f64) {
        if let Some(model) = &self.model {
            self.pose.set_height(&model.source, height);
        }
    }
    pub fn commit_pose(&mut self) {
        self.history.commit(self.pose);
    }
    pub fn undo(&mut self) {
        if let Some(p) = self.history.undo() {
            self.pose = p;
        }
    }
    pub fn redo(&mut self) {
        if let Some(p) = self.history.redo() {
            self.pose = p;
        }
    }

    /// Le sol choisi dit aussi où est l'objet : posé dessus, ou en l'air.
    pub fn set_ground(&mut self, ground: Ground) {
        let before = std::mem::replace(&mut self.air.ground, ground);
        let (height, size) = (self.height(), self.size());
        if before == Ground::None && ground != Ground::None {
            self.set_height(0.0);
        } else if before != Ground::None && ground == Ground::None && height < 0.05 * size {
            self.set_height(0.25 * size);
        }
        self.commit_pose();
    }

    pub fn frame_object(&mut self, smooth: bool) {
        let bounds = self.world_bounds();
        if bounds.is_empty() {
            return;
        }
        let mut goal = self.camera;
        // un peu d'air autour de l'objet : la flèche du vent reste visible
        let (arrow, _) = self.wind_arrow();
        goal.frame(
            bounds.expanded(0.02 * bounds.diagonal()).including(arrow),
            self.viewport.width() / self.viewport.height().max(1.0),
        );
        self.move_camera(goal, smooth);
    }
    pub fn move_camera(&mut self, goal: Camera, smooth: bool) {
        if smooth {
            self.glide = Some((self.camera, goal, self.now()));
        } else {
            self.camera = goal;
            self.glide = None;
        }
    }

    // ------------------------------------------------------------ air

    pub fn areas(&self) -> Option<Areas> {
        self.areas.map(|a| a.1)
    }
    pub fn reference_area(&self) -> Option<(f64, &'static str)> {
        match (self.areas(), self.area_mode) {
            (_, AreaMode::Custom) => Some((self.custom_area.max(1e-9), "valeur choisie")),
            (Some(a), mode) => Some(a.choose(mode, self.custom_area, self.air.ground)),
            _ => None,
        }
    }

    /// Grille prévue pour les réglages actuels (calcul instantané, mémorisé).
    pub fn plan(&mut self) -> Option<&GridPlan> {
        self.model.as_ref()?;
        let bounds = self.world_bounds();
        let fresh = self.plan.as_ref().is_some_and(|(p, a, _)| *p == self.pose && *a == self.air);
        if !fresh {
            let case = CaseSetup {
                mesh: Arc::new(TriMesh { positions: vec![bounds.min, bounds.max], triangles: vec![[0, 1, 0]] }),
                flow: self.air.flow(),
                ground: self.air.ground,
                quality: self.air.quality,
                boundary_layer: self.air.boundary_layer,
                moment_point: self.pose.position,
            };
            self.plan = Some((self.pose, self.air.clone(), aero_cfd::plan(&case)));
        }
        self.plan.as_ref().map(|p| &p.2)
    }

    pub fn stop_run(&mut self) {
        self.preparing = None;
        self.run = None;
        self.snapshot = None;
        self.finished = false;
        self.renderer.set_probe_buffer(None);
    }

    pub fn start(&mut self) {
        let Some(model) = self.model.clone() else { return };
        self.commit_pose();
        self.stop_run();
        self.pose_changed = None;
        self.polar.job = None;
        let (gpu, pose, air) = (self.gpu.clone(), self.pose, self.air.clone());
        self.preparing = Some(Job::spawn(self.waker(), move |p| start_run(&gpu, &model, &pose, &air, p)));
        self.tab = Tab::Air;
        self.view.handles = self.live;
        self.tool = Tool::None;
    }

    /// Le résultat affiché ne correspond plus aux réglages.
    pub fn run_stale(&self) -> bool {
        self.run.as_ref().is_some_and(|r| r.info.pose != self.pose || r.info.air != self.air)
    }
    /// Le champ d'écoulement correspond encore à la position de l'objet.
    pub fn flow_visible(&self) -> bool {
        self.run.as_ref().is_some_and(|r| r.info.pose == self.pose)
    }
    pub fn set_running(&mut self, running: bool) {
        if let Some(r) = &self.run {
            r.handle.set_running(running);
        }
    }
    pub fn is_running(&self) -> bool {
        self.run.as_ref().is_some_and(|r| r.handle.is_running()) && !self.failed()
    }
    pub fn failed(&self) -> bool {
        matches!(self.snapshot.as_ref().map(|s| &s.state), Some(SimState::Failed(_)))
    }
    /// Durée totale prévue d'un calcul au débit actuel, s
    pub fn estimate(&self, info: &CaseInfo) -> Option<f64> {
        (self.mlups > 0.0).then(|| 12.0 * info.updates_per_length / (self.mlups * 1e6))
    }
    pub fn aero(&self) -> Option<AeroResult> {
        aero_result(self.snapshot.as_ref()?, &self.run.as_ref()?.info, self.reference_area()?.0)
    }

    pub fn start_polar(&mut self) {
        let (Some(model), Some((area, label))) = (self.model.clone(), self.reference_area()) else { return };
        self.stop_run();
        let points = Arc::new(Mutex::new(Vec::new()));
        self.polar.points = points.clone();
        self.polar.about = format!(
            "{} · {} · précision {} · surface de référence {} ({label})",
            crate::format::unit(crate::format::trimmed(self.air.speed, 1), "m/s"),
            self.air.fluid_label(),
            self.polar.settings.quality.label().to_lowercase(),
            crate::format::unit(crate::format::sig(area, 3), "m²")
        );
        let (gpu, pose, air, settings) = (self.gpu.clone(), self.pose, self.air.clone(), self.polar.settings);
        let wake = self.waker();
        self.polar.job = Some(Job::spawn(self.waker(), move |p| {
            run_polar(&gpu, &model, &pose, &air, &settings, area, p, |point| {
                points.lock().unwrap_or_else(|e| e.into_inner()).push(point);
                wake();
            })
        }));
    }
    pub fn polar_points(&self) -> Vec<PolarPoint> {
        self.polar.points.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    // ------------------------------------------------------------ structure

    /// Les efforts de l'air sont-ils utilisables pour la structure ?
    pub fn air_loads_ready(&self) -> bool {
        self.flow_visible() && self.snapshot.as_ref().is_some_and(|s| s.mean.is_some()) && !self.failed()
    }
    pub fn solve(&mut self) {
        let Some(model) = self.model.clone() else { return };
        let air = self.run.as_ref().filter(|_| self.air_loads_ready()).map(|r| (r.handle.clone(), r.info.flow.speed));
        let (pose, settings) = (self.pose, self.structure.clone());
        self.tool = Tool::None;
        self.solving = Some(Job::spawn(self.waker(), move |p| {
            p.stage("Lecture des efforts de l'air");
            let loads = air.map(|(handle, v)| handle.read_wall_loads().map(|l| (l, v))).transpose()?;
            solve_structure(&model, &pose, &settings, loads, p)
        }));
        self.tab = Tab::Structure;
    }
    pub fn start_bench(&mut self) {
        let Some(model) = self.model.clone() else { return };
        let (pose, structure, settings) = (self.pose, self.structure.clone(), self.bench_settings);
        self.benched = Some((pose, structure.clone(), settings));
        self.bench = None;
        self.benching = Some(Job::spawn(self.waker(), move |p| {
            p.stage("Essais de la pièce");
            crate::workshop::bench(&model, &pose, &structure, &settings, p)
        }));
    }
    /// Essai montré en 3D, quand l'onglet du banc est ouvert.
    pub fn bench_trial(&self) -> Option<&crate::workshop::Trial> {
        self.bench.as_ref().filter(|_| self.tab == Tab::Bench)?.trials.get(self.bench_shown)
    }
    /// Le banc d'essai affiché date d'avant un changement de pose, de matière, de renfort ou d'effort.
    pub fn bench_stale(&self) -> bool {
        self.benched.as_ref().is_some_and(|b| (&b.0, &b.1, &b.2) != (&self.pose, &self.structure, &self.bench_settings))
    }
    pub fn struct_stale(&self) -> bool {
        self.solved.as_ref().is_some_and(|s| s.pose != self.pose || s.settings != self.structure)
    }
    pub fn structure_visible(&self) -> bool {
        self.solved.as_ref().is_some_and(|s| s.pose == self.pose)
    }
    pub fn amplification(&self) -> f64 {
        self.view.amplification.unwrap_or_else(|| auto_amplification(f64::from(self.combined.max_displacement), self.size()))
    }

    fn install_structure(&mut self, result: StructResult) {
        self.speed = if result.speed > 0.0 { result.speed } else { self.air.speed };
        self.load_factor = 1.0;
        self.limit = None;
        self.limit_for = f64::NAN;
        self.solved = Some(Arc::new(result));
        self.combined_for = (f64::NAN, 0.0);
        self.view.surface = SurfaceColor::Stress;
        self.view.handles = false;
        self.tab = Tab::Structure;
    }

    fn update_structure(&mut self) {
        let Some(solved) = self.solved.clone() else { return };
        if self.combined_for != (self.speed, self.load_factor) {
            self.combined = solved.combined(self.speed, self.load_factor);
            self.combined_for = (self.speed, self.load_factor);
            self.scalar_for = None;
            self.renderer.set_vertex_displacement(&self.combined.displacement);
        }
        if solved.has_air() && self.limit_for != self.load_factor && self.limit_job.is_none() {
            self.limit_for = self.load_factor;
            let n = self.load_factor;
            self.limit_job = Some(Job::spawn(self.waker(), move |_| Ok(solved.speed_limit(n))));
        }
    }

    // ------------------------------------------------------------ exports

    pub fn ask_export(&mut self, what: Export) {
        let base = self.model.as_ref().map_or("aerolab".into(), |m| export::file_stem(&m.name));
        let (title, name, ext) = match what {
            Export::Report => ("Enregistrer le rapport", format!("{base} - rapport.html"), "html"),
            Export::Csv => ("Enregistrer les efforts", format!("{base} - efforts.csv"), "csv"),
            Export::Image => ("Enregistrer l'image", format!("{base}.png"), "png"),
            Export::Vtk => ("Enregistrer le champ d'air", format!("{base} - air.vtk"), "vtk"),
            Export::PolarCsv => ("Enregistrer la polaire", format!("{base} - polaire.csv"), "csv"),
        };
        let future = rfd::AsyncFileDialog::new().set_title(title).set_file_name(name).add_filter(ext, &[ext]).save_file();
        let job = Job::spawn(self.waker(), move |_| Ok(pollster::block_on(future).map(|h| h.path().to_path_buf())));
        self.export_dialog = Some((what, job));
    }

    /// Écrit un export ; les images viennent du rendu, l'écriture se fait en arrière-plan.
    pub fn export_to(&mut self, what: Export, path: PathBuf) {
        let job = match what {
            Export::Report => match self.report() {
                Ok(report) => {
                    let p = path.clone();
                    Job::spawn(self.waker(), move |_| Ok(std::fs::write(p, report.to_html())?))
                }
                Err(e) => return self.say(format!("Rapport impossible : {e:#}"), true),
            },
            Export::Image => match self.capture_view((1920, 1200)) {
                Ok(image) => {
                    let p = path.clone();
                    Job::spawn(self.waker(), move |_| Ok(image.save(p)?))
                }
                Err(e) => return self.say(format!("Image impossible : {e:#}"), true),
            },
            Export::Csv => {
                let (Some(snap), Some(run)) = (self.snapshot.clone(), &self.run) else { return };
                let (info, area, p) = (run.info.clone(), self.reference_area().map_or(1.0, |a| a.0), path.clone());
                Job::spawn(self.waker(), move |_| Ok(std::fs::write(p, export::forces_csv(&snap, &info, area))?))
            }
            Export::PolarCsv => {
                let (points, p) = (self.polar_points(), path.clone());
                Job::spawn(self.waker(), move |_| Ok(std::fs::write(p, export::polar_csv(&points))?))
            }
            Export::Vtk => {
                let Some(run) = &self.run else { return };
                let (handle, info, p) = (run.handle.clone(), run.info.clone(), path.clone());
                Job::spawn(self.waker(), move |_| export::write_vtk(&p, &handle.read_field(VisMode::Mean)?, &info).map(|_| ()))
            }
        };
        self.exporting = Some((path, job));
    }

    // ------------------------------------------------------------ à chaque image

    /// Fait avancer les tâches de fond et décide du prochain réveil.
    pub(crate) fn tick(&mut self, ctx: &egui::Context) {
        let now = self.now();
        if let Some(Ok(Some(path))) = take_finished(&mut self.dialog) {
            self.load(Origin::File(path));
        }
        if let Some(Ok(Some(path))) = take_finished(&mut self.insert_dialog) {
            self.add_insert(&path);
        }
        match take_finished(&mut self.loading) {
            Some(Ok(model)) => self.install(model),
            Some(Err(e)) => self.say(format!("{e:#}"), true),
            None => {}
        }
        match take_finished(&mut self.preparing) {
            Some(Ok(run)) => {
                self.renderer.set_probe_buffer(Some(run.probe_buffer.clone()));
                self.snapshot = Some(run.handle.snapshot());
                self.run = Some(run);
                self.finished = false;
                self.view.surface = SurfaceColor::Pressure;
            }
            Some(Err(e)) => {
                // sinon le mode direct recommencerait sans fin
                self.live = false;
                self.say(format!("La soufflerie n'a pas démarré : {e:#}"), true);
            }
            None => {}
        }
        match take_finished(&mut self.benching) {
            Some(Ok(b)) => {
                self.bench_shown = (0..b.trials.len())
                    .min_by(|&i, &j| {
                        (b.trials[i].breaks_at / b.trials[i].load).total_cmp(&(b.trials[j].breaks_at / b.trials[j].load))
                    })
                    .unwrap_or(0);
                self.bench_uploaded = None;
                self.view.handles = false;
                self.bench = Some(Arc::new(b));
            }
            Some(Err(e)) => self.say(format!("{e:#}"), true),
            None => {}
        }
        match take_finished(&mut self.solving) {
            Some(Ok(result)) => self.install_structure(result),
            Some(Err(e)) => self.say(format!("{e:#}"), true),
            None => {}
        }
        if let Some(Ok(limit)) = take_finished(&mut self.limit_job) {
            self.limit = Some(limit);
        }
        if let Some(Err(e)) = take_finished(&mut self.polar.job) {
            self.say(format!("Polaire interrompue : {e:#}"), true);
        }
        if let Some((what, job)) = &self.export_dialog
            && let Some(answer) = job.poll()
        {
            let what = *what;
            self.export_dialog = None;
            if let Ok(Some(path)) = answer {
                self.export_to(what, path);
            }
        }
        if let Some((path, job)) = &self.exporting
            && let Some(done) = job.poll()
        {
            let path = path.clone();
            self.exporting = None;
            match done {
                Ok(()) => {
                    let name = path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
                    self.say(format!("Enregistré : {name}"), false);
                    if let (Some(t), true) = (&mut self.toast, path.extension().is_some_and(|e| e == "html" || e == "png")) {
                        t.open = Some(path);
                    }
                }
                Err(e) => self.say(format!("Enregistrement impossible : {e:#}"), true),
            }
        }
        if self.toast.as_ref().is_some_and(|t| now > t.until) {
            self.toast = None;
        }
        self.follow_run();
        self.follow_pose(now);
        self.update_structure();
        self.schedule(ctx, now);
    }

    fn follow_run(&mut self) {
        let (stale, flow_visible) = (self.run_stale(), self.flow_visible());
        let Some(run) = &self.run else { return };
        let snap = run.handle.snapshot();
        if snap.mlups > 1.0 && snap.state != SimState::Paused {
            self.mlups = f64::from(snap.mlups);
        }
        if snap.progress >= 1.0 && !self.finished {
            // résultat stable : on rend le GPU, et on montre l'écoulement moyen
            self.finished = true;
            run.handle.set_running(false);
            run.handle.set_vis_mode(VisMode::Mean);
            if std::mem::take(&mut self.then_solve) {
                self.snapshot = Some(snap);
                return self.solve();
            }
        }
        if stale && !flow_visible && run.handle.is_running() {
            run.handle.set_running(false);
        }
        run.handle.set_gpu_budget_ms(if self.interacting { 7.0 } else { 26.0 });
        self.snapshot = Some(snap);
    }

    fn follow_pose(&mut self, now: f64) {
        let Some(model) = self.model.clone() else { return };
        self.renderer.set_transform(self.pose.matrix());
        // surfaces de référence, recalculées quand l'objet ne bouge plus
        if let Some(Ok(done)) = take_finished(&mut self.areas_job) {
            self.areas = Some(done);
        }
        let fresh = self.areas.is_some_and(|(p, _)| Pose { position: self.pose.position, ..p } == self.pose);
        if !fresh && self.areas_job.is_none() && !self.gizmo.is_dragging() {
            let (mesh, pose) = (model.source.clone(), self.pose);
            self.areas_job = Some(Job::spawn(self.waker(), move |_| Ok((pose, engine::areas(&mesh, &pose)))));
        }
        // mode direct : un aperçu repart une demi-seconde après la fin du geste
        if !self.live {
            self.pose_changed = None;
            return;
        }
        let wanted = self.preparing.is_none()
            && self.polar.job.is_none()
            && self.solving.is_none()
            && self.run.as_ref().is_none_or(|r| r.info.pose != self.pose || r.info.air != self.air);
        if !wanted {
            self.pose_changed = None;
        } else if self.interacting || self.gizmo.is_dragging() || self.pose_changed.is_none() {
            self.pose_changed = Some(now);
        } else if self.pose_changed.is_some_and(|t| now - t > 0.5) {
            self.air.quality = Quality::Preview;
            self.start();
        }
    }

    fn schedule(&self, ctx: &egui::Context, _now: f64) {
        use std::time::Duration;
        let background = self.loading.is_some()
            || self.preparing.is_some()
            || self.solving.is_some()
            || self.benching.is_some()
            || self.polar.job.is_some()
            || self.exporting.is_some();
        let flowing = self.flow_visible() && (self.view.smoke_on || self.is_running());
        if self.glide.is_some() || self.gizmo.is_dragging() {
            ctx.request_repaint();
        } else if flowing {
            // fenêtre à l'arrière-plan : la fumée peut attendre
            let focused = ctx.input(|i| i.focused);
            ctx.request_repaint_after(Duration::from_millis(if focused { 25 } else { 150 }));
        } else if background || self.is_running() || self.pose_changed.is_some() {
            ctx.request_repaint_after(Duration::from_millis(100));
        } else if self.toast.is_some() {
            ctx.request_repaint_after(Duration::from_millis(500));
        }
    }

    pub fn load_sample(&mut self, sample: Sample) {
        self.load(Origin::Sample(sample));
    }
    pub fn state_text(&self) -> String {
        if let Some(j) = &self.preparing {
            let s = j.progress.current_stage();
            return if s.is_empty() { "Préparation".into() } else { crate::format::typo(&s) };
        }
        if let Some(j) = &self.polar.job {
            return format!("Polaire{}: {}", crate::format::NNBSP, crate::format::typo(&j.progress.current_stage()));
        }
        let Some(s) = &self.snapshot else { return if self.model.is_some() { "Prêt".into() } else { "Aucun objet".into() } };
        if self.run_stale() {
            return "Résultat périmé : les réglages ont changé".replace(" :", "\u{202F}:");
        }
        match &s.state {
            SimState::Failed(_) => "Calcul interrompu".into(),
            _ if self.finished && !self.is_running() => "Résultat stable".into(),
            SimState::Paused => "En pause".into(),
            SimState::Settling => "Le vent s’établit".into(),
            SimState::Averaging => "Moyenne en cours".into(),
            SimState::Converged => "Résultat stable, moyenne affinée".into(),
        }
    }
}

impl eframe::App for App {
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.tick(ctx);
    }
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        crate::ui::show(self, ui);
    }
    fn clear_color(&self, _visuals: &egui::Visuals) -> [f32; 4] {
        theme::PANEL.to_normalized_gamma_f32()
    }
}

// ---------------------------------------------------------------- rapport

impl App {
    /// Rassemble tout ce qui est à jour : entrées, résultats, images.
    pub fn report(&mut self) -> Result<crate::report::Report> {
        use crate::report::{Figure, Report, StructView};
        let model = self.model.clone().ok_or_else(|| anyhow::anyhow!("aucun objet"))?;
        let height = self.height();
        let mut report = Report::new(&model, &self.pose, height);
        let (flow, structure) = (self.flow_visible() && !self.run_stale(), self.structure_visible());
        if let (true, Some(r), Some(run), Some(snap)) = (flow, self.aero(), &self.run, &self.snapshot) {
            let label = self.reference_area().map_or("", |a| a.1);
            report.add_air(&run.info, &r, label, &snap.warnings);
        }
        if let (true, Some(solved)) = (structure, &self.solved) {
            let view = StructView {
                result: solved,
                combined: &self.combined,
                speed: self.speed,
                load_factor: self.load_factor,
                limit: self.limit,
            };
            report.add_structure(&view);
        }
        report.polar = self.polar_points();
        report.polar_about.clone_from(&self.polar.about);
        if let (true, Some(aero), Some(run), Some(areas)) = (flow, self.aero(), &self.run, self.areas()) {
            let solved = self.solved.as_ref().filter(|_| structure);
            let combined = solved.map(|s| s.combined(run.info.flow.speed, 1.0));
            let speed = run.info.flow.speed;
            let view = solved.zip(combined.as_ref());
            let view = view.map(|(result, combined)| StructView { result, combined, speed, load_factor: 1.0, limit: None });
            report.diagnosis = Some(crate::diagnostic::diagnose(&crate::diagnostic::Inputs {
                model: &model,
                info: &run.info,
                aero: &aero,
                polar: &report.polar,
                structure: view.as_ref(),
                wall: &run.handle.read_wall_loads()?,
                probes: &run.handle.read_probes()?,
                planform: areas.planform,
                mass: None,
                top_speed: None,
            }));
        }

        let shown = self.view.surface;
        let camera = {
            let mut c = Camera::default();
            let b = self.world_bounds();
            c.frame(b, 1400.0 / 840.0);
            c.zoom(1.2, None);
            c
        };
        let mut shots = Vec::new();
        if flow {
            shots.push((
                SurfaceColor::Pressure,
                false,
                "Pression de l’air sur l’objet : en rouge elle pousse, en bleu elle aspire.",
            ));
            shots.push((SurfaceColor::Pressure, true, "Trajet de l’air autour de l’objet, coloré selon sa vitesse."));
        }
        if structure {
            shots.push((SurfaceColor::Stress, false, "Contraintes dans la matière : plus c’est chaud, plus l’objet force."));
        }
        if shots.is_empty() {
            shots.push((SurfaceColor::Plain, false, "Objet testé."));
        }
        for (surface, lines, caption) in shots {
            self.view.surface = surface;
            self.scalar_for = None;
            let mut s = self.view_settings();
            (s.smoke, s.vortices, s.slice, s.show_tunnel) = (None, None, None, false);
            s.streamlines = lines.then_some(crate::report::FLOW_LINES);
            let image = self.capture_with((1400, 840), &s, Some(camera));
            match image.and_then(|i| Figure::new(caption, &i)) {
                Ok(f) => report.figures.push(f),
                Err(e) => log::warn!("image du rapport : {e:#}"),
            }
        }
        self.view.surface = shown;
        self.scalar_for = None;
        Ok(report)
    }
}
