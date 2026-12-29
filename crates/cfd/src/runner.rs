//! Simulation pilotée par un fil dédié : l'interface envoie des ordres et lit des instantanés.

use crate::stats::{StopRule, drifting, summarize};
use crate::{ForceSample, Gpu, MeanLoads, Prepared, Simulation, VisFields};
use aero_geom::GridSpec;
use anyhow::{Context, anyhow};
use glam::Vec3;
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering::Relaxed};
use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

#[derive(Clone, Debug, PartialEq)]
pub enum SimState {
    /// Le vent s'établit : les efforts ne sont pas encore significatifs.
    Settling,
    /// Moyenne en cours.
    Averaging,
    /// Moyenne stable : résultat exploitable (le calcul peut continuer).
    Converged,
    Paused,
    /// Le calcul a divergé ; message pour l'utilisateur.
    Failed(String),
}

/// Point de surface où l'on veut la pression et le frottement (position et normale sortante, repère soufflerie, m).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Probe {
    pub position: [f32; 3],
    pub normal: [f32; 3],
}

/// `[Cp, Cfx, Cfy, Cfz]` : coefficient de pression et vecteur de frottement pariétal, rapportés à q = ½ρV².
/// Contrainte exercée sur la surface : `q * (-Cp * normale + Cf)`.
pub type ProbeSample = [f32; 4];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VisMode {
    /// Champ instantané (tourbillons visibles)
    Instant,
    /// Champ moyen (lignes de courant lisses)
    Mean,
}

#[derive(Clone, Debug)]
pub struct SimSnapshot {
    pub state: SimState,
    /// Temps physique simulé, s
    pub time: f64,
    /// Longueurs d'objet parcourues par l'air
    pub t_star: f64,
    /// 0..1 jusqu'au résultat stable
    pub progress: f32,
    pub mlups: f32,
    pub history: Arc<Vec<ForceSample>>,
    pub mean: Option<MeanLoads>,
    /// Remarques en français sur la fiabilité (résolution, Mach, effet de blocage...)
    pub warnings: Vec<String>,
}

/// Copie CPU du champ, pour l'export et l'analyse.
pub struct FieldSnapshot {
    /// Du plus grossier au plus fin ; données `[u/V, v/V, w/V, Cp]` par cellule.
    pub levels: Vec<(GridSpec, Vec<[f32; 4]>)>,
}

/// Ordre exécuté par le fil de simulation entre deux lots.
type Job = Box<dyn FnOnce(&mut Simulation) + Send>;

struct Shared {
    running: AtomicBool,
    stop: AtomicBool,
    mean_view: AtomicBool,
    budget_ms: AtomicU32,
    jobs: Mutex<Vec<Job>>,
    wake: Condvar,
    snapshot: Mutex<Arc<SimSnapshot>>,
}

/// Arrête le fil quand la dernière poignée disparaît.
struct Guard {
    shared: Arc<Shared>,
    vis: Arc<VisFields>,
}

impl Drop for Guard {
    fn drop(&mut self) {
        self.shared.stop.store(true, Relaxed);
        self.shared.wake.notify_all();
    }
}

/// Poignée clonable vers la simulation en cours. La simulation s'arrête quand la dernière poignée disparaît.
#[derive(Clone)]
pub struct SimHandle(Arc<Guard>);

impl SimHandle {
    /// Envoie le cas au GPU et lance le calcul.
    pub fn spawn(gpu: &Gpu, prepared: Prepared) -> anyhow::Result<Self> {
        let warnings = prepared.reliability_warnings();
        let sim = Simulation::new(gpu, prepared)?;
        let vis = sim.vis.clone();
        let snapshot = SimSnapshot {
            state: SimState::Settling,
            time: 0.0,
            t_star: 0.0,
            progress: 0.0,
            mlups: 0.0,
            history: Arc::default(),
            mean: None,
            warnings,
        };
        let shared = Arc::new(Shared {
            running: AtomicBool::new(true),
            stop: AtomicBool::new(false),
            mean_view: AtomicBool::new(false),
            budget_ms: AtomicU32::new(12f32.to_bits()),
            jobs: Mutex::default(),
            wake: Condvar::new(),
            snapshot: Mutex::new(Arc::new(snapshot)),
        });
        let for_thread = shared.clone();
        std::thread::Builder::new()
            .name("soufflerie".into())
            .spawn(move || Worker::new(sim, for_thread).run())
            .context("impossible de lancer le fil de simulation")?;
        Ok(Self(Arc::new(Guard { shared, vis })))
    }

    pub fn set_running(&self, running: bool) {
        self.0.shared.running.store(running, Relaxed);
        self.0.shared.wake.notify_all();
    }
    pub fn is_running(&self) -> bool {
        self.0.shared.running.load(Relaxed)
    }
    /// Temps GPU maximal par lot, en ms : petit (6 à 8) quand l'utilisateur manipule la vue, grand (30) sinon.
    pub fn set_gpu_budget_ms(&self, ms: f32) {
        self.0.shared.budget_ms.store(ms.clamp(1.0, 200.0).to_bits(), Relaxed);
    }
    pub fn set_vis_mode(&self, mode: VisMode) {
        self.0.shared.mean_view.store(mode == VisMode::Mean, Relaxed);
        // rafraîchit l'affichage même en pause
        self.post(move |sim| sim.publish(mode));
    }
    pub fn snapshot(&self) -> Arc<SimSnapshot> {
        self.0.shared.snapshot.lock().unwrap().clone()
    }
    /// Champs 3D pour l'affichage, rafraîchis en continu par le fil de simulation.
    pub fn vis(&self) -> Arc<VisFields> {
        self.0.vis.clone()
    }

    fn post(&self, job: impl FnOnce(&mut Simulation) + Send + 'static) {
        self.0.shared.jobs.lock().unwrap().push(Box::new(job));
        self.0.shared.wake.notify_all();
    }
    /// Exécute `f` dans le fil de simulation et attend sa réponse.
    fn ask<T: Send + 'static>(&self, f: impl FnOnce(&mut Simulation) -> T + Send + 'static) -> anyhow::Result<T> {
        let (tx, rx): (Sender<T>, _) = channel();
        self.post(move |sim| {
            let _ = tx.send(f(sim));
        });
        rx.recv().map_err(|_| anyhow!("la simulation est arrêtée"))
    }

    /// Points de surface à suivre. Le tampon GPU de résultats (un `vec4<f32>` par sonde, voir [`ProbeSample`]) est mis à jour en
    /// continu, selon le mode d'affichage.
    pub fn set_probes(&self, probes: Arc<Vec<Probe>>) -> anyhow::Result<wgpu::Buffer> {
        self.ask(move |sim| sim.set_probes(&probes))
    }
    /// Dernières valeurs **moyennes** aux sondes (bloquant quelques ms).
    pub fn read_probes(&self) -> anyhow::Result<Vec<ProbeSample>> {
        self.ask(|sim| sim.read_probes())?
    }
    /// Efforts moyens (N) répartis sur la surface : point d'application et force. Leur somme est exactement l'effort total mesuré,
    /// c'est donc le chargement à donner au calcul de structure.
    pub fn read_wall_loads(&self) -> anyhow::Result<Vec<(Vec3, Vec3)>> {
        self.ask(|sim| sim.read_wall_loads())?
    }
    /// Champ complet (bloquant, à appeler hors du fil d'interface).
    pub fn read_field(&self, mode: VisMode) -> anyhow::Result<FieldSnapshot> {
        Ok(FieldSnapshot { levels: self.ask(move |sim| sim.read_field(mode))?? })
    }
}

/// Boucle du fil de simulation.
struct Worker {
    sim: Simulation,
    shared: Arc<Shared>,
    rule: StopRule,
    history: Arc<Vec<ForceSample>>,
    /// Premier échantillon de la fenêtre de moyenne
    window: Option<usize>,
    converged: bool,
    failed: Option<String>,
    mean: Option<MeanLoads>,
    /// Débit mesuré, mises à jour de cellules par seconde
    rate: f64,
}

/// Lots soumis d'avance, pour que le GPU ne reste jamais sans travail.
const IN_FLIGHT: usize = 2;
const PUBLISH_EVERY: Duration = Duration::from_millis(30);
const REPORT_EVERY: Duration = Duration::from_millis(60);

impl Worker {
    fn new(sim: Simulation, shared: Arc<Shared>) -> Self {
        let rule = StopRule::for_quality(sim.prepared.case.quality);
        Self { sim, shared, rule, history: Arc::default(), window: None, converged: false, failed: None, mean: None, rate: 5e7 }
    }

    fn run(mut self) {
        let mut flight = VecDeque::new();
        let (mut last_done, mut last_publish, mut last_report) = (Instant::now(), None::<Instant>, None::<Instant>);
        while !self.shared.stop.load(Relaxed) {
            let jobs = std::mem::take(&mut *self.shared.jobs.lock().unwrap());
            jobs.into_iter().for_each(|job| job(&mut self.sim));
            let active = self.shared.running.load(Relaxed) && self.failed.is_none();
            if active {
                let budget = f64::from(f32::from_bits(self.shared.budget_ms.load(Relaxed))) * 1e-3;
                if flight.is_empty() {
                    last_done = Instant::now();
                }
                flight.push_back(self.sim.submit((self.rate * budget) as u64));
            }
            if flight.len() >= if active { IN_FLIGHT } else { 1 }
                && let Some(batch) = flight.pop_front()
            {
                let updates = batch.updates as f64;
                match self.sim.collect(batch) {
                    Ok(samples) => self.ingest(samples),
                    Err(e) => self.failed = Some(format!("{e:#}")),
                }
                let dt = last_done.elapsed().as_secs_f64().max(1e-5);
                last_done = Instant::now();
                self.rate = 0.8 * self.rate + 0.2 * (updates / dt).clamp(1e6, 5e9);
            }
            if last_publish.is_none_or(|t| t.elapsed() > PUBLISH_EVERY) && (active || last_publish.is_none()) {
                let mean = self.shared.mean_view.load(Relaxed);
                self.sim.publish(if mean { VisMode::Mean } else { VisMode::Instant });
                last_publish = Some(Instant::now());
            }
            if last_report.is_none_or(|t| t.elapsed() > REPORT_EVERY) || !active {
                self.report();
                last_report = Some(Instant::now());
            }
            if !active && flight.is_empty() {
                let jobs = self.shared.jobs.lock().unwrap();
                if jobs.is_empty() && !self.shared.stop.load(Relaxed) {
                    let _ = self.shared.wake.wait_timeout(jobs, Duration::from_millis(200));
                }
            }
        }
    }

    fn ingest(&mut self, samples: Vec<(f64, crate::Loads)>) {
        if samples.is_empty() {
            return;
        }
        let case = &self.sim.prepared.case;
        let scale = case.flow.speed / self.sim.prepared.plan.body_length;
        let size = case.mesh.aabb().size().as_dvec3();
        // aucun corps réel n'approche un coefficient de 50 : au-delà, le calcul a perdu pied
        let limit = 50.0 * case.flow.dynamic_pressure() * size.max_element().powi(2);
        let history = Arc::make_mut(&mut self.history);
        for (time, loads) in samples {
            if !loads.force.is_finite() || loads.force.length() > limit {
                self.failed = Some(
                    "Le calcul est devenu instable. Essaie une qualité plus fine, ou vérifie que l'objet est à la bonne échelle."
                        .into(),
                );
                return;
            }
            history.push(ForceSample { time, t_star: time * scale, loads });
        }
        self.update_statistics();
    }

    fn update_statistics(&mut self) {
        let now = self.history[self.history.len() - 1].t_star;
        let Some(start) = self.window else {
            if now >= self.rule.settle {
                self.window = Some(self.history.len());
                self.sim.restart_averaging();
            }
            return;
        };
        let window = &self.history[start..];
        self.mean = summarize(window);
        let Some(mean) = &self.mean else { return };
        // sillage encore en train de s'établir : repartir d'une fenêtre neuve plutôt que de moyenner le démarrage
        if mean.window >= self.rule.min_window && now < 0.6 * self.rule.max_time && !self.converged && drifting(window) {
            self.window = Some(self.history.len());
            self.mean = None;
            self.sim.restart_averaging();
            return;
        }
        let steady = mean.window >= self.rule.min_window && mean.relative_error() <= self.rule.tolerance;
        self.converged |= steady || now >= self.rule.max_time;
    }

    fn progress(&self) -> f32 {
        const SETTLING: f64 = 0.35;
        let t = self.history.last().map_or(0.0, |s| s.t_star);
        let value = match (&self.mean, self.converged) {
            (_, true) => 1.0,
            (None, _) => SETTLING * (t / self.rule.settle).min(1.0),
            (Some(m), _) => {
                let precision = (self.rule.tolerance / m.relative_error().max(1e-9)).powi(2);
                let done = (m.window / self.rule.min_window).min(precision).max(t / self.rule.max_time);
                SETTLING + (1.0 - SETTLING) * done.min(0.99)
            }
        };
        value as f32
    }

    fn report(&self) {
        let state = match (&self.failed, self.shared.running.load(Relaxed)) {
            (Some(message), _) => SimState::Failed(message.clone()),
            (None, false) => SimState::Paused,
            _ if self.converged => SimState::Converged,
            _ if self.mean.is_some() => SimState::Averaging,
            _ => SimState::Settling,
        };
        let mut slot = self.shared.snapshot.lock().unwrap();
        let mut warnings = slot.warnings.clone();
        const UNSTEADY: &str = "L'écoulement reste très instable : la moyenne garde une incertitude de";
        if let (true, Some(m)) = (self.converged, &self.mean)
            && m.relative_error() > 1.5 * self.rule.tolerance
            && !warnings.iter().any(|w| w.starts_with(UNSTEADY))
        {
            warnings.push(format!("{UNSTEADY} ±{:.0} %.", 100.0 * m.relative_error()));
        }
        *slot = Arc::new(SimSnapshot {
            state,
            time: self.sim.time(),
            t_star: self.sim.t_star(),
            progress: self.progress(),
            mlups: (self.rate * 1e-6) as f32,
            history: self.history.clone(),
            mean: self.mean,
            warnings,
        });
    }
}
