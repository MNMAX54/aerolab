//! Le solveur : ressources GPU de chaque niveau et enchaînement des noyaux.
//!
//! Un pas grossier se déroule récursivement : le niveau `l` avance de `t` à `t+1`, puis le niveau `l+1` fait deux demi-pas en
//! lisant ses bords dans les champs du niveau `l` interpolés en temps, puis renvoie sa solution filtrée au niveau `l`.
//! Cette récursion est aplatie en une liste d'opérations, exécutable par petits lots pour laisser le GPU à l'affichage.

use crate::kernels::{self, LevelUniform};
use crate::setup::{LevelData, U_LATTICE};
use crate::vis::MAX_LEVELS;
use crate::{Gpu, Ground, Loads, Prepared, Probe, ProbeSample, VisFields, VisMode};
use aero_geom::GridSpec;
use anyhow::{Context, ensure};
use bytemuck::{Pod, Zeroable};
use glam::{Vec3, Vec4};
use std::sync::Arc;
use wgpu::util::DeviceExt;

/// Échantillons d'efforts qu'un lot peut contenir.
const SLOTS: usize = 64;

/// Réglages numériques ; les valeurs par défaut sont celles de la validation.
#[derive(Clone, Copy, Debug)]
pub struct Numerics {
    pub smagorinsky: f64,
    /// Force la loi de paroi (`Some(true)`) ou l'adhérence simple ; `None` = choix fait par `prepare`
    pub wall_model: Option<bool>,
    /// Durée de la mise en vitesse, en longueurs d'objet
    pub ramp: f64,
}

impl Default for Numerics {
    fn default() -> Self {
        Self { smagorinsky: 0.1, wall_model: None, ramp: 0.5 }
    }
}

/// Noyaux compilés, gardés avec le GPU pour que relancer un calcul soit immédiat.
pub(crate) struct Kernels {
    bulk: wgpu::ComputePipeline,
    wall: wgpu::ComputePipeline,
    ghost: wgpu::ComputePipeline,
    restrict: wgpu::ComputePipeline,
    init: wgpu::ComputePipeline,
    outlet: wgpu::ComputePipeline,
    average: wgpu::ComputePipeline,
    gather: wgpu::ComputePipeline,
    total: wgpu::ComputePipeline,
    publish: wgpu::ComputePipeline,
    probe: wgpu::ComputePipeline,
}

impl Kernels {
    pub fn new(gpu: &Gpu) -> Self {
        let device = &gpu.device;
        let compile = |label: &str, src: &str, entry: &str| {
            // SAFETY : noyaux écrits ici ; tous les index viennent de listes construites par `setup` et restent dans la grille.
            let module = unsafe {
                device.create_shader_module_trusted(
                    wgpu::ShaderModuleDescriptor { label: Some(label), source: wgpu::ShaderSource::Wgsl(src.into()) },
                    wgpu::ShaderRuntimeChecks::unchecked(),
                )
            };
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some(label),
                layout: None,
                module: &module,
                entry_point: Some(entry),
                compilation_options: Default::default(),
                cache: None,
            })
        };
        let (fill, stats) = (kernels::fill(), kernels::stats());
        Self {
            bulk: compile("bulk", &kernels::bulk(), "main"),
            wall: compile("wall", &kernels::wall(), "main"),
            ghost: compile("ghost", &kernels::ghost(), "main"),
            restrict: compile("restrict", &kernels::restrict(), "main"),
            init: compile("init", &fill, "init"),
            outlet: compile("outlet", &fill, "outlet"),
            average: compile("average", stats, "average"),
            gather: compile("gather", stats, "gather"),
            total: compile("total", stats, "total"),
            publish: compile("publish", &kernels::publish(), "main"),
            probe: compile("probe", &kernels::probe(), "main"),
        }
    }
}

/// Raccord avec le niveau parent ; groupes de liaison indexés par `[état courant du parent][état courant du niveau]`.
struct Coupling {
    parents: u32,
    covered: u32,
    ghost: [[wgpu::BindGroup; 2]; 2],
    restrict: [[wgpu::BindGroup; 2]; 2],
}

struct WallCells {
    count: u32,
    /// Efforts cumulés depuis le dernier échantillon, par cellule de paroi
    acc: wgpu::Buffer,
    step: [wgpu::BindGroup; 2],
    data: wgpu::BindGroup,
}

struct Level {
    spec: GridSpec,
    active: u64,
    uniform: wgpu::Buffer,
    flags: wgpu::Buffer,
    /// Populations et champs `(u, écart de densité)` : deux jeux, `now` désigne l'état courant
    f: [wgpu::Buffer; 2],
    m: [wgpu::Buffer; 2],
    now: usize,
    mean: wgpu::Buffer,
    bulk: [wgpu::BindGroup; 2],
    average: [wgpu::BindGroup; 2],
    walls: Option<WallCells>,
    coupling: Option<Coupling>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Op {
    Outlet,
    /// Avance un niveau d'un pas ; un grand niveau est traité en plusieurs tranches horizontales (`part` sur `parts`)
    Advance {
        level: usize,
        part: u32,
        parts: u32,
    },
    Ghost {
        fine: usize,
        half: bool,
    },
    Restrict {
        fine: usize,
    },
}

/// Efforts réduits, en unités de réseau, sommés sur les pas fins d'un pas grossier.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, Pod, Zeroable)]
struct RawLoads {
    force: [f32; 4],
    moment: [f32; 4],
    shear: [f32; 4],
}

/// Efforts des parois de l'objet : un résultat par échantillon et un cumul long par cellule.
struct Forces {
    count: u32,
    partials: u32,
    long: wgpu::Buffer,
    result: wgpu::Buffer,
    gather: wgpu::BindGroup,
    total: wgpu::BindGroup,
    points: Vec<Vec3>,
    /// Pas fins cumulés dans `long`
    long_steps: u64,
}

/// Lot soumis au GPU.
pub struct Batch {
    pub index: wgpu::SubmissionIndex,
    /// Mises à jour de cellules contenues dans le lot
    pub updates: u64,
    /// Temps physique (s) de chaque échantillon d'efforts du lot
    times: Vec<f64>,
    staging: Option<wgpu::Buffer>,
}

struct Probes {
    count: u32,
    points: wgpu::Buffer,
    out: wgpu::Buffer,
}

pub struct Simulation {
    gpu: Gpu,
    pub prepared: Prepared,
    pub vis: Arc<VisFields>,
    numerics: Numerics,
    levels: Vec<Level>,
    forces: Forces,
    probes: Option<Probes>,
    program: Vec<Op>,
    cursor: usize,
    /// Pas du niveau le plus fin effectués
    ticks: u64,
    /// Pas grossiers accumulés dans les moyennes ; `None` tant que la moyenne n'a pas commencé
    averaged: Option<u32>,
}

fn storage(gpu: &Gpu, label: &str, bytes: u64) -> wgpu::Buffer {
    gpu.device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size: bytes.max(16),
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

fn upload<T: Pod>(gpu: &Gpu, label: &str, data: &[T], usage: wgpu::BufferUsages) -> wgpu::Buffer {
    gpu.device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some(label),
        contents: bytemuck::cast_slice(data),
        usage,
    })
}

fn bind(gpu: &Gpu, pipeline: &wgpu::ComputePipeline, group: u32, buffers: &[(u32, &wgpu::Buffer)]) -> wgpu::BindGroup {
    let entries: Vec<_> =
        buffers.iter().map(|(binding, b)| wgpu::BindGroupEntry { binding: *binding, resource: b.as_entire_binding() }).collect();
    let layout = &pipeline.get_bind_group_layout(group);
    gpu.device.create_bind_group(&wgpu::BindGroupDescriptor { label: None, layout, entries: &entries })
}

/// Lance un noyau à une dimension sur `count` groupes, en pliant sur Y au-delà de la limite de WebGPU.
fn dispatch_1d(pass: &mut wgpu::ComputePass, groups: u32) {
    const MAX: u32 = 65_535;
    if groups <= MAX { pass.dispatch_workgroups(groups, 1, 1) } else { pass.dispatch_workgroups(MAX, groups.div_ceil(MAX), 1) }
}

fn dispatch_grid(pass: &mut wgpu::ComputePass, dims: [u32; 3]) {
    pass.dispatch_workgroups(dims[0].div_ceil(8), dims[1].div_ceil(4), dims[2].div_ceil(4));
}

/// Cellules traitées au plus par une seule commande GPU, pour que l'affichage puisse s'intercaler.
const SLICE_CELLS: usize = 1_600_000;

/// Déroule un pas grossier en opérations élémentaires.
fn program(levels: &[Level]) -> Vec<Op> {
    fn advance(l: usize, levels: &[Level], out: &mut Vec<Op>) {
        let parts = levels[l].spec.count().div_ceil(SLICE_CELLS) as u32;
        out.extend((0..parts).map(|part| Op::Advance { level: l, part, parts }));
        if l + 1 < levels.len() {
            for half in [false, true] {
                out.push(Op::Ghost { fine: l + 1, half });
                advance(l + 1, levels, out);
            }
            out.push(Op::Restrict { fine: l + 1 });
        }
    }
    let mut out = vec![Op::Outlet];
    advance(0, levels, &mut out);
    out
}

impl Level {
    fn new(gpu: &Gpu, data: &LevelData, nu: f64, num: &Numerics, ground: Ground, parent: Option<&Level>) -> Self {
        let k = gpu.kernels();
        let n = data.spec.count() as u64;
        let uniform = LevelUniform {
            dims: data.spec.dims,
            n: n as u32,
            u_in: [U_LATTICE as f32, 0.0, 0.0],
            tau0: (0.5 + 3.0 * nu) as f32,
            ground: [if ground == Ground::Moving { U_LATTICE as f32 } else { 0.0 }, 0.0, 0.0],
            nu: nu as f32,
            smag2: (num.smagorinsky * num.smagorinsky) as f32,
            sponge: 0.5,
            body_walls: data.body_walls as u32,
            walls: data.walls.len() as u32,
            origin: data.spec.origin.as_vec3().to_array(),
            h: data.spec.h as f32,
        };
        let uniform = upload(gpu, "niveau", &[uniform], wgpu::BufferUsages::UNIFORM);
        let flags = upload(gpu, "drapeaux", &data.flags, wgpu::BufferUsages::STORAGE);
        let f = [0, 1].map(|_| storage(gpu, "populations", n * 27 * 4));
        let m = [0, 1].map(|_| storage(gpu, "champs", n * 16));
        let mean = storage(gpu, "moyenne", n * 16);
        let bulk =
            [0, 1].map(|a| bind(gpu, &k.bulk, 0, &[(0, &uniform), (1, &flags), (2, &f[a]), (3, &f[1 - a]), (5, &m[1 - a])]));
        let average = [0, 1].map(|a| bind(gpu, &k.average, 0, &[(0, &m[a]), (1, &mean)]));
        let walls = (!data.walls.is_empty()).then(|| {
            let cells = upload(gpu, "parois", &data.walls, wgpu::BufferUsages::STORAGE);
            let acc = storage(gpu, "efforts", data.walls.len() as u64 * 32);
            let step =
                [0, 1].map(|a| bind(gpu, &k.wall, 0, &[(0, &uniform), (2, &f[a]), (3, &f[1 - a]), (4, &m[a]), (5, &m[1 - a])]));
            let data_group = bind(gpu, &k.wall, 1, &[(0, &cells), (1, &acc)]);
            WallCells { count: data.walls.len() as u32, acc, step, data: data_group }
        });
        let coupling = parent.map(|up| {
            let parents = upload(gpu, "parentes", &data.parents, wgpu::BufferUsages::STORAGE);
            let covered = upload(gpu, "couvertes", &data.covered, wgpu::BufferUsages::STORAGE);
            // a = état courant du parent, b = état courant de ce niveau
            let ghost = |a: usize, b: usize| {
                let e =
                    [(0, &uniform), (1, &up.uniform), (2, &parents), (3, &up.m[1 - a]), (4, &up.m[a]), (5, &f[b]), (6, &m[b])];
                bind(gpu, &k.ghost, 0, &e)
            };
            let restrict = |a: usize, b: usize| {
                let e = [(0, &uniform), (1, &up.uniform), (2, &covered), (3, &m[b]), (4, &up.f[a]), (5, &up.m[a])];
                bind(gpu, &k.restrict, 0, &e)
            };
            Coupling {
                parents: data.parents.len() as u32,
                covered: data.covered.len() as u32,
                ghost: [0, 1].map(|a| [0, 1].map(|b| ghost(a, b))),
                restrict: [0, 1].map(|a| [0, 1].map(|b| restrict(a, b))),
            }
        });
        Self { spec: data.spec, active: data.active, uniform, flags, f, m, now: 0, mean, bulk, average, walls, coupling }
    }
}

impl Forces {
    fn new(gpu: &Gpu, finest: &Level, arms: &[[f32; 4]], points: Vec<Vec3>) -> Self {
        let k = gpu.kernels();
        let count = arms.len() as u32;
        let partials = count.div_ceil(64);
        let acc = &finest.walls.as_ref().expect("la grille fine contient l'objet").acc;
        let arms = upload(gpu, "bras de levier", arms, wgpu::BufferUsages::STORAGE);
        let long = storage(gpu, "efforts cumulés", u64::from(count) * 32);
        let partial = storage(gpu, "sommes partielles", u64::from(partials) * 48);
        let result = storage(gpu, "résultats", SLOTS as u64 * 48);
        let gather = bind(gpu, &k.gather, 0, &[(0, acc), (1, &long), (2, &arms), (3, &partial)]);
        let total = bind(gpu, &k.total, 0, &[(3, &partial), (4, &result)]);
        Self { count, partials, long, result, gather, total, points, long_steps: 0 }
    }
}

impl Simulation {
    pub fn new(gpu: &Gpu, prepared: Prepared) -> anyhow::Result<Self> {
        Self::with_numerics(gpu, prepared, Numerics::default())
    }

    pub fn with_numerics(gpu: &Gpu, mut prepared: Prepared, numerics: Numerics) -> anyhow::Result<Self> {
        let largest = prepared.levels.iter().map(|l| l.spec.count() as u64 * 27 * 4).max().unwrap_or(0);
        let limits = gpu.device.limits();
        ensure!(
            largest <= limits.max_buffer_size.min(limits.max_storage_buffer_binding_size),
            "Cette finesse demande plus de mémoire que ce GPU n'en accepte en un bloc : choisis une qualité plus basse."
        );
        let case = &prepared.case;
        let count = prepared.levels.len();
        // même vitesse de réseau partout, donc viscosité de réseau divisée par deux à chaque niveau plus grossier
        let nu_finest = case.flow.fluid.kinematic_viscosity() * U_LATTICE / (case.flow.speed * prepared.plan.finest_cell());
        let mut levels: Vec<Level> = Vec::with_capacity(count);
        for (l, data) in prepared.levels.iter().enumerate() {
            let nu = nu_finest / f64::from(1u32 << (count - 1 - l));
            let level = Level::new(gpu, data, nu, &numerics, case.ground, levels.last());
            levels.push(level);
        }
        let shown: Vec<GridSpec> = levels.iter().map(|l| l.spec).skip(count.saturating_sub(MAX_LEVELS)).collect();
        let bounds = case.mesh.aabb();
        let q = case.flow.dynamic_pressure() as f32;
        let vis = Arc::new(VisFields::new(gpu, &shown, case.flow.speed as f32, q, bounds.min, bounds.max));
        let moment_point = case.moment_point;

        let last = &mut prepared.levels[count - 1];
        let points = std::mem::take(&mut last.wall_points);
        let arm = |p: &Vec3| ((p.as_dvec3() - moment_point) / last.spec.h).as_vec3().extend(0.0).to_array();
        let arms: Vec<[f32; 4]> = points.iter().map(arm).collect();
        let forces = Forces::new(gpu, &levels[count - 1], &arms, points);
        // drapeaux et listes sont désormais sur le GPU
        for l in &mut prepared.levels {
            (l.flags, l.walls, l.parents, l.covered) = Default::default();
        }
        let mut sim = Self {
            gpu: gpu.clone(),
            prepared,
            vis,
            numerics,
            program: program(&levels),
            levels,
            forces,
            probes: None,
            cursor: 0,
            ticks: 0,
            averaged: None,
        };
        sim.initialise();
        Ok(sim)
    }

    /// Vent uniforme partout ; l'objet, emporté par le vent au départ, est ensuite freiné progressivement (`Numerics::ramp`).
    fn initialise(&mut self) {
        let k = self.gpu.kernels();
        let mut encoder = self.gpu.device.create_command_encoder(&Default::default());
        {
            let mut pass = encoder.begin_compute_pass(&Default::default());
            pass.set_pipeline(&k.init);
            for l in &self.levels {
                for side in 0..2 {
                    let e = [(0, &l.uniform), (1, &l.f[side]), (2, &l.m[side]), (3, &l.flags)];
                    let group = bind(&self.gpu, &k.init, 0, &e);
                    pass.set_bind_group(0, &group, &[]);
                    dispatch_grid(&mut pass, l.spec.dims);
                }
            }
        }
        self.gpu.queue.submit([encoder.finish()]);
    }

    fn finest(&self) -> &Level {
        &self.levels[self.levels.len() - 1]
    }

    /// Durée d'un pas du niveau le plus fin, s
    pub fn fine_dt(&self) -> f64 {
        self.finest().spec.h * U_LATTICE / self.prepared.case.flow.speed
    }
    pub fn time(&self) -> f64 {
        self.ticks as f64 * self.fine_dt()
    }
    /// Longueurs d'objet parcourues par l'air
    pub fn t_star(&self) -> f64 {
        self.time() * self.prepared.case.flow.speed / self.prepared.plan.body_length
    }
    /// Mises à jour de cellules d'un pas grossier complet
    pub fn updates_per_cycle(&self) -> u64 {
        self.levels.iter().enumerate().map(|(l, x)| x.active << l).sum()
    }
    pub fn active_cells(&self) -> u64 {
        self.levels.iter().map(|l| l.active).sum()
    }

    /// Exécute une opération et renvoie le nombre de cellules mises à jour.
    fn execute(&mut self, pass: &mut wgpu::ComputePass, op: Op) -> u64 {
        let k = self.gpu.kernels();
        match op {
            Op::Outlet => {
                let l = &self.levels[0];
                pass.set_pipeline(&k.outlet);
                let group = bind(&self.gpu, &k.outlet, 0, &[(0, &l.uniform), (1, &l.f[l.now]), (2, &l.m[l.now])]);
                pass.set_bind_group(0, &group, &[]);
                pass.dispatch_workgroups(l.spec.dims[1].div_ceil(8), l.spec.dims[2].div_ceil(8), 1);
                0
            }
            Op::Advance { level, part, parts } => {
                let body = self.body_velocity();
                let model = match (self.numerics.wall_model.unwrap_or(!self.prepared.laminar), self.prepared.bluff) {
                    (false, _) => 0.0,
                    (true, false) => 1.0,
                    (true, true) => 2.0f32,
                };
                let finest = level + 1 == self.levels.len();
                let l = &mut self.levels[level];
                // tranches de couches entières, alignées sur les groupes de 4 couches du noyau
                let groups = l.spec.dims[2].div_ceil(4);
                let (first, last) = (groups * part / parts, groups * (part + 1) / parts);
                pass.set_pipeline(&k.bulk);
                pass.set_bind_group(0, &l.bulk[l.now], &[]);
                pass.set_immediates(0, &(4 * first).to_le_bytes());
                pass.dispatch_workgroups(l.spec.dims[0].div_ceil(8), l.spec.dims[1].div_ceil(4), last - first);
                if part + 1 < parts {
                    return l.active / u64::from(parts);
                }
                if let Some(w) = &l.walls {
                    pass.set_pipeline(&k.wall);
                    pass.set_bind_group(0, &w.step[l.now], &[]);
                    pass.set_bind_group(1, &w.data, &[]);
                    pass.set_immediates(0, bytemuck::cast_slice(&[body, 0.0, 0.0, model]));
                    pass.dispatch_workgroups(w.count.div_ceil(64), 1, 1);
                }
                l.now = 1 - l.now;
                self.ticks += u64::from(finest);
                l.active - l.active / u64::from(parts) * u64::from(parts - 1)
            }
            Op::Ghost { fine, half } => {
                let (a, b) = (self.levels[fine - 1].now, self.levels[fine].now);
                let c = self.levels[fine].coupling.as_ref().expect("niveau fin raccordé");
                pass.set_pipeline(&k.ghost);
                pass.set_bind_group(0, &c.ghost[a][b], &[]);
                pass.set_immediates(0, bytemuck::bytes_of(&if half { 0.5f32 } else { 0.0 }));
                pass.dispatch_workgroups(c.parents.div_ceil(64), 1, 1);
                0
            }
            Op::Restrict { fine } => {
                let (a, b) = (self.levels[fine - 1].now, self.levels[fine].now);
                let c = self.levels[fine].coupling.as_ref().expect("niveau fin raccordé");
                pass.set_pipeline(&k.restrict);
                pass.set_bind_group(0, &c.restrict[a][b], &[]);
                pass.dispatch_workgroups(c.covered.div_ceil(64), 1, 1);
                0
            }
        }
    }

    /// Vitesse de l'objet dans le repère de la soufflerie pendant la mise en vitesse (unités de réseau).
    fn body_velocity(&self) -> f32 {
        let s = (self.t_star() / self.numerics.ramp.max(1e-9)).min(1.0);
        (U_LATTICE * (1.0 - s * s * (3.0 - 2.0 * s))) as f32
    }

    /// Soumet au moins `min_updates` mises à jour de cellules (ou `SLOTS` échantillons) et rend la main sans attendre.
    pub fn submit(&mut self, min_updates: u64) -> Batch {
        let mut encoder = self.gpu.device.create_command_encoder(&Default::default());
        let (mut updates, mut times) = (0, Vec::new());
        {
            let mut pass = encoder.begin_compute_pass(&Default::default());
            while updates < min_updates && times.len() < SLOTS {
                updates += self.execute(&mut pass, self.program[self.cursor]);
                self.cursor += 1;
                if self.cursor == self.program.len() {
                    self.cursor = 0;
                    self.sample(&mut pass, times.len() as u32);
                    times.push(self.time());
                }
            }
        }
        let staging = (!times.is_empty()).then(|| {
            let size = times.len() as u64 * 48;
            let staging = readback_buffer(&self.gpu, size);
            encoder.copy_buffer_to_buffer(&self.forces.result, 0, &staging, 0, size);
            staging
        });
        let index = self.gpu.queue.submit([encoder.finish()]);
        if let Some(s) = &staging {
            s.map_async(wgpu::MapMode::Read, .., |_| {});
        }
        Batch { index, updates, times, staging }
    }

    /// Fin d'un pas grossier : réduit les efforts et alimente les moyennes.
    fn sample(&mut self, pass: &mut wgpu::ComputePass, slot: u32) {
        let k = self.gpu.kernels();
        let weight = self.averaged.map(|n| 1.0 / (n + 1) as f32);
        let run = |w: f32| {
            let mut b = [0u8; 12];
            b[..4].copy_from_slice(&w.to_le_bytes());
            b[4..8].copy_from_slice(&f32::from(u8::from(weight.is_some())).to_le_bytes());
            b[8..].copy_from_slice(&slot.to_le_bytes());
            b
        };
        pass.set_pipeline(&k.gather);
        pass.set_bind_group(0, &self.forces.gather, &[]);
        pass.set_immediates(0, &run(0.0));
        pass.dispatch_workgroups(self.forces.partials.div_ceil(64), 1, 1);
        pass.set_pipeline(&k.total);
        pass.set_bind_group(0, &self.forces.total, &[]);
        pass.set_immediates(0, &run(0.0));
        pass.dispatch_workgroups(1, 1, 1);
        if let Some(w) = weight {
            pass.set_pipeline(&k.average);
            for l in &self.levels {
                pass.set_bind_group(0, &l.average[l.now], &[]);
                pass.set_immediates(0, &run(w));
                dispatch_1d(pass, (l.spec.count() as u32).div_ceil(256));
            }
            self.averaged = self.averaged.map(|n| n + 1);
            self.forces.long_steps += self.fine_steps_per_cycle();
        }
    }

    fn fine_steps_per_cycle(&self) -> u64 {
        1 << (self.levels.len() - 1)
    }

    /// Attend la fin d'un lot et convertit ses échantillons en newtons.
    pub fn collect(&self, batch: Batch) -> anyhow::Result<Vec<(f64, Loads)>> {
        self.gpu
            .device
            .poll(wgpu::PollType::Wait { submission_index: Some(batch.index), timeout: None })
            .context("le GPU a interrompu le calcul")?;
        let Some(staging) = batch.staging else { return Ok(Vec::new()) };
        let raw: Vec<RawLoads> = bytemuck::cast_slice(&staging.get_mapped_range(..).context("lecture des efforts")?).to_vec();
        let steps = self.fine_steps_per_cycle() as f64;
        Ok(batch.times.into_iter().zip(raw).map(|(t, r)| (t, self.to_si(&r, steps))).collect())
    }

    /// Force de réseau -> newtons : rho h² (V / u_réseau)².
    fn force_scale(&self) -> f64 {
        let (h, flow) = (self.finest().spec.h, &self.prepared.case.flow);
        flow.fluid.density * (h * flow.speed / U_LATTICE).powi(2)
    }

    fn to_si(&self, r: &RawLoads, steps: f64) -> Loads {
        let v = |a: [f32; 4]| Vec4::from_array(a).truncate().as_dvec3() * (self.force_scale() / steps);
        Loads { force: v(r.force), moment: v(r.moment) * self.finest().spec.h, friction: v(r.shear) }
    }

    /// (Re)démarre les moyennes : champ, sondes et charges de paroi.
    pub fn restart_averaging(&mut self) {
        self.averaged = Some(0);
        self.forces.long_steps = 0;
        let mut encoder = self.gpu.device.create_command_encoder(&Default::default());
        encoder.clear_buffer(&self.forces.long, 0, None);
        self.gpu.queue.submit([encoder.finish()]);
    }

    /// Champ à montrer : la moyenne si elle existe et si on la demande, sinon l'instantané.
    fn field<'a>(&self, l: &'a Level, mode: VisMode) -> &'a wgpu::Buffer {
        if mode == VisMode::Mean && self.averaged.is_some_and(|n| n > 0) { &l.mean } else { &l.m[l.now] }
    }

    /// Met à jour les textures d'affichage et les sondes.
    pub fn publish(&self, mode: VisMode) {
        let k = self.gpu.kernels();
        let mut encoder = self.gpu.device.create_command_encoder(&Default::default());
        {
            let mut pass = encoder.begin_compute_pass(&Default::default());
            pass.set_pipeline(&k.publish);
            let hidden = self.levels.len() - self.vis.levels.len();
            for (l, out) in self.levels[hidden..].iter().zip(&self.vis.levels) {
                let group = self.gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: None,
                    layout: &k.publish.get_bind_group_layout(0),
                    entries: &[
                        wgpu::BindGroupEntry { binding: 0, resource: l.uniform.as_entire_binding() },
                        wgpu::BindGroupEntry { binding: 1, resource: l.flags.as_entire_binding() },
                        wgpu::BindGroupEntry { binding: 2, resource: self.field(l, mode).as_entire_binding() },
                        wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&out.view) },
                    ],
                });
                pass.set_bind_group(0, &group, &[]);
                dispatch_grid(&mut pass, l.spec.dims);
            }
            if let Some(p) = &self.probes {
                self.probe_pass(&mut pass, p, mode, &p.out);
            }
        }
        self.gpu.queue.submit([encoder.finish()]);
    }

    fn probe_pass(&self, pass: &mut wgpu::ComputePass, p: &Probes, mode: VisMode, out: &wgpu::Buffer) {
        let k = self.gpu.kernels();
        let l = self.finest();
        let e = [(0, &l.uniform), (1, &l.flags), (2, self.field(l, mode)), (3, &p.points), (4, out)];
        pass.set_pipeline(&k.probe);
        pass.set_bind_group(0, &bind(&self.gpu, &k.probe, 0, &e), &[]);
        dispatch_1d(pass, p.count.div_ceil(64));
    }

    /// Choisit les points de surface à suivre et renvoie le tampon où leurs valeurs seront écrites.
    pub fn set_probes(&mut self, probes: &[Probe]) -> wgpu::Buffer {
        let points = upload(&self.gpu, "sondes", probes, wgpu::BufferUsages::STORAGE);
        let out = storage(&self.gpu, "valeurs des sondes", probes.len() as u64 * 16);
        self.probes = (!probes.is_empty()).then(|| Probes { count: probes.len() as u32, points, out: out.clone() });
        out
    }

    /// Valeurs moyennes aux sondes.
    pub fn read_probes(&self) -> anyhow::Result<Vec<ProbeSample>> {
        let Some(p) = &self.probes else { return Ok(Vec::new()) };
        let out = storage(&self.gpu, "sondes moyennes", u64::from(p.count) * 16);
        let mut encoder = self.gpu.device.create_command_encoder(&Default::default());
        self.probe_pass(&mut encoder.begin_compute_pass(&Default::default()), p, VisMode::Mean, &out);
        self.gpu.queue.submit([encoder.finish()]);
        read_buffer(&self.gpu, &out, u64::from(p.count) * 16)
    }

    /// Force moyenne (N) sur chaque élément de paroi, avec son point d'application. Leur somme est l'effort total.
    pub fn read_wall_loads(&self) -> anyhow::Result<Vec<(Vec3, Vec3)>> {
        ensure!(self.forces.long_steps > 0, "Les efforts moyens ne sont pas encore disponibles : laisse la simulation avancer.");
        let raw: Vec<[[f32; 4]; 2]> = read_buffer(&self.gpu, &self.forces.long, u64::from(self.forces.count) * 32)?;
        let scale = (self.force_scale() / self.forces.long_steps as f64) as f32;
        Ok(self.forces.points.iter().zip(raw).map(|(&p, [f, _])| (p, Vec4::from_array(f).truncate() * scale)).collect())
    }

    /// Champ complet `[u/V, v/V, w/V, Cp]` de chaque niveau, du plus grossier au plus fin.
    pub fn read_field(&self, mode: VisMode) -> anyhow::Result<Vec<(GridSpec, Vec<[f32; 4]>)>> {
        let u = U_LATTICE as f32;
        let read = |l: &Level| {
            let mut data: Vec<[f32; 4]> = read_buffer(&self.gpu, self.field(l, mode), l.spec.count() as u64 * 16)?;
            for v in &mut data {
                *v = [v[0] / u, v[1] / u, v[2] / u, v[3] * 2.0 / (3.0 * u * u)];
            }
            Ok((l.spec, data))
        };
        self.levels.iter().map(read).collect()
    }
}

fn readback_buffer(gpu: &Gpu, size: u64) -> wgpu::Buffer {
    gpu.device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("relecture"),
        size,
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

/// Copie un tampon GPU en mémoire (bloquant).
fn read_buffer<T: Pod>(gpu: &Gpu, buffer: &wgpu::Buffer, size: u64) -> anyhow::Result<Vec<T>> {
    let staging = readback_buffer(gpu, size);
    let mut encoder = gpu.device.create_command_encoder(&Default::default());
    encoder.copy_buffer_to_buffer(buffer, 0, &staging, 0, size);
    let index = gpu.queue.submit([encoder.finish()]);
    staging.map_async(wgpu::MapMode::Read, .., |_| {});
    gpu.device.poll(wgpu::PollType::Wait { submission_index: Some(index), timeout: None }).context("le GPU n'a pas répondu")?;
    let data = bytemuck::cast_slice(&staging.get_mapped_range(..).context("lecture d'un tampon GPU")?).to_vec();
    Ok(data)
}
