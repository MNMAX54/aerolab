//! Fumée : peigne de buses en amont, particules portées par le champ sur le GPU, filets reliant les émissions successives.

use crate::SmokeSettings;
use crate::frame::FrameResources;
use crate::gfx::{self, Bind, COMMON, Draw, FLOW, FLOW_GROUP, PASS_GROUP};
use aero_cfd::VisFields;
use bytemuck::{Pod, Zeroable, bytes_of, cast_slice};
use glam::{Vec2, Vec3};
use wgpu::*;

/// Particules par filet.
const RING: u32 = 400;
/// Buses du peigne complet, environ ; la densité en dévoile une partie.
const NOZZLES: f32 = 420.0;
/// Durée de traversée de la veine à l'écran, s.
const CROSSING: f32 = 5.0;
/// Longueur de filet à la vitesse du vent, en multiples de la distance peigne-sortie : réserve pour l'air lent du sillage.
const RESERVE: f32 = 1.55;
/// Pas de calcul au plus par image ; au-delà (image très lente) la fumée ralentit au lieu de bloquer l'affichage.
const MAX_STEPS: u32 = 8;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct SmokeUniform {
    step: f32,
    birth: f32,
    rest: f32,
    opacity: f32,
    head: u32,
    born: u32,
    ring: u32,
    nozzles: u32,
    colored: u32,
    pad: [u32; 3],
}

/// Position des buses, les plus utiles d'abord : près du plan de symétrie et à mi-hauteur, sur une trame régulière.
struct Rake {
    nozzles: Vec<[f32; 4]>,
    /// Distance du peigne à la sortie, m
    reach: f32,
}

/// Zone couverte en amont de l'objet : centre, demi-largeurs (y, z).
pub fn upstream_window(field: &VisFields) -> (Vec3, Vec2) {
    let domain = &field.levels[0].spec;
    let (lo, hi) = (domain.origin.as_vec3(), domain.max_corner().as_vec3());
    let size = (field.body_max - field.body_min).max(Vec3::splat(1e-6));
    let (width, height) = (size.y.max(0.35 * size.z), size.z.max(0.22 * size.y));
    let margin = 1.5 * domain.h as f32;
    let half = Vec2::new(0.60 * width, 0.72 * height);
    let ahead = 0.25 * size.x + 0.45 * width.min(height);
    let body = (field.body_min + field.body_max) * 0.5;
    let x = (field.body_min.x - ahead).max(lo.x + margin).min(hi.x);
    // La fenêtre se referme contre les parois de la veine plutôt que d'en sortir.
    let clamp = |c: f32, h: f32, lo: f32, hi: f32| {
        let (a, b) = ((c - h).max(lo + margin), (c + h).min(hi - margin));
        if b > a { (0.5 * (a + b), 0.5 * (b - a)) } else { (0.5 * (lo + hi), 0.0) }
    };
    let (y, half_y) = clamp(body.y, half.x, lo.y, hi.y);
    let (z, half_z) = clamp(body.z, half.y, lo.z, hi.z);
    (Vec3::new(x, y, z), Vec2::new(half_y, half_z))
}

impl Rake {
    fn new(field: &VisFields) -> Self {
        let (center, half) = upstream_window(field);
        let aspect = (half.y / half.x.max(1e-9)).clamp(0.08, 12.0);
        let half_rows = ((NOZZLES * aspect).sqrt() * 0.5).round().max(1.0) as i32;
        let half_columns = ((NOZZLES / aspect).sqrt() * 0.5).round().max(1.0) as i32;
        let mut ranked = Vec::new();
        for row in -half_rows..=half_rows {
            for column in -half_columns..=half_columns {
                let (u, v) = (column as f32 / half_columns as f32, row as f32 / half_rows as f32);
                // Rangées alternées décalées d'un demi-pas : les filets ne se superposent pas vus de côté.
                let shift = if row % 2 == 0 { 0.0 } else { 0.5 / half_columns as f32 };
                let at = center + Vec3::new(0.0, (u + shift).min(1.0) * half.x, v * half.y);
                let noise = ((row * 71 + column * 173).rem_euclid(97) as f32) / 96.0;
                let cost = v.abs() + 0.25 * u.abs() + if row % 2 == 0 { 0.0 } else { 0.7 };
                ranked.push((cost, at.extend(noise).to_array()));
            }
        }
        ranked.sort_by(|a, b| a.0.total_cmp(&b.0));
        let outlet = field.levels[0].spec.max_corner().x as f32;
        Self { nozzles: ranked.into_iter().map(|r| r.1).collect(), reach: (outlet - center.x).max(1e-6) }
    }
}

/// Fumée en cours, liée à une veine donnée.
struct Plume {
    key: [Vec3; 4],
    count: u32,
    #[cfg(test)]
    particles: Buffer,
    step_group: BindGroup,
    draw_group: BindGroup,
    /// Vitesse à l'écran de l'air non perturbé, m/s
    playback: f32,
    /// Longueur d'un segment non étiré, m
    rest: f32,
    /// Distance déjà parcourue par la dernière particule née, m
    birth: f32,
    head: u32,
    births: u32,
}

pub struct SmokeLayer {
    device: Device,
    uniform: Buffer,
    step_layout: BindGroupLayout,
    draw_layout: BindGroupLayout,
    step: ComputePipeline,
    draw: RenderPipeline,
    plume: Option<Plume>,
    shown: u32,
}

impl SmokeLayer {
    pub fn new(device: &Device, frame: &FrameResources, flow: &BindGroupLayout) -> Self {
        let step_layout = gfx::layout(device, "fumée (calcul)", ShaderStages::COMPUTE, &[Bind::Uniform, Bind::Read, Bind::Write]);
        let draw_layout = gfx::layout(device, "fumée", ShaderStages::VERTEX, &[Bind::Uniform, Bind::Read, Bind::Read]);
        let shared = include_str!("shaders/smoke.wgsl");
        let step = gfx::shader(device, "fumée (calcul)", &[COMMON, FLOW, shared, include_str!("shaders/smoke_step.wgsl")]);
        let look = gfx::shader(device, "fumée", &[COMMON, shared, include_str!("shaders/smoke_draw.wgsl")]);
        Self {
            uniform: gfx::uniform_buffer::<SmokeUniform>(device, "fumée"),
            step: gfx::compute(device, "fumée (calcul)", &step, "main", [None, Some(flow), Some(&step_layout)]),
            draw: Draw {
                topology: PrimitiveTopology::TriangleStrip,
                ..Draw::translucent("fumée", &look, [Some(&frame.layout), None, Some(&draw_layout)])
            }
            .build(device),
            device: device.clone(),
            step_layout,
            draw_layout,
            plume: None,
            shown: 0,
        }
    }

    /// Fait avancer la fumée de `dt` secondes. `developed` : la remplit d'abord jusqu'à la sortie (image isolée).
    pub fn prepare(
        &mut self,
        encoder: &mut CommandEncoder,
        field: &VisFields,
        settings: &SmokeSettings,
        dt: f32,
        developed: bool,
    ) {
        let domain = &field.levels[0].spec;
        let key = [domain.origin.as_vec3(), domain.max_corner().as_vec3(), field.body_min, field.body_max];
        let mut plume = match self.plume.take() {
            Some(plume) if plume.key == key => plume,
            _ => self.start(field, key),
        };
        let density = gfx::unit(settings.density, 0.5);
        self.shown =
            if density > 0.0 { ((density.powf(1.7) * plume.count as f32).round() as u32).clamp(1, plume.count) } else { 0 };
        let base = SmokeUniform {
            step: 0.0,
            birth: 0.0,
            rest: plume.rest,
            opacity: gfx::unit(settings.opacity, 1.0),
            head: plume.head,
            born: 0,
            ring: RING,
            nozzles: plume.count,
            colored: u32::from(settings.color_by_speed),
            pad: [0; 3],
        };
        if developed && plume.births < RING {
            let step = plume.rest;
            for _ in plume.births..RING {
                self.advance(encoder, field, &mut plume, &base, step);
            }
        }
        let mut left = (dt.clamp(0.0, 1.0) * plume.playback).min(MAX_STEPS as f32 * plume.rest);
        while left > 1e-4 * plume.rest {
            let step = left.min(plume.rest);
            self.advance(encoder, field, &mut plume, &base, step);
            left -= step;
        }
        gfx::upload(&self.device, encoder, &self.uniform, bytes_of(&SmokeUniform { head: plume.head, ..base }));
        self.plume = Some(plume);
    }

    fn start(&self, field: &VisFields, key: [Vec3; 4]) -> Plume {
        let rake = Rake::new(field);
        let count = rake.nozzles.len() as u32;
        let device = &self.device;
        let nozzles = gfx::filled_buffer(device, "buses", cast_slice(&rake.nozzles), BufferUsages::STORAGE);
        let particles = gfx::storage_buffer(device, "particules", 16 * u64::from(count * RING), BufferUsages::empty());
        let group = |layout| {
            let buffers = [&self.uniform, &nozzles, &particles];
            gfx::bind(device, "fumée", layout, buffers.map(|b| b.as_entire_binding()).to_vec())
        };
        Plume {
            key,
            count,
            step_group: group(&self.step_layout),
            draw_group: group(&self.draw_layout),
            #[cfg(test)]
            particles,
            playback: (key[1].x - key[0].x) / CROSSING,
            rest: RESERVE * rake.reach / RING as f32,
            birth: 0.0,
            head: 0,
            births: 0,
        }
    }

    /// Un pas de longueur `step` (m, à la vitesse V), d'au plus un intervalle d'émission.
    fn advance(&self, encoder: &mut CommandEncoder, field: &VisFields, plume: &mut Plume, base: &SmokeUniform, step: f32) {
        plume.birth += step;
        let born = plume.birth >= plume.rest || plume.births == 0;
        if born {
            plume.birth = (plume.birth - plume.rest).max(0.0);
            plume.head = (plume.head + 1) % RING;
            plume.births = plume.births.saturating_add(1);
        }
        let uniform = SmokeUniform { step, birth: plume.birth, head: plume.head, born: u32::from(born), ..*base };
        gfx::upload(&self.device, encoder, &self.uniform, bytes_of(&uniform));
        let mut pass = encoder.begin_compute_pass(&ComputePassDescriptor { label: Some("fumée"), timestamp_writes: None });
        pass.set_pipeline(&self.step);
        pass.set_bind_group(FLOW_GROUP, field.bind_group(), &[]);
        pass.set_bind_group(PASS_GROUP, &plume.step_group, &[]);
        gfx::dispatch_linear(&mut pass, plume.count * RING);
    }

    pub fn draw(&self, pass: &mut RenderPass) {
        if let Some(plume) = &self.plume {
            pass.set_pipeline(&self.draw);
            pass.set_bind_group(PASS_GROUP, &plume.draw_group, &[]);
            pass.draw(0..4, 0..self.shown * RING);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gfx::testing::{read, strict_gpu};

    /// Fonction de courant de Stokes de l'écoulement potentiel autour d'une sphère unité : constante le long d'un filet.
    fn stream_function(p: Vec3) -> f32 {
        0.5 * (p.y * p.y + p.z * p.z) * (1.0 - p.length().powi(-3))
    }

    #[test]
    fn particles_follow_the_potential_flow() {
        let gpu = strict_gpu();
        let frame = FrameResources::new(&gpu.device, &gpu.queue);
        let field = VisFields::synthetic_sphere(&gpu, Vec3::ZERO, 1.0);
        let mut smoke = SmokeLayer::new(&gpu.device, &frame, &VisFields::bind_group_layout(&gpu.device));
        let mut encoder = gpu.device.create_command_encoder(&Default::default());
        let settings = SmokeSettings { density: 1.0, opacity: 1.0, color_by_speed: false };
        smoke.prepare(&mut encoder, &field, &settings, 0.0, true);
        let plume = smoke.plume.as_ref().unwrap();
        let rake = Rake::new(&field);
        assert_eq!(rake.nozzles.len() as u32, plume.count);
        let particles: Vec<[f32; 4]> = read(&gpu, encoder, &plume.particles);
        let (mut checked, mut worst) = (0, 0.0_f32);
        for (nozzle, filament) in rake.nozzles.iter().zip(particles.chunks(RING as usize)) {
            let start = stream_function(Vec3::new(nozzle[0], nozzle[1], nozzle[2]));
            for p in filament.iter().filter(|p| p[3] > 0.0) {
                let p3 = Vec3::new(p[0], p[1], p[2]);
                assert!(p3.length() > 0.93, "particule dans la sphère : {p3}");
                // En aval, le champ d'essai n'est plus potentiel.
                if p3.x < -0.1 && p3.length() > 1.12 {
                    worst = worst.max((stream_function(p3) - start).abs());
                    checked += 1;
                }
            }
        }
        println!("{checked} particules, écart maximal sur la fonction de courant {worst:.4}");
        assert!(checked > 5000 && worst < 0.002, "{checked} {worst}");
    }

    #[test]
    fn frame_rate_does_not_change_the_distance_travelled() {
        let gpu = strict_gpu();
        let frame = FrameResources::new(&gpu.device, &gpu.queue);
        let field = VisFields::synthetic_sphere(&gpu, Vec3::ZERO, 1.0);
        let flow = VisFields::bind_group_layout(&gpu.device);
        let births = [1.0 / 144.0, 1.0 / 60.0, 1.0 / 24.0].map(|dt: f32| {
            let mut smoke = SmokeLayer::new(&gpu.device, &frame, &flow);
            let mut encoder = gpu.device.create_command_encoder(&Default::default());
            let settings = SmokeSettings { density: 0.2, opacity: 1.0, color_by_speed: false };
            for _ in 0..(2.0 / dt).round() as u32 {
                smoke.prepare(&mut encoder, &field, &settings, dt, false);
            }
            gpu.queue.submit([encoder.finish()]);
            smoke.plume.unwrap().births
        });
        assert!(births.iter().all(|b| b.abs_diff(births[0]) <= 1) && births[0] > 50, "{births:?}");
    }
}
