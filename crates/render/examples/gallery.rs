//! Galerie : rend chaque mode d'affichage en PNG, avec des formes et des écoulements **synthétiques** (aucun calcul).
//!
//! `cargo run --release -p aero_render --example gallery -- DOSSIER [filtre | mesure]`

use aero_cfd::{Gpu, VisFields};
use aero_geom::{Aabb, GridSpec, TriMesh};
use aero_render::{
    Camera, Overlay, Quantity, Renderer, SliceAxis, SliceSettings, SmokeSettings, StreamlineSettings, SurfaceColor, ViewSettings,
    VortexSettings,
};
use anyhow::Context;
use glam::{Affine3A, DVec3, Vec2, Vec3};
use std::f32::consts::{PI, TAU};
use std::path::PathBuf;
use std::time::Instant;

const SIZE: (u32, u32) = (1600, 1000);
const SPAN: f32 = 1.5;
const LIFT: f32 = 0.55;

/// Surface réglée passant par des sections fermées de même nombre de points, avec ses deux bouchons.
fn loft(sections: &[Vec<Vec3>]) -> TriMesh {
    let n = sections[0].len() as u32;
    let mut mesh = TriMesh { positions: sections.concat(), triangles: Vec::new() };
    for s in 0..sections.len() as u32 - 1 {
        for i in 0..n {
            let (a, b) = (s * n + i, s * n + (i + 1) % n);
            mesh.triangles.extend([[a, b, b + n], [a, b + n, a + n]]);
        }
    }
    for (first, flip) in [(0, true), ((sections.len() as u32 - 1) * n, false)] {
        let center = mesh.positions.len() as u32;
        let ring = &mesh.positions[first as usize..(first + n) as usize];
        mesh.positions.push(ring.iter().sum::<Vec3>() / n as f32);
        mesh.triangles.extend((0..n).map(|i| {
            let (a, b) = (first + i, first + (i + 1) % n);
            if flip { [b, a, center] } else { [a, b, center] }
        }));
    }
    mesh
}

/// Demi-épaisseur NACA 4 chiffres, corde unité.
fn naca(x: f32, thickness: f32) -> f32 {
    5.0 * thickness * (0.2969 * x.sqrt() - 0.126 * x - 0.3516 * x * x + 0.2843 * x.powi(3) - 0.1036 * x.powi(4))
}

/// Voilure de `from` à `to` (bords d'attaque), cordes et épaisseur données.
fn panel(from: Vec3, to: Vec3, chords: (f32, f32), thickness: f32) -> TriMesh {
    let normal = Vec3::X.cross(to - from).normalize();
    let sections: Vec<Vec<Vec3>> = (0..=48)
        .map(|s| {
            let t = s as f32 / 48.0;
            // Saumon arrondi
            let round = (1.0 - ((t - 0.94) / 0.06).max(0.0).powi(2)).max(0.02).sqrt();
            let chord = (chords.0 + (chords.1 - chords.0) * t) * (0.6 + 0.4 * round);
            let start = from.lerp(to, t) + Vec3::X * (chords.1 * 0.4 * (1.0 - round));
            (0..80)
                .map(|i| {
                    let a = TAU * i as f32 / 80.0;
                    let x = 0.5 + 0.5 * a.cos();
                    start + Vec3::X * (x * chord) + normal * (a.sin().signum() * naca(x, thickness) * chord * round)
                })
                .collect()
        })
        .collect();
    loft(&sections)
}

/// Avion d'environ 1,2 m de long et 1,5 m d'envergure, centré sur l'origine, nez vers -X.
fn airplane() -> TriMesh {
    let radius = |t: f32| {
        0.075
            * (1.0 - (1.0 - (t / 0.28).min(1.0)).powf(2.2)).max(0.0).sqrt()
            * (1.0 - ((t - 0.45).max(0.0) / 0.55).powf(1.7) * 0.86)
    };
    let fuselage: Vec<Vec<Vec3>> = (0..=90)
        .map(|i| {
            let t = (i as f32 / 90.0).powf(1.25);
            let r = radius(t).max(0.0015);
            let rise = 0.035 * (t - 0.55).max(0.0);
            (0..64)
                .map(|k| (TAU * k as f32 / 64.0).sin_cos())
                .map(|(s, c)| Vec3::new(1.2 * t - 0.6, r * c, 1.05 * r * s + rise))
                .rev()
                .collect()
        })
        .collect();
    let mut plane = loft(&fuselage);
    for side in [-1.0, 1.0] {
        plane.append(&panel(Vec3::new(-0.17, 0.0, -0.025), Vec3::new(0.02, side * SPAN / 2.0, 0.035), (0.27, 0.12), 0.13));
        plane.append(&panel(Vec3::new(0.40, 0.0, 0.03), Vec3::new(0.50, side * 0.27, 0.045), (0.15, 0.08), 0.10));
    }
    plane.append(&panel(Vec3::new(0.36, 0.0, 0.03), Vec3::new(0.52, 0.0, 0.29), (0.20, 0.09), 0.10));
    plane
}

fn sphere(radius: f32) -> TriMesh {
    let ring = |j: u32| {
        let (s, c) = (PI * (j as f32 + 0.02).min(95.98) / 96.0).sin_cos();
        (0..160).map(move |i| (TAU * i as f32 / 160.0).sin_cos()).map(|(y, x)| radius * Vec3::new(s * x, s * y, -c)).collect()
    };
    loft(&(0..=96).map(ring).collect::<Vec<_>>())
}

/// Boîte aux faces subdivisées en `n` x `n`.
fn cuboid(size: Vec3, n: u32) -> TriMesh {
    let mut mesh = TriMesh::default();
    for axis in 0..3 {
        for side in [-1.0_f32, 1.0] {
            let base = mesh.positions.len() as u32;
            let unit = |k: usize| Vec3::from_array(std::array::from_fn(|i| f32::from(u8::from(i == k % 3))));
            let (w, u, v) = (unit(axis) * side, unit(axis + 1), unit(axis + 2));
            for j in 0..=n {
                for i in 0..=n {
                    let at = |k: u32| 2.0 * k as f32 / n as f32 - 1.0;
                    mesh.positions.push((w + u * at(i) + v * at(j)) * size * 0.5);
                }
            }
            for j in 0..n {
                for i in 0..n {
                    let a = base + j * (n + 1) + i;
                    let quad = [a, a + 1, a + n + 2, a + n + 1];
                    let [p, q, r, s] = if side > 0.0 { quad } else { [quad[0], quad[3], quad[2], quad[1]] };
                    mesh.triangles.extend([[p, q, r], [p, r, s]]);
                }
            }
        }
    }
    mesh
}

/// Vitesse induite par un segment tourbillonnaire de circulation unité, à noyau régularisé (Biot et Savart).
fn vortex_segment(p: Vec3, a: Vec3, b: Vec3, core: f32) -> Vec3 {
    let (ra, rb) = (p - a, p - b);
    let cross = ra.cross(rb);
    let length = (b - a).length();
    let distance = cross.length_squared() / (length * length);
    cross
        * ((b - a).dot(ra / ra.length().max(1e-6) - rb / rb.length().max(1e-6))
            / (4.0 * PI * (cross.length_squared() + core * core * length * length).max(1e-12)))
        * (distance / (distance + 1e-9))
}

/// Champ plausible autour de l'avion placé en `at` : fuseau (sources), tourbillon en fer à cheval, sillage agité. Synthétique.
fn airplane_field(gpu: &Gpu, mesh: &TriMesh, at: Vec3) -> VisFields {
    let bounds = mesh.aabb();
    let (min, max) = (bounds.min + at, bounds.max + at);
    let coarse = GridSpec { origin: DVec3::new(-2.4, -1.6, 0.0), h: 0.05, dims: [128, 64, 40] };
    let fine = GridSpec { origin: DVec3::new(-0.9, -0.9, 0.15), h: 0.0125, dims: [384, 144, 64] };
    let field = VisFields::new(gpu, &[coarse, fine], 30.0, 551.0, min, max);
    let flow = move |world: Vec3| {
        let p = world - at;
        let mut u = Vec3::X;
        for side in [-1.0, 1.0] {
            for (share, y) in [(0.25, 0.98), (0.3, 0.8), (0.45, 0.45)] {
                let tip = Vec3::new(0.10, side * 0.5 * SPAN * y, 0.03 * y);
                let root = Vec3::new(-0.08, 0.0, -0.02);
                // Les tourbillons de bout d'aile s'enroulent et descendent.
                let tail = tip + Vec3::new(4.0, -side * 0.10, -0.12);
                let core = 0.03;
                u += side * 0.30 * share * (vortex_segment(p, root, tip, core) + vortex_segment(p, tip, tail, core));
            }
        }
        let (nose, end) = (Vec3::new(-0.54, 0.0, 0.0), Vec3::new(0.35, 0.0, 0.02));
        for (q, c) in [(0.0052, nose), (-0.0052, end)] {
            let d = p - c;
            u += d * (q / (4.0 * PI) * 4.0 / (d.length_squared() + 0.0016).powf(1.5));
        }
        let wake = (-(p.y * p.y + (p.z - 0.02).powi(2)) / 0.006).exp()
            * ((p.x - 0.3) * 4.0).clamp(0.0, 1.0)
            * (-(p.x - 0.6).max(0.0) * 0.5).exp();
        let phase = 26.0 * p.x;
        u += wake * Vec3::new(-0.45, 0.30 * phase.sin(), 0.30 * (phase * 1.3).cos());
        [u.x, u.y, u.z, 1.0 - u.length_squared()]
    };
    for level in 0..2 {
        field.upload(gpu, level, flow);
    }
    field
}

struct Shot {
    name: &'static str,
    camera: Camera,
    settings: ViewSettings,
}

fn shot(name: &'static str, camera: Camera, settings: ViewSettings) -> Shot {
    Shot { name, camera, settings }
}

struct Studio {
    gpu: Gpu,
    renderer: Renderer,
    directory: PathBuf,
    filter: Option<String>,
}

impl Studio {
    fn take(&mut self, shot: &Shot, field: Option<&VisFields>) -> anyhow::Result<()> {
        if self.filter.as_ref().is_some_and(|f| !shot.name.contains(f.as_str())) {
            return Ok(());
        }
        let image = self.renderer.capture(SIZE, &shot.camera, &shot.settings, field)?;
        let path = self.directory.join(format!("{}.png", shot.name));
        image.save(&path).with_context(|| format!("écriture de {} impossible", path.display()))
    }

    /// Temps GPU moyen d'une image, d'après le débit sur une longue file d'images.
    fn measure(&mut self, name: &str, camera: &Camera, settings: &ViewSettings, field: Option<&VisFields>) {
        const FRAMES: u32 = 60;
        let mut run = |frames: u32| {
            let start = Instant::now();
            for _ in 0..frames {
                let mut encoder = self.gpu.device.create_command_encoder(&Default::default());
                self.renderer.render(&mut encoder, SIZE, camera, settings, field, 1.0 / 60.0);
                self.gpu.queue.submit([encoder.finish()]);
            }
            self.gpu.wait();
            start.elapsed().as_secs_f64() * 1000.0 / f64::from(frames)
        };
        run(20);
        let best = (0..4).map(|_| run(FRAMES)).fold(f64::INFINITY, f64::min);
        println!("{name:32} {best:6.2} ms par image");
    }
}

fn view(yaw: f32, pitch: f32, bounds: Aabb) -> Camera {
    let mut camera = Camera { yaw, pitch, fov_y: 0.55, ..Camera::default() };
    camera.frame(bounds, SIZE.0 as f32 / SIZE.1 as f32);
    camera
}

fn main() -> anyhow::Result<()> {
    let mut arguments = std::env::args().skip(1);
    let directory = PathBuf::from(arguments.next().context("indiquer le dossier où écrire les images")?);
    let filter = arguments.next();
    std::fs::create_dir_all(&directory)?;
    let gpu = Gpu::headless()?;
    let renderer = Renderer::new(&gpu);
    let mut studio = Studio { gpu: gpu.clone(), renderer, directory, filter };

    let base = ViewSettings { show_tunnel: false, ..ViewSettings::default() };
    let nothing = Camera { target: Vec3::ZERO, distance: 3.2, ..Camera::default() };
    studio.take(&shot("00_vide", nothing, ViewSettings::default()), None)?;

    // Avion
    let plane = airplane();
    let at = Vec3::new(0.0, 0.0, LIFT);
    let bounds = Aabb { min: plane.aabb().min + at, max: plane.aabb().max + at };
    let field = airplane_field(&gpu, &plane, at);
    studio.renderer.set_object(Some(&plane));
    studio.renderer.set_transform(Affine3A::from_translation(at));
    let near = view(-0.62, 0.36, bounds);
    let wide = {
        let mut camera = view(-0.5, 0.30, bounds.expanded(0.18));
        camera.target += Vec3::new(0.35, 0.0, -0.05);
        camera
    };
    let smoke = SmokeSettings { density: 0.5, opacity: 0.8, color_by_speed: false };
    let vortices = VortexSettings { threshold: 0.45, opacity: 0.75 };
    if studio.filter.as_deref() == Some("mesure") {
        println!("{} ({} triangles, {} x {})", gpu.name(), plane.triangles.len(), SIZE.0, SIZE.1);
        let full = ViewSettings { smoke: Some(SmokeSettings { density: 1.0, ..smoke }), ..ViewSettings::default() };
        let slice = SliceSettings { axis: SliceAxis::Y, position: 0.5, quantity: Quantity::Vorticity, opacity: 1.0 };
        let modes = [
            ("objet, ombre, plateau", ViewSettings::default()),
            ("+ fumée pleine", full.clone()),
            (
                "+ 200 lignes de courant",
                ViewSettings { streamlines: Some(StreamlineSettings { count: 200, height: None }), ..ViewSettings::default() },
            ),
            ("+ coupe de vorticité", ViewSettings { slice: Some(slice), ..ViewSettings::default() }),
            ("+ tourbillons", ViewSettings { vortices: Some(vortices), ..ViewSettings::default() }),
        ];
        for (name, settings) in &modes {
            studio.measure(name, &wide, settings, Some(&field));
        }
        let dense = sphere(0.5);
        let heavy = cuboid(Vec3::splat(0.8), 290);
        for (name, mesh) in [("sphère, fumée pleine", &dense), ("1 M de triangles, fumée pleine", &heavy)] {
            let start = Instant::now();
            studio.renderer.set_object(Some(mesh));
            println!("{} triangles chargés en {:.0} ms", mesh.triangles.len(), start.elapsed().as_secs_f64() * 1000.0);
            studio.measure(name, &wide, &full, Some(&field));
        }
        return Ok(());
    }

    let height: Vec<f32> = plane.positions.iter().map(|p| (p.y.abs() / (0.5 * SPAN)).powi(2)).collect();
    let stress: Vec<f32> =
        plane.positions.iter().map(|p| (1.0 - p.y.abs() / (0.5 * SPAN)).powi(2) * (-(p.x / 0.3).powi(2)).exp() * 90e6).collect();
    let bending: Vec<[f32; 3]> = height.iter().map(|h| [0.0, 0.0, 0.01 * h]).collect();
    studio.renderer.set_vertex_displacement(&bending);
    let probes: Vec<[f32; 4]> = (0..plane.positions.len())
        .map(|i| {
            let p = plane.positions[i];
            let lead = (-((p.x + 0.17 - 0.25 * p.y.abs()) / 0.05).powi(2)).exp();
            let nose = (-(p - Vec3::new(-0.6, 0.0, 0.0)).length_squared() / 0.003).exp();
            [(lead * if p.z > 0.045 * p.y.abs() / 0.75 - 0.025 { -1.4 } else { 0.7 }).max(-1.5) + nose - 0.12, 0.0, 0.0, 0.0]
        })
        .collect();
    let probe_buffer = gpu.device.create_buffer(&wgpu::BufferDescriptor {
        label: None,
        size: 16 * probes.len() as u64,
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    gpu.queue.write_buffer(&probe_buffer, 0, bytemuck::cast_slice(&probes));
    studio.renderer.set_probe_buffer(Some(probe_buffer));
    studio.renderer.set_vertex_scalar(&stress);

    let arrow = |from: Vec3, direction: Vec3, length: f32, color| Overlay::Arrow { from, direction, length, color };
    let overlays = vec![
        arrow(at, Vec3::Z, 0.42, [0.13, 0.55, 0.42, 1.0]),
        arrow(at, Vec3::X, 0.22, [0.72, 0.30, 0.10, 1.0]),
        Overlay::Sphere { center: at + Vec3::new(-0.42, 0.0, 0.0), radius: 0.09, color: [0.25, 0.55, 0.95, 0.8] },
        Overlay::Marker { at: at + Vec3::new(-0.02, 0.06, 0.05), color: [0.95, 0.75, 0.2, 1.0] },
    ];
    let stressed = ViewSettings { surface: SurfaceColor::Stress, surface_range: (0.0, 90e6), ..base.clone() };
    let below = view(-0.5, -0.45, bounds);
    let slice = |axis, position, quantity| Some(SliceSettings { axis, position, quantity, opacity: 0.95 });
    let shots = [
        shot("01_avion", near, base.clone()),
        shot(
            "02_avion_pression",
            near,
            ViewSettings { surface: SurfaceColor::Pressure, surface_range: (-1.5, 1.0), ..base.clone() },
        ),
        shot("03_avion_contraintes", near, ViewSettings { deformation: 12.0, ghost: true, overlays, ..stressed.clone() }),
        shot("04_avion_fumee", wide, ViewSettings { smoke: Some(smoke), ..ViewSettings::default() }),
        shot(
            "05_avion_fumee_vitesse",
            wide,
            ViewSettings {
                smoke: Some(SmokeSettings { density: 1.0, color_by_speed: true, ..smoke }),
                ..ViewSettings::default()
            },
        ),
        shot(
            "06_avion_lignes",
            wide,
            ViewSettings { streamlines: Some(StreamlineSettings { count: 90, height: None }), ..ViewSettings::default() },
        ),
        shot("07_avion_tourbillons", wide, ViewSettings { vortices: Some(vortices), ..ViewSettings::default() }),
        shot("08_avion_dessous", below, ViewSettings { smoke: Some(smoke), ..base.clone() }),
        shot(
            "09_avion_coupe_x",
            wide,
            ViewSettings { slice: slice(SliceAxis::X, 0.55, Quantity::Vorticity), ..ViewSettings::default() },
        ),
        shot(
            "10_avion_maillage",
            view(-0.9, 0.5, Aabb { min: at - Vec3::splat(0.2), max: at + Vec3::splat(0.2) }),
            ViewSettings { show_edges: true, ..base.clone() },
        ),
    ];
    for shot in &shots {
        studio.take(shot, Some(&field))?;
    }

    // Sphère et champ d'essai du solveur
    let center = Vec3::new(0.0, 0.0, 0.62);
    let ball = VisFields::synthetic_sphere(&gpu, center, 0.25);
    studio.renderer.set_object(Some(&sphere(0.25)));
    studio.renderer.set_transform(Affine3A::from_translation(center));
    let scene = Aabb { min: center - Vec3::new(0.45, 0.4, 0.4), max: center + Vec3::new(1.0, 0.4, 0.4) };
    let side = view(-0.30, 0.16, scene);
    let speed = StreamlineSettings { count: 70, height: None };
    let shots = [
        shot("20_sphere_fumee", side, ViewSettings { smoke: Some(smoke), ..ViewSettings::default() }),
        shot(
            "21_sphere_coupe_vitesse",
            side,
            ViewSettings { slice: slice(SliceAxis::Y, 0.5, Quantity::Speed), ..ViewSettings::default() },
        ),
        shot(
            "22_sphere_coupe_pression",
            side,
            ViewSettings {
                slice: slice(SliceAxis::Y, 0.5, Quantity::Pressure),
                smoke: Some(SmokeSettings { density: 0.15, ..smoke }),
                ..ViewSettings::default()
            },
        ),
        shot(
            "23_sphere_coupe_vorticite",
            side,
            ViewSettings { slice: slice(SliceAxis::Y, 0.5, Quantity::Vorticity), ..ViewSettings::default() },
        ),
        shot("24_sphere_lignes", side, ViewSettings { streamlines: Some(speed), ..ViewSettings::default() }),
        shot(
            "25_sphere_tourbillons",
            side,
            ViewSettings { vortices: Some(VortexSettings { threshold: 0.12, ..vortices }), ..ViewSettings::default() },
        ),
    ];
    for shot in &shots {
        studio.take(shot, Some(&ball))?;
    }

    // Boîte posée sur le plateau : arêtes vives, ombre de contact
    let block = cuboid(Vec3::new(0.6, 0.3, 0.2), 12);
    studio.renderer.set_object(Some(&block));
    studio.renderer.set_transform(Affine3A::from_translation(Vec3::new(0.0, 0.0, 0.1)));
    let mut close = view(-0.7, 0.4, Aabb { min: Vec3::new(-0.35, -0.25, 0.0), max: Vec3::new(0.35, 0.25, 0.25) });
    studio.take(&shot("30_boite", close, ViewSettings { show_edges: true, ..base.clone() }), None)?;
    close.orthographic = true;
    close.orbit(Vec2::new(60.0, 60.0));
    studio.take(&shot("31_boite_orthographique", close, base.clone()), None)?;

    // Mêmes réglages pour un objet de 2 cm et un autre de 50 m
    studio.renderer.set_object(Some(&plane));
    for (name, scale) in [("40_petit", 0.0125), ("41_grand", 33.0)] {
        studio.renderer.set_transform(Affine3A::from_scale_rotation_translation(
            Vec3::splat(scale),
            glam::Quat::from_rotation_y(0.08),
            at * scale * 0.4,
        ));
        let bounds = Aabb { min: bounds.min * scale, max: bounds.max * scale };
        studio.take(&shot(name, view(-0.8, 0.30, bounds.expanded(0.1 * scale)), base.clone()), None)?;
    }
    Ok(())
}
