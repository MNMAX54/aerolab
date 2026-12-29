//! Images complètes : aucune erreur wgpu, aucun arrêt, et une géométrie conforme à la projection de la caméra.

use aero_cfd::{Gpu, VisFields};
use aero_geom::TriMesh;
use aero_render::*;
use glam::{Affine3A, Vec2, Vec3};
use std::sync::Arc;

fn strict_gpu() -> Gpu {
    let gpu = Gpu::headless().expect("GPU");
    gpu.device.on_uncaptured_error(Arc::new(|e: wgpu::Error| panic!("erreur wgpu : {e}")));
    gpu
}

fn sphere(radius: f32, n: u32) -> TriMesh {
    let mut mesh = TriMesh::default();
    for j in 0..=n {
        let (s, c) = (std::f32::consts::PI * j as f32 / n as f32).sin_cos();
        for i in 0..2 * n {
            let (y, x) = (std::f32::consts::PI * i as f32 / n as f32).sin_cos();
            mesh.positions.push(radius * Vec3::new(s * x, s * y, -c));
        }
    }
    for j in 0..n {
        for i in 0..2 * n {
            let (a, b) = (j * 2 * n + i, j * 2 * n + (i + 1) % (2 * n));
            mesh.triangles.extend([[a, b, b + 2 * n], [a, b + 2 * n, a + 2 * n]]);
        }
    }
    mesh
}

fn everything() -> ViewSettings {
    ViewSettings {
        surface: SurfaceColor::Stress,
        smoke: Some(SmokeSettings { density: 0.6, opacity: 0.8, color_by_speed: true }),
        streamlines: Some(StreamlineSettings { count: 40, height: Some(0.4) }),
        slice: Some(SliceSettings { axis: SliceAxis::Z, position: 0.5, quantity: Quantity::Vorticity, opacity: 0.7 }),
        vortices: Some(VortexSettings { threshold: 0.3, opacity: 0.8 }),
        show_edges: true,
        deformation: 3.0,
        ghost: true,
        overlays: vec![
            Overlay::Arrow { from: Vec3::ZERO, direction: Vec3::Z, length: 1.0, color: [0.2, 0.6, 0.4, 1.0] },
            Overlay::Sphere { center: Vec3::ZERO, radius: 0.3, color: [0.2, 0.5, 0.9, 0.5] },
            Overlay::Marker { at: Vec3::ZERO, color: [1.0, 0.8, 0.2, 1.0] },
        ],
        ..ViewSettings::default()
    }
}

fn frame(
    gpu: &Gpu,
    renderer: &mut Renderer,
    size: (u32, u32),
    camera: &Camera,
    settings: &ViewSettings,
    field: Option<&VisFields>,
    dt: f32,
) {
    let mut encoder = gpu.device.create_command_encoder(&Default::default());
    renderer.render(&mut encoder, size, camera, settings, field, dt);
    gpu.queue.submit([encoder.finish()]);
    gpu.wait();
}

/// Clarté perçue approchée d'un pixel, 0..255.
fn gray(image: &image::RgbaImage, at: Vec2) -> f32 {
    let (w, h) = (image.width() as f32, image.height() as f32);
    let p = image.get_pixel(((at.x * 0.5 + 0.5) * w) as u32, ((0.5 - at.y * 0.5) * h) as u32).0;
    f32::from(p[0]) * 0.3 + f32::from(p[1]) * 0.59 + f32::from(p[2]) * 0.11
}

#[test]
fn every_layer_survives_absurd_input() {
    let gpu = strict_gpu();
    let mut renderer = Renderer::new(&gpu);
    let field = VisFields::synthetic_sphere(&gpu, Vec3::new(0.0, 0.0, 1.0), 0.5);
    let camera = Camera::default();
    let all = everything();
    for size in [(0, 0), (1, 1), (1, 400), (320, 200), (333, 77)] {
        frame(&gpu, &mut renderer, size, &camera, &all, None, 0.016);
        frame(&gpu, &mut renderer, size, &camera, &all, Some(&field), 0.016);
    }
    let mesh = sphere(0.5, 24);
    renderer.set_object(Some(&mesh));
    let count = mesh.positions.len();
    for surface in
        [SurfaceColor::Plain, SurfaceColor::Pressure, SurfaceColor::Stress, SurfaceColor::Displacement, SurfaceColor::Safety]
    {
        frame(&gpu, &mut renderer, (320, 200), &camera, &ViewSettings { surface, ..all.clone() }, Some(&field), 0.016);
    }
    renderer.set_vertex_scalar(&vec![f32::NAN; count]);
    renderer.set_vertex_scalar(&[1.0; 3]);
    renderer.set_vertex_displacement(&vec![[f32::NAN, 1e30, 0.0]; count]);
    renderer.set_vertex_displacement(&vec![[0.0, 0.0, 0.01]; count]);
    let probes =
        |size, usage| gpu.device.create_buffer(&wgpu::BufferDescriptor { label: None, size, usage, mapped_at_creation: false });
    let pressure = ViewSettings { surface: SurfaceColor::Pressure, ..all.clone() };
    for buffer in
        [None, Some(probes(16, wgpu::BufferUsages::STORAGE)), Some(probes(16 * count as u64, wgpu::BufferUsages::COPY_DST))]
    {
        renderer.set_probe_buffer(buffer);
        frame(&gpu, &mut renderer, (320, 200), &camera, &pressure, Some(&field), 0.016);
    }
    let nan = f32::NAN;
    let absurd = ViewSettings {
        surface_range: (nan, nan),
        speed_range: (1.0, 1.0),
        cp_range: (f32::INFINITY, 0.0),
        deformation: nan,
        smoke: Some(SmokeSettings { density: nan, opacity: 9.0, color_by_speed: false }),
        streamlines: Some(StreamlineSettings { count: u32::MAX, height: Some(nan) }),
        slice: Some(SliceSettings { axis: SliceAxis::X, position: nan, quantity: Quantity::Pressure, opacity: nan }),
        vortices: Some(VortexSettings { threshold: nan, opacity: nan }),
        overlays: vec![
            Overlay::Arrow { from: Vec3::NAN, direction: Vec3::ZERO, length: nan, color: [nan; 4] },
            Overlay::Sphere { center: Vec3::ZERO, radius: -1.0, color: [1.0; 4] },
        ],
        ..all.clone()
    };
    let lost = Camera { target: Vec3::NAN, distance: nan, yaw: nan, pitch: nan, fov_y: nan, orthographic: true };
    for (camera, settings) in [(&camera, &absurd), (&lost, &all), (&lost, &absurd)] {
        frame(&gpu, &mut renderer, (320, 200), camera, settings, Some(&field), nan);
    }
    // Déplacement à chaque image, miroir, échelle nulle, transformation non finie
    let moves = (0..12).map(|i| Affine3A::from_rotation_y(i as f32) * Affine3A::from_translation(Vec3::X * i as f32));
    let odd = [
        Affine3A::from_scale(Vec3::new(-1.0, 1.0, 1.0)),
        Affine3A::from_scale(Vec3::ZERO),
        Affine3A::from_translation(Vec3::NAN),
    ];
    for transform in moves.chain(odd) {
        renderer.set_transform(transform);
        frame(&gpu, &mut renderer, (320, 200), &camera, &all, Some(&field), 0.2);
    }
    renderer.set_object(Some(&TriMesh { positions: vec![Vec3::NAN; 3], triangles: vec![[0, 1, 2], [7, 8, 9]] }));
    frame(&gpu, &mut renderer, (320, 200), &camera, &all, Some(&field), 0.016);
    renderer.set_object(None);
    frame(&gpu, &mut renderer, (320, 200), &camera, &all, None, 0.016);
    assert!(renderer.capture((0, 10), &camera, &all, None).is_err());
}

#[test]
fn the_silhouette_matches_the_projection() {
    let gpu = strict_gpu();
    let mut renderer = Renderer::new(&gpu);
    let (radius, center, size) = (0.4_f32, Vec3::new(0.1, -0.2, 0.9), (800, 500));
    renderer.set_object(Some(&sphere(radius, 96)));
    renderer.set_transform(Affine3A::from_translation(center));
    let settings = ViewSettings { show_platform: false, show_tunnel: false, ..ViewSettings::default() };
    for orthographic in [false, true] {
        let camera = Camera { target: center, distance: 2.0, yaw: 0.4, pitch: 0.2, fov_y: 0.7, orthographic };
        let image = renderer.capture(size, &camera, &settings, None).unwrap();
        // Rayon apparent d'une sphère : tangente du demi-angle asin(r/d), ou r en projection parallèle.
        let apparent = if orthographic { radius / 2.0 } else { (radius / 2.0_f32).asin().tan() } / 0.35_f32.tan();
        let lit = |r: f32, a: f32| gray(&image, Vec2::new(r * a.cos() * 500.0 / 800.0, r * a.sin())) > 50.0;
        for k in 0..32 {
            let a = k as f32 * 0.196;
            assert!(lit(apparent * 0.985, a), "trou dans la silhouette à {a}");
            assert!(!lit(apparent * 1.015, a), "débordement de la silhouette à {a}");
        }
    }
}

#[test]
fn the_shadow_falls_where_the_light_sends_it() {
    let gpu = strict_gpu();
    let mut renderer = Renderer::new(&gpu);
    let center = Vec3::new(0.0, 0.0, 0.8);
    renderer.set_object(Some(&sphere(0.3, 48)));
    renderer.set_transform(Affine3A::from_translation(center));
    let settings = ViewSettings { show_tunnel: false, ..ViewSettings::default() };
    let camera = Camera { target: Vec3::ZERO, distance: 6.0, yaw: 0.0, pitch: 0.9, fov_y: 0.5, orthographic: false };
    let image = renderer.capture((900, 900), &camera, &settings, None).unwrap();
    let light = Vec3::new(-0.4191, -0.4990, 0.7585);
    let foot = center - light * (center.z / light.z);
    // Moyenne sur un petit carré : le quadrillage ne doit pas fausser la comparaison.
    let around = |p: Vec3| {
        let offsets = (0..49).map(|i| Vec3::new((i % 7) as f32 - 3.0, (i / 7) as f32 - 3.0, 0.0) * 0.012);
        offsets.map(|o| gray(&image, camera.project(p + o, 1.0).unwrap())).sum::<f32>() / 49.0
    };
    let (dark, bright) = (around(foot), around(Vec3::new(-foot.x, -foot.y, 0.0)));
    assert!(dark < 0.65 * bright, "ombre {dark}, sol éclairé {bright}");
}

#[test]
fn stopping_the_wind_freezes_the_picture() {
    let gpu = strict_gpu();
    let mut renderer = Renderer::new(&gpu);
    let field = VisFields::synthetic_sphere(&gpu, Vec3::new(0.0, 0.0, 1.0), 0.5);
    let camera = Camera { target: Vec3::Z, distance: 5.0, ..Camera::default() };
    let still = ViewSettings { smoke: everything().smoke, animate: false, ..ViewSettings::default() };
    let first = renderer.capture((400, 300), &camera, &still, Some(&field)).unwrap();
    for _ in 0..10 {
        frame(&gpu, &mut renderer, (320, 200), &camera, &still, Some(&field), 0.02);
    }
    assert!(renderer.capture((400, 300), &camera, &still, Some(&field)).unwrap() == first);
    let empty = Renderer::new(&gpu).capture((400, 300), &camera, &ViewSettings::default(), Some(&field)).unwrap();
    assert!(empty != first, "la fumée doit être visible");
}
