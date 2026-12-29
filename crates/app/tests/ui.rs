//! Pilotage de la vraie interface sans fenêtre : gestes, fichiers, calculs, erreurs.
//!
//! `AEROLAB_SHOTS=dossier` enregistre les captures.

use aero_cfd::Quality;
use aero_geom::samples::Sample;
use aero_render::SurfaceColor;
use aerolab::app::{App, Export, Tab};
use aerolab::cli::Options;
use aerolab::engine::{Attachment, Detail, Origin};
use aerolab::gizmo::{Gizmo, Handle};
use aerolab::placement::Axis;
use egui::{Modifiers, PointerButton, Pos2, vec2};
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

/// Multiplie les durées maximales : `AEROLAB_PATIENCE=6` quand un autre programme occupe déjà la carte graphique.
fn patience() -> u64 {
    std::env::var("AEROLAB_PATIENCE").ok().and_then(|p| p.parse().ok()).unwrap_or(1).max(1)
}

/// Un seul essai à la fois sur le GPU.
static GPU: Mutex<()> = Mutex::new(());

struct Bench {
    h: Harness<'static, App>,
    _gpu: MutexGuard<'static, ()>,
}

impl Bench {
    fn new(size: [f32; 2], start: Option<Origin>) -> Self {
        let guard = GPU.lock().unwrap_or_else(|e| e.into_inner());
        let mut setup = egui_wgpu::WgpuSetupCreateNew::without_display_handle();
        setup.power_preference = wgpu::PowerPreference::HighPerformance;
        setup.device_descriptor = Arc::new(aero_cfd::Gpu::device_descriptor);
        let h = Harness::builder()
            .with_size(size)
            .with_pixels_per_point(if std::env::var_os("AEROLAB_SHOTS").is_some() { 1.6 } else { 1.0 })
            .with_max_steps(200)
            .allow_missing_glyphs()
            .wgpu_setup(egui_wgpu::WgpuSetup::CreateNew(setup))
            .build_eframe(move |cc| App::new(cc, start.map(|origin| Box::new(Options::new(origin)))).expect("démarrage"));
        let mut b = Self { h, _gpu: guard };
        b.steps(3);
        b
    }
    fn app(&mut self) -> &mut App {
        self.h.state_mut()
    }
    fn steps(&mut self, n: usize) {
        for _ in 0..n {
            self.h.step();
        }
    }
    fn until(&mut self, seconds: u64, what: &str, done: impl Fn(&App) -> bool) {
        let (t, limit) = (Instant::now(), Duration::from_secs(seconds * patience()));
        while !done(self.h.state()) {
            assert!(t.elapsed() < limit, "trop long : {what}");
            self.h.step();
            std::thread::sleep(Duration::from_millis(12));
        }
        self.steps(3);
    }
    fn sample(&mut self, s: Sample) {
        self.app().load_sample(s);
        self.until(30, "chargement", |a| a.model.is_some() && a.loading.is_none());
        self.until(30, "surfaces", |a| a.areas().is_some());
    }
    fn shot(&mut self, name: &str) {
        if let Some(dir) = std::env::var_os("AEROLAB_SHOTS") {
            self.steps(2);
            self.h.render().expect("rendu").save(PathBuf::from(dir).join(format!("{name}.png"))).expect("png");
        }
    }
    fn click(&mut self, label: &str) {
        self.h.get_by_label(label).click();
        self.steps(3);
    }
    fn button(&mut self, pos: Pos2, button: PointerButton, pressed: bool, modifiers: Modifiers) {
        self.h.event_modifiers(egui::Event::PointerButton { pos, button, pressed, modifiers }, modifiers);
        self.h.step();
    }
    fn drag(&mut self, from: Pos2, to: Pos2, button: PointerButton, modifiers: Modifiers, end: bool) {
        self.h.hover_at(from);
        self.steps(2);
        self.button(from, button, true, modifiers);
        for i in 1..=10 {
            self.h.hover_at(from + (to - from) * (i as f32 / 10.0));
            self.h.step();
        }
        if end {
            self.button(to, button, false, modifiers);
            self.steps(2);
        }
    }
    fn tap(&mut self, at: Pos2) {
        self.h.hover_at(at);
        self.steps(2);
        self.button(at, PointerButton::Primary, true, Modifiers::NONE);
        self.button(at, PointerButton::Primary, false, Modifiers::NONE);
        self.steps(2);
    }
    fn run_preview(&mut self) {
        self.app().air.quality = Quality::Preview;
        self.app().start();
        self.until(30, "départ", |a| a.run.is_some());
    }
}

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join("aerolab-tests");
    std::fs::create_dir_all(&dir).unwrap();
    dir.join(name)
}

#[derive(Debug)]
struct Dropped(PathBuf);
impl egui::DroppedFile for Dropped {
    fn path(&self) -> &Path {
        &self.0
    }
    fn bytes(&self) -> Result<Vec<u8>, String> {
        std::fs::read(&self.0).map_err(|e| e.to_string())
    }
}

#[test]
fn empty_start_then_sample_button() {
    let mut b = Bench::new([1440.0, 900.0], None);
    b.steps(4);
    b.shot("01-vide");
    b.h.get_by_label_contains("Dépose ton fichier STL ici");
    b.click(Sample::Airplane.label());
    b.until(30, "avion", |a| a.areas().is_some());
    assert!(b.app().pose.pitch.is_finite() && b.app().height() >= 0.0);
    b.shot("02-avion");
}

#[test]
fn dropped_file_units_and_errors() {
    let mut b = Bench::new([1440.0, 900.0], None);
    // une aile d'un mètre écrite en millimètres
    let mut mesh = Sample::Wing.build();
    let longest = mesh.aabb().size().max_element();
    mesh.positions.iter_mut().for_each(|p| *p *= 1000.0);
    let path = scratch("aile essai.stl");
    aero_geom::write_stl_binary(&mesh, &mut std::fs::File::create(&path).unwrap()).unwrap();

    b.h.input_mut().hovered_files.push(egui::HoveredFile { path: Some(path.clone()), ..Default::default() });
    b.steps(1);
    b.shot("03-survol");
    b.h.input_mut().hovered_files.clear();
    b.h.input_mut().dropped_files.push(Arc::new(Dropped(path)));
    b.steps(1);
    b.h.input_mut().dropped_files.clear();
    b.until(30, "import", |a| a.model.is_some());
    assert!((b.app().size() - f64::from(longest)).abs() < 1e-3 * f64::from(longest), "millimètres devinés");
    b.click("cm");
    assert!((b.app().size() - 10.0 * f64::from(longest)).abs() < 1e-2 * f64::from(longest));
    b.app().undo();
    assert!((b.app().size() - f64::from(longest)).abs() < 1e-3 * f64::from(longest));

    // un fichier illisible n'efface pas l'objet en place
    let bad = scratch("casse.stl");
    std::fs::write(&bad, b"solid rien du tout\nendsolid").unwrap();
    b.app().load(Origin::File(bad));
    b.until(20, "erreur", |a| a.loading.is_none());
    assert!(b.app().toast.as_ref().is_some_and(|t| t.error) && b.app().model.is_some());
    b.shot("04-fichier-illisible");
    b.app().load(Origin::File("/nexiste/pas.stl".into()));
    b.until(20, "erreur", |a| a.loading.is_none());
    assert!(b.app().toast.as_ref().is_some_and(|t| t.error));
}

#[test]
fn handles_camera_and_undo() {
    let mut b = Bench::new([1440.0, 900.0], None);
    b.sample(Sample::Airplane);
    let start = b.app().pose;
    let view = b.app().screen();
    let from = Gizmo::grab_point(&view, start.position, Handle::Move(Axis::Z)).unwrap();
    b.drag(from, from - vec2(0.0, 60.0), PointerButton::Primary, Modifiers::NONE, true);
    let up = b.app().pose;
    assert!(up.position.z > start.position.z + 0.01 && up.position.x == start.position.x, "{up:?}");
    b.h.key_press_modifiers(Modifiers::COMMAND, egui::Key::Z);
    b.steps(2);
    assert_eq!(b.app().pose, start);
    b.h.key_press_modifiers(Modifiers::COMMAND | Modifiers::SHIFT, egui::Key::Z);
    b.steps(2);
    assert_eq!(b.app().pose, up);

    // rotation par crans de 5° avec Maj
    let view = b.app().screen();
    let from = Gizmo::grab_point(&view, up.position, Handle::Turn(Axis::Y)).unwrap();
    b.drag(from, from + vec2(24.0, 40.0), PointerButton::Primary, Modifiers::SHIFT, false);
    b.shot("05-poignee");
    b.button(from + vec2(24.0, 40.0), PointerButton::Primary, false, Modifiers::SHIFT);
    b.steps(2);
    let turned = b.app().pose;
    let delta = turned.pitch - up.pitch;
    assert!(delta.abs() >= 5.0 - 1e-6 && (delta / 5.0 - (delta / 5.0).round()).abs() < 1e-6, "cran de 5° : {delta}");
    assert!(turned.yaw.abs() < 1e-6 && turned.roll.abs() < 1e-6);

    // la caméra tourne sans toucher à l'objet
    let camera = b.app().camera;
    let corner = b.app().viewport.left_bottom() + vec2(260.0, -80.0);
    b.drag(corner, corner + vec2(90.0, 20.0), PointerButton::Primary, Modifiers::NONE, true);
    assert!(b.app().camera.yaw != camera.yaw && b.app().pose == turned);
    let target = b.app().camera.target;
    b.drag(corner, corner + vec2(60.0, 0.0), PointerButton::Secondary, Modifiers::NONE, true);
    assert!(b.app().camera.target != target);
    b.click("Face");
    b.steps(4);
    b.shot("06-face");
}

#[test]
fn wind_then_stress_then_exports() {
    let mut b = Bench::new([1440.0, 900.0], None);
    b.sample(Sample::Airplane);
    b.run_preview();
    b.until(40, "moyenne", |a| a.snapshot.as_ref().is_some_and(|s| s.progress > 0.5));
    b.shot("07-soufflerie");
    b.until(300, "résultat stable", |a| a.finished);
    let aero = b.app().aero().expect("efforts");
    assert!(aero.force.x > 0.0 && aero.coefficients.cx.is_finite(), "{aero:?}");
    b.steps(20);
    b.shot("08-resultats");
    b.app().view.slice_on = true;
    b.app().view.lines_on = true;
    b.app().view.smoke_on = false;
    b.steps(6);
    b.shot("09-coupe");
    b.app().view.slice_on = false;

    b.app().open = [false, false, true];
    b.app().structure.detail = Detail::Quick;
    b.app().solve();
    b.until(120, "contraintes", |a| a.solving.is_none());
    b.until(30, "vitesse limite", |a| a.limit.is_some() || a.solved.is_none());
    b.app().view.lines_on = false;
    let max = b.app().combined.max_von_mises;
    assert!(max > 0.0, "{:?}", b.app().toast.as_ref().map(|t| t.text.clone()));
    b.shot("10-contraintes");
    // deux fois plus vite : l'air pousse quatre fois plus, sans refaire le calcul
    b.app().speed *= 2.0;
    b.steps(2);
    assert!(b.app().combined.max_von_mises > 2.0 * max);
    b.app().view.surface = SurfaceColor::Safety;
    b.steps(2);
    b.shot("11-securite");

    for (what, name) in
        [(Export::Report, "rapport.html"), (Export::Csv, "efforts.csv"), (Export::Image, "vue.png"), (Export::Vtk, "air.vtk")]
    {
        let path = scratch(name);
        let _ = std::fs::remove_file(&path);
        b.app().export_to(what, path.clone());
        b.until(60, name, |a| a.toast.as_ref().is_some_and(|t| t.text.contains(name) || t.error));
        assert!(!b.app().toast.as_ref().unwrap().error, "{}", b.app().toast.as_ref().unwrap().text);
        assert!(std::fs::metadata(&path).unwrap().len() > 1000);
    }
    let html = std::fs::read_to_string(scratch("rapport.html")).unwrap();
    assert_eq!(html.matches("<figure>").count(), 3);
    b.shot("12-export");

    // bouger l'objet périme le résultat
    b.app().edit_pose(|p| p.pitch += 3.0);
    b.steps(3);
    assert!(b.app().run_stale() && b.app().struct_stale() && !b.app().flow_visible());
    b.app().tab = Tab::Air;
    b.steps(2);
    b.shot("13-perime");
    b.h.get_by_label("Relancer la soufflerie");
}

#[test]
fn support_zones_and_small_window() {
    let mut b = Bench::new([1100.0, 700.0], None);
    b.shot("14-petit-vide");
    b.sample(Sample::Wing);
    b.app().open = [false, false, true];
    b.app().structure.attachment = Attachment::Zones;
    b.app().tool = aerolab::app::Tool::PlaceZone;
    let (view, center) = (b.app().screen(), b.app().pose.position);
    let at = view.to_screen(center).unwrap();
    b.tap(at);
    assert_eq!(b.app().structure.zones.len(), 1, "clic sur l'objet");
    b.app().tool = aerolab::app::Tool::PlaceForce;
    b.steps(2);
    b.tap(at + vec2(30.0, 12.0));
    b.shot("15-petit-zones");
    b.app().structure.detail = Detail::Quick;
    b.app().solve();
    b.until(120, "contraintes", |a| a.solving.is_none());
    b.shot("16-petit-contraintes");
    assert!(b.app().solved.is_some(), "{:?}", b.app().toast.as_ref().map(|t| t.text.clone()));
}

#[test]
fn polar_sweep() {
    let mut b = Bench::new([1440.0, 900.0], None);
    b.sample(Sample::Wing);
    b.app().tab = Tab::Polar;
    b.app().polar.settings = aerolab::engine::PolarSettings { from: 0.0, to: 8.0, step: 4.0, quality: Quality::Preview };
    b.steps(2);
    b.click("Lancer les 3 essais");
    b.until(40, "premier essai", |a| a.polar.job.is_some());
    b.shot("17-polaire-en-cours");
    b.until(400, "polaire", |a| a.polar.job.is_none());
    let p = b.app().polar_points();
    assert_eq!(p.len(), 3, "{:?}", b.app().toast.as_ref().map(|t| t.text.clone()));
    assert!(p[2].coefficients.cz > p[0].coefficients.cz, "la portance monte avec l'incidence");
    b.shot("18-polaire");
}

#[test]
fn live_mode_menus_and_custom_material() {
    let mut b = Bench::new([1440.0, 900.0], None);
    b.sample(Sample::Car);
    assert!(b.app().height().abs() < 1e-6, "la voiture est posée");
    b.shot("19-voiture");
    b.click("Changer");
    b.steps(2);
    b.shot("20-changer");
    b.h.key_press(egui::Key::Escape);
    b.steps(2);
    // quoi que donne ce cas difficile (roues au contact du sol), l'application reste utilisable
    b.run_preview();
    b.until(120, "voiture", |a| a.finished || a.failed() || a.snapshot.as_ref().is_some_and(|s| s.progress > 0.4));
    b.shot("23-voiture-calcul");
    b.sample(Sample::Cube);
    b.app().set_ground(aero_cfd::Ground::Fixed);
    b.app().live = true;
    b.until(60, "départ direct", |a| a.run.is_some());
    b.until(200, "écoulement", |a| a.snapshot.as_ref().is_some_and(|s| s.progress > 0.3));
    let first = b.app().run.as_ref().unwrap().info.pose;
    b.app().edit_pose(|p| p.yaw = 10.0);
    b.until(200, "relance directe", |a| a.run.as_ref().is_some_and(|r| r.info.pose != first));
    assert!(!b.app().run_stale() && b.app().height().abs() < 1e-3);
    b.app().live = false;
    b.app().view.vortices_on = true;
    b.until(200, "sillage", |a| a.snapshot.as_ref().is_some_and(|s| s.progress > 0.5));
    b.click("Réglages");
    b.steps(2);
    b.shot("21-reglages");
    b.app().open = [false, false, true];
    b.app().structure.material.name = "Personnalisé".into();
    b.app().structure.shell = true;
    b.steps(2);
    b.shot("22-matiere");
}

#[test]
fn part_bench_with_a_reinforcement() {
    let write = |name: &str, x: f32, side: f32| {
        let path = scratch(name);
        let mesh = aero_geom::samples::cuboid(glam::Vec3::new(side, side, x));
        aero_geom::write_stl_binary(&mesh, &mut std::fs::File::create(&path).unwrap()).unwrap();
        path
    };
    let (post, bar) = (write("poteau.stl", 200.0, 20.0), write("tige.stl", 200.0, 8.0));
    let mut b = Bench::new([1440.0, 900.0], Some(Origin::File(post)));
    b.until(30, "poteau", |a| a.model.is_some());
    let give = |b: &mut Bench| {
        b.app().tab = Tab::Bench;
        b.steps(2);
        b.click("Tester la pièce");
        b.until(120, "banc d'essai", |a| a.benching.is_none());
        let worst = b.app().bench.as_ref().expect("résultat").trials.iter().map(|t| t.give).fold(0.0, f64::max);
        b.shot("24-piece");
        worst
    };
    let alone = give(&mut b);
    b.app().open = [false, false, true];
    b.steps(2);
    b.h.get_by_label("Ajouter un renfort…");
    b.app().add_insert(&bar);
    b.app().add_insert(&bar); // refusé : déjà là
    b.steps(2);
    assert!(b.app().bench_stale());
    b.shot("25-renfort");
    assert_eq!(b.app().structure.inserts.len(), 1);
    let stiffened = give(&mut b);
    assert!(stiffened < 0.75 * alone, "le tube doit raidir : {stiffened} contre {alone}");
    b.click("Retirer");
    assert!(b.app().structure.inserts.is_empty());
}
