//! Vue 3D : rendu hors écran affiché comme une image, caméra, poignées, dépôt et clics sur l'objet.

use super::{theme, toolbar, widgets as w};
use crate::app::{App, Tool};
use crate::engine::{AddedForce, Attachment, Direction, Zone};
use crate::format as f;
use crate::gizmo::{Gizmo, View};
use aero_geom::samples::Sample;
use aero_render::{Overlay, SurfaceColor, ViewSettings};
use egui::{Align2, Color32, CursorIcon, PointerButton, Rect, Sense, Ui, pos2, vec2};
use glam::{Vec2, Vec3};

impl App {
    pub const SPEED_RANGE: (f32, f32) = (0.0, 1.6);
    pub const CP_RANGE: (f32, f32) = (-1.5, 1.0);

    /// Bornes de l'échelle de couleur de la surface, dans l'unité du champ (Cp, Pa, m, sans unité).
    pub fn surface_range(&self) -> (f32, f32) {
        match self.view.surface {
            SurfaceColor::Plain | SurfaceColor::Pressure => Self::CP_RANGE,
            SurfaceColor::Stress => (0.0, self.combined.max_von_mises.max(1.0)),
            SurfaceColor::Displacement => (0.0, self.combined.max_displacement.max(1e-9)),
            SurfaceColor::Safety => (0.0, 4.0),
        }
    }

    /// Réglages transmis au rendu pour l'état actuel de l'application.
    pub fn view_settings(&mut self) -> ViewSettings {
        let flow = self.flow_visible();
        let structure = self.structure_visible();
        let v = &self.view;
        let surface = match v.surface {
            SurfaceColor::Pressure if !flow => SurfaceColor::Plain,
            SurfaceColor::Stress | SurfaceColor::Displacement | SurfaceColor::Safety if !structure => SurfaceColor::Plain,
            s => s,
        };
        let mechanical = matches!(surface, SurfaceColor::Stress | SurfaceColor::Displacement | SurfaceColor::Safety);
        let deform = mechanical && v.deform;
        let mut settings = ViewSettings {
            surface,
            surface_range: self.surface_range(),
            smoke: (flow && v.smoke_on).then_some(v.smoke),
            streamlines: (flow && v.lines_on).then_some(v.lines),
            slice: (flow && v.slice_on).then_some(v.slice),
            vortices: (flow && v.vortices_on).then_some(v.vortices),
            speed_range: Self::SPEED_RANGE,
            cp_range: Self::CP_RANGE,
            deformation: if deform { self.amplification() as f32 } else { 0.0 },
            ghost: deform && v.ghost,
            show_tunnel: flow,
            overlays: Vec::new(),
            animate: self.interacting || flow,
            ..Default::default()
        };
        settings.overlays = self.overlays(mechanical);
        settings
    }

    fn overlays(&mut self, mechanical: bool) -> Vec<Overlay> {
        let Some(model) = self.model.clone() else { return Vec::new() };
        let color = |c: Color32, a: f32| {
            let [r, g, b, _] = c.to_normalized_gamma_f32();
            [r, g, b, a]
        };
        let mut out = Vec::new();
        let size = self.size() as f32;
        // flèche du vent, en amont
        let (from, length) = self.wind_arrow();
        out.push(Overlay::Arrow { from, direction: Vec3::X, length, color: color(theme::TEXT, 0.9) });
        if self.structure.attachment == Attachment::Zones {
            for z in &self.structure.zones {
                out.push(Overlay::Sphere {
                    center: self.pose.to_world(z.at).as_vec3(),
                    radius: z.radius as f32,
                    color: color(theme::ACCENT, 0.45),
                });
            }
        }
        for a in &self.structure.forces {
            let direction = a.world_direction(&self.pose).as_vec3();
            let length = 0.22 * size;
            let at = self.pose.to_world(a.at).as_vec3();
            // la pointe touche la surface, sauf si la force tire vers l'extérieur
            let outward = (self.pose.rotation() * a.normal.as_dvec3()).as_vec3().dot(direction) > 0.0;
            let from = if outward { at } else { at - direction * length };
            out.push(Overlay::Arrow { from, direction, length, color: color(theme::WARN, 1.0) });
        }
        if mechanical && let Some(p) = model.display.positions.get(self.combined.max_von_mises_at) {
            let mut at = self.pose.to_world(*p).as_vec3();
            if let (true, Some(d)) = (self.view.deform, self.combined.displacement.get(self.combined.max_von_mises_at)) {
                at += Vec3::from_array(*d) * self.amplification() as f32;
            }
            out.push(Overlay::Marker { at, color: [1.0, 1.0, 1.0, 1.0] });
        }
        out
    }

    pub(crate) fn wind_arrow(&mut self) -> (Vec3, f32) {
        let b = self.world_bounds();
        let size = self.size() as f32;
        let length = 0.22 * size;
        (Vec3::new(b.min.x - 0.12 * size - length, b.center().y, b.center().z), length)
    }

    /// Dessine la scène dans la texture affichée par egui.
    fn render_scene(&mut self, size: (u32, u32), dt: f32) -> egui::TextureId {
        self.upload_scalars();
        let mut settings = self.view_settings();
        if let Some(t) = self.bench_trial() {
            let amplify = t.amplify(self.size() as f32);
            settings = ViewSettings {
                surface: SurfaceColor::Stress,
                surface_range: (0.0, (t.load / t.breaks_at) as f32),
                deformation: amplify,
                ghost: true,
                show_platform: settings.show_platform,
                show_tunnel: false,
                ..Default::default()
            };
        }
        let field = self.run.as_ref().filter(|_| self.flow_visible()).map(|r| r.handle.vis());
        let mut encoder = self.gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("vue") });
        let image = self.renderer.render(&mut encoder, size, &self.camera, &settings, field.as_deref(), dt);
        // egui attend des valeurs sRVB brutes : lue telle quelle, une texture « sRGB » serait décodée et la vue bien trop sombre
        let source = image.texture();
        let extent = source.size();
        if self.screen_texture.as_ref().is_none_or(|t| t.size() != extent) {
            self.screen_texture = Some(self.gpu.device.create_texture(&wgpu::TextureDescriptor {
                label: Some("vue egui"),
                size: extent,
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rgba8Unorm,
                usage: wgpu::TextureUsages::COPY_DST | wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            }));
            self.texture_dirty = true;
        }
        let Some(copy) = &self.screen_texture else { return egui::TextureId::default() };
        encoder.copy_texture_to_texture(source.as_image_copy(), copy.as_image_copy(), extent);
        self.gpu.queue.submit([encoder.finish()]);
        if let (Some(id), false) = (self.texture, self.texture_dirty) {
            return id;
        }
        self.texture_dirty = false;
        let view = copy.create_view(&wgpu::TextureViewDescriptor::default());
        let mut egui_renderer = self.target.renderer.write();
        match self.texture {
            Some(id) => {
                egui_renderer.update_egui_texture_from_wgpu_texture(&self.gpu.device, &view, wgpu::FilterMode::Linear, id);
                id
            }
            None => {
                let id = egui_renderer.register_native_texture(&self.gpu.device, &view, wgpu::FilterMode::Linear);
                self.texture = Some(id);
                id
            }
        }
    }

    /// Envoie au GPU le champ scalaire demandé par le mode de couleur.
    pub(crate) fn upload_scalars(&mut self) {
        if let Some(t) = self.bench_trial() {
            if self.bench_uploaded != Some(self.bench_shown) {
                let (ratio, displacement) = (t.ratio.clone(), t.displacement.clone());
                self.renderer.set_vertex_scalar(&ratio);
                self.renderer.set_vertex_displacement(&displacement);
                self.bench_uploaded = Some(self.bench_shown);
            }
            return;
        }
        if self.bench_uploaded.take().is_some() {
            // retour aux contraintes de l'air : tout recharger
            self.renderer.set_vertex_displacement(&self.combined.displacement);
            self.scalar_for = None;
        }
        let Some(solved) = &self.solved else { return };
        let surface = self.view.surface;
        if self.scalar_for == Some(surface) {
            return;
        }
        let c = &self.combined;
        let limit = solved.settings.material.yield_strength as f32;
        let values: Vec<f32> = match surface {
            SurfaceColor::Displacement => c.displacement.iter().map(|d| Vec3::from_array(*d).length()).collect(),
            SurfaceColor::Safety => c.von_mises.iter().map(|s| (limit / s.max(1e-3)).min(1e3)).collect(),
            SurfaceColor::Stress => c.von_mises.clone(),
            _ => return,
        };
        self.renderer.set_vertex_scalar(&values);
        self.scalar_for = Some(surface);
    }

    /// Image de la vue actuelle, relue côté processeur.
    pub fn capture_view(&mut self, size: (u32, u32)) -> anyhow::Result<image::RgbaImage> {
        let settings = self.view_settings();
        self.capture_with(size, &settings, None)
    }
    pub fn capture_with(
        &mut self,
        size: (u32, u32),
        settings: &ViewSettings,
        camera: Option<aero_render::Camera>,
    ) -> anyhow::Result<image::RgbaImage> {
        self.upload_scalars();
        let field = self.run.as_ref().filter(|_| self.flow_visible()).map(|r| r.handle.vis());
        self.renderer.capture(size, &camera.unwrap_or(self.camera), settings, field.as_deref())
    }

    pub fn screen(&self) -> View {
        View { camera: self.camera, rect: self.viewport }
    }
}

pub fn show(app: &mut App, ui: &mut Ui) {
    let rect = ui.available_rect_before_wrap();
    app.viewport = rect;
    let response = ui.allocate_rect(rect, Sense::click_and_drag());
    animate_camera(app, ui);
    interact(app, ui, &response);

    let ppp = ui.ctx().pixels_per_point();
    let size = ((rect.width() * ppp).round().max(8.0) as u32, (rect.height() * ppp).round().max(8.0) as u32);
    let dt = ui.input(|i| i.stable_dt).min(0.1);
    let texture = app.render_scene(size, dt);
    ui.painter().image(texture, rect, Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)), Color32::WHITE);

    if app.model.is_none() {
        empty(app, ui, rect);
        return;
    }
    wind_label(app, ui, rect);
    if app.view.handles && app.tool == Tool::None {
        let height = app.height();
        let view = app.screen();
        let painter = ui.painter().with_clip_rect(rect);
        app.gizmo.draw(&painter, &view, app.pose.position);
        let pointer = response.hover_pos().or(ui.input(|i| i.pointer.latest_pos()));
        if let (Some(text), Some(p)) = (app.gizmo.readout(&app.pose, height), pointer) {
            tag(&painter, p + vec2(18.0, -26.0), &text, theme::medium(14.0));
        } else if let (Some(h), Some(p)) = (app.gizmo.hover, pointer) {
            tag(&painter, p + vec2(18.0, -22.0), &format!("{}  ·  Maj{}: par crans", h.hint(), f::NNBSP), theme::body(12.0));
        }
    }
    if let (true, Some(at)) = (app.view.surface == SurfaceColor::Stress && app.structure_visible(), max_stress_point(app)) {
        let view = app.screen();
        if let Some(p) = view.to_screen(at) {
            tag(
                &ui.painter().with_clip_rect(rect),
                p + vec2(14.0, -24.0),
                &format!("max. {}", f::si(f64::from(app.combined.max_von_mises), "Pa")),
                theme::medium(12.5),
            );
        }
    }
    let below = toolbar::show(app, ui, rect);
    if app.view.deform
        && app.structure_visible()
        && matches!(app.view.surface, SurfaceColor::Stress | SurfaceColor::Displacement | SurfaceColor::Safety)
    {
        let n = app.amplification();
        if n > 1.0 {
            let text = format!("Déformation amplifiée ×{}{}", f::NNBSP, f::trimmed(n, 0));
            let painter = ui.painter().with_clip_rect(rect);
            tag(&painter, pos2(rect.left() + 20.0, below + 12.0), &text, theme::body(12.0));
        }
    }
}

fn max_stress_point(app: &App) -> Option<glam::DVec3> {
    let i = app.combined.max_von_mises_at;
    let p = *app.model.as_ref()?.display.positions.get(i)?;
    let mut at = app.pose.to_world(p);
    if app.view.deform {
        at += Vec3::from_array(*app.combined.displacement.get(i)?).as_dvec3() * app.amplification();
    }
    Some(at)
}

/// Étiquette lisible posée sur la vue.
fn tag(painter: &egui::Painter, at: egui::Pos2, text: &str, font: egui::FontId) {
    let g = painter.layout_no_wrap(text.into(), font, theme::TEXT);
    let mut rect = Rect::from_min_size(at, g.size()).expand2(vec2(8.0, 4.0));
    let clip = painter.clip_rect().shrink(4.0);
    let shift = vec2((clip.right() - rect.right()).min(0.0), (clip.top() - rect.top()).max(0.0));
    rect = rect.translate(shift);
    painter.rect_filled(rect, 6.0, theme::GLASS);
    painter.galley(rect.min + vec2(8.0, 4.0), g, theme::TEXT);
}

fn wind_label(app: &mut App, ui: &Ui, rect: Rect) {
    let (from, _) = app.wind_arrow();
    let up = 0.05 * app.size();
    let Some(p) = app.screen().to_screen(from.as_dvec3() + glam::DVec3::Z * up) else { return };
    // en vue mécanique, c'est le vent choisi au curseur « Et si… » qui compte
    let mechanical = matches!(app.view.surface, SurfaceColor::Stress | SurfaceColor::Displacement | SurfaceColor::Safety);
    let studied = mechanical && app.structure_visible() && app.solved.as_ref().is_some_and(|s| s.has_air());
    let speed = if studied { app.speed } else { app.air.speed };
    let text = format!("Vent  {}", f::unit(f::trimmed(speed, 1), "m/s"));
    if rect.shrink(20.0).contains(p) {
        ui.painter().with_clip_rect(rect).text(p, Align2::LEFT_BOTTOM, text, theme::medium(12.5), theme::TEXT);
    }
}

fn animate_camera(app: &mut App, ui: &Ui) {
    let Some((from, to, start)) = app.glide else { return };
    let t = ((ui.input(|i| i.time) - start) / 0.28).clamp(0.0, 1.0) as f32;
    if t >= 1.0 {
        app.camera = to;
        app.glide = None;
        return;
    }
    let s = t * t * (3.0 - 2.0 * t);
    let mix = |a: f32, b: f32| a + (b - a) * s;
    let turn = (to.yaw - from.yaw + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI;
    app.camera.target = from.target.lerp(to.target, s);
    app.camera.distance = mix(from.distance, to.distance);
    app.camera.yaw = from.yaw + turn * s;
    app.camera.pitch = mix(from.pitch, to.pitch);
    ui.ctx().request_repaint();
}

/// Point de l'objet sous le pointeur : position et normale, repère du fichier.
fn hit(app: &App, p: egui::Pos2) -> Option<(Vec3, Vec3)> {
    let model = app.model.as_ref()?;
    let (origin, dir) = app.screen().ray(p);
    let inverse = app.pose.matrix().inverse();
    let (o, d) = (inverse.transform_point3(origin), inverse.transform_vector3(dir));
    let far = 1e4 * app.camera.distance.max(1.0);
    let h = model.bvh.raycast(o, d, far)?;
    let n = model.source.area_vector(h.tri as usize).normalize_or(Vec3::Z);
    Some((o + d * h.t, if n.dot(d) > 0.0 { -n } else { n }))
}

fn interact(app: &mut App, ui: &Ui, r: &egui::Response) {
    let pointer = ui.input(|i| i.pointer.latest_pos());
    let shift = ui.input(|i| i.modifiers.shift);
    app.interacting = r.dragged() || ui.input(|i| i.pointer.any_down()) || app.glide.is_some();
    if app.model.is_none() {
        return;
    }
    let view = app.screen();
    let handles = app.view.handles && app.tool == Tool::None;

    // poignées
    if app.gizmo.is_dragging() {
        if let Some(p) = pointer.filter(|_| ui.input(|i| i.pointer.primary_down())) {
            let size = app.size();
            if let Some(pose) = app.gizmo.update(&view, p, shift, size) {
                match app.gizmo.drag.as_ref().map(|d| d.handle) {
                    Some(crate::gizmo::Handle::Move(_)) => {
                        app.pose = pose;
                        // la plateforme arrête l'objet
                        if app.height() < 0.0 {
                            app.set_height(0.0);
                        }
                    }
                    _ => app.edit_pose(|now| (now.roll, now.pitch, now.yaw) = (pose.roll, pose.pitch, pose.yaw)),
                }
            }
            ui.set_cursor_icon(CursorIcon::Grabbing);
        } else {
            app.gizmo.drag = None;
            app.commit_pose();
        }
        return;
    }
    app.gizmo.hover = r.hover_pos().filter(|_| handles && !r.dragged()).and_then(|p| Gizmo::pick(&view, app.pose.position, p));
    if app.gizmo.hover.is_some() {
        ui.set_cursor_icon(CursorIcon::Grab);
    }
    let pressed_at = ui.input(|i| i.pointer.press_origin());
    if r.drag_started_by(PointerButton::Primary)
        && handles
        && let Some(p) = pressed_at
        && let Some(h) = Gizmo::pick(&view, app.pose.position, p)
    {
        let pose = app.pose;
        app.gizmo.begin(&view, &pose, h, p);
        return;
    }

    // caméra
    let delta = r.drag_delta();
    if r.dragged() && delta != egui::Vec2::ZERO {
        app.glide = None;
        let d = Vec2::new(delta.x, delta.y);
        let pan = shift || r.dragged_by(PointerButton::Secondary) || r.dragged_by(PointerButton::Middle);
        if pan {
            app.camera.pan(d, r.rect.height());
        } else {
            app.camera.orbit(d);
        }
    }
    if let Some(p) = r.hover_pos() {
        let (scroll, pinch) = ui.input(|i| (i.smooth_scroll_delta().y, i.zoom_delta()));
        let factor = (scroll * 0.0035).exp() * pinch;
        if (factor - 1.0).abs() > 1e-4 {
            app.glide = None;
            let toward = hit(app, p).map(|h| app.pose.to_world(h.0).as_vec3());
            app.camera.zoom(factor, toward);
            app.interacting = true;
        }
    }
    if r.double_clicked() {
        app.frame_object(true);
    }

    // zones et forces
    if app.tool != Tool::None && r.hovered() {
        ui.set_cursor_icon(CursorIcon::Crosshair);
        if r.clicked()
            && let Some(p) = r.interact_pointer_pos()
            && let Some((at, normal)) = hit(app, p)
        {
            let size = app.size();
            match app.tool {
                Tool::PlaceZone => app.structure.zones.push(Zone { at, radius: round_radius(0.04 * size) }),
                _ => app.structure.forces.push(AddedForce { at, normal, direction: Direction::Down, newtons: 10.0 }),
            }
            app.tool = Tool::None;
        }
    }
}

/// Rayon initial arrondi au demi-millimètre ou au demi-centimètre.
fn round_radius(r: f64) -> f64 {
    let step = if r > 0.05 { 5e-3 } else { 5e-4 };
    ((r / step).round() * step).max(0.2 * r)
}

/// Plateforme vide : où déposer, et des modèles pour essayer.
fn empty(app: &mut App, ui: &mut Ui, rect: Rect) {
    let width = (rect.width() - 48.0).min(560.0);
    egui::Area::new(egui::Id::unique("empty"))
        .order(egui::Order::Middle)
        .pivot(Align2::CENTER_CENTER)
        .fixed_pos(rect.center() - vec2(0.0, 0.06 * rect.height()))
        .show(ui.ctx(), |ui| {
            ui.set_width(width);
            ui.vertical_centered(|ui| {
                if let Some(j) = &app.loading {
                    ui.label(egui::RichText::new("Ouverture…").font(theme::light(28.0)));
                    ui.add_space(8.0);
                    w::progress_bar(ui, j.progress.fraction(), 240.0);
                    return;
                }
                ui.label(egui::RichText::new("Dépose ton fichier STL ici").font(theme::light(30.0)));
                ui.add_space(4.0);
                ui.label(w::weak("Le programme souffle de l’air dessus et montre les efforts et les contraintes."));
                ui.add_space(14.0);
                if w::primary(ui, "Choisir un fichier…", 200.0, true).clicked() {
                    app.pick_file();
                }
                ui.add_space(26.0);
                ui.label("Ou essaie avec un modèle");
                ui.add_space(4.0);
                // rangées centrées : quatre puis trois
                for part in [&Sample::ALL[..4], &Sample::ALL[4..]] {
                    let (cell, gap) = (118.0f32.min((width - 24.0) / 4.0), 8.0);
                    let total = cell * part.len() as f32 + gap * (part.len() - 1) as f32;
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = gap;
                        ui.add_space((ui.available_width() - total) * 0.5);
                        for s in part {
                            if w::wide(ui, s.label(), cell, true).on_hover_text(f::typo(s.description())).clicked() {
                                app.load_sample(*s);
                            }
                        }
                    });
                }
            });
        });
}
