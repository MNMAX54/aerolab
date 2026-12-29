//! Barre d'affichage posée sur la vue 3D, et légende des couleurs.

use super::{theme, widgets as w};
use crate::app::App;
use crate::format as f;
use aero_render::{Colormap, Quantity, Renderer, SliceAxis, SurfaceColor};
use egui::{Align2, Color32, CornerRadius, Frame, Margin, Mesh, Pos2, Rect, Shape, Ui, pos2, vec2};

/// Dessine les commandes ; renvoie le bas de la barre, pour placer ce qui vient dessous.
pub fn show(app: &mut App, ui: &Ui, rect: Rect) -> f32 {
    let bar = egui::Area::new(egui::Id::unique("toolbar"))
        .order(egui::Order::Middle)
        .fixed_pos(rect.min + vec2(if rect.width() < 570.0 { 6.0 } else { 12.0 }, 12.0))
        .show(ui.ctx(), |ui| {
            glass().show(ui, |ui| {
                ui.set_max_width(rect.width() - 30.0);
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = vec2(if rect.width() < 570.0 { 3.0 } else { 4.0 }, 4.0);
                    // à la largeur minimale de la fenêtre, tout tient sur une ligne en resserrant
                    let narrow = rect.width() < 570.0;
                    ui.spacing_mut().button_padding.x = if narrow { 4.0 } else { 10.0 };
                    let gap = if narrow { 0.0 } else { 4.0 };
                    surface(app, ui, narrow);
                    ui.add_space(gap);
                    let flow = app.flow_visible();
                    ui.add_enabled_ui(flow, |ui| {
                        let v = &mut app.view;
                        w::toggle(ui, &mut v.smoke_on, "Fumée", "Filets de fumée portés par l’air");
                        w::toggle(ui, &mut v.lines_on, "Lignes", "Lignes de courant : le trajet suivi par l’air");
                        w::toggle(ui, &mut v.slice_on, "Coupe", "Vitesse, pression ou rotation de l’air dans un plan");
                        w::toggle(ui, &mut v.vortices_on, "Tourbillons", "Zones où l’air tourne sur lui-même");
                    });
                    let any = app.view.smoke_on || app.view.lines_on || app.view.slice_on || app.view.vortices_on;
                    ui.add_enabled_ui(flow && any, |ui| {
                        ui.menu_button(egui::RichText::new("Réglages").size(12.5), |ui| settings(app, ui));
                    });
                    ui.add_space(gap);
                    w::toggle(ui, &mut app.view.handles, "Poignées", "Flèches et anneaux pour déplacer et tourner l’objet");
                });
            });
        });
    egui::Area::new(egui::Id::unique("presets"))
        .order(egui::Order::Middle)
        .pivot(Align2::RIGHT_BOTTOM)
        .fixed_pos(rect.max - vec2(12.0, 12.0))
        .show(ui.ctx(), |ui| {
            glass().show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    use std::f32::consts::FRAC_PI_2;
                    for (label, yaw, pitch, hover) in [
                        ("Face", -FRAC_PI_2, 0.0, "Vu depuis le vent"),
                        ("Côté", 0.0, 0.0, "Le vent va de gauche à droite"),
                        ("Dessus", 0.0, FRAC_PI_2 - 1e-3, ""),
                        ("3/4", -0.6, 0.35, "Vue en perspective"),
                    ] {
                        let b = ui.add(egui::Button::new(egui::RichText::new(label).size(12.5)));
                        if (if hover.is_empty() { b } else { b.on_hover_text(hover) }).clicked() {
                            let before = app.camera;
                            app.camera.yaw = yaw;
                            app.camera.pitch = pitch;
                            app.frame_object(true);
                            let goal = app.glide.map_or(app.camera, |g| g.1);
                            app.camera = before;
                            app.move_camera(goal, true);
                        }
                    }
                    if ui
                        .add(egui::Button::new(egui::RichText::new("Cadrer").size(12.5)))
                        .on_hover_text("Recentre la vue sur l’objet (double-clic)")
                        .clicked()
                    {
                        app.frame_object(true);
                    }
                });
            });
        });
    legend(app, ui, rect);
    bar.response.rect.bottom()
}

fn glass() -> Frame {
    Frame::new().fill(theme::GLASS).corner_radius(CornerRadius::same(8)).inner_margin(Margin::same(5))
}

fn surface(app: &mut App, ui: &mut Ui, narrow: bool) {
    let (air, structure) = (app.flow_visible(), app.structure_visible());
    let options = [
        (SurfaceColor::Plain, "Matière", true),
        (SurfaceColor::Pressure, "Pression", air),
        (SurfaceColor::Stress, "Contraintes", structure),
        (SurfaceColor::Displacement, "Déplacement", structure),
        (SurfaceColor::Safety, "Sécurité", structure),
    ];
    let current = options.iter().find(|o| o.0 == app.view.surface).map_or("", |o| o.1);
    ui.scope(|ui| {
        ui.spacing_mut().button_padding.x = if narrow { 6.0 } else { 8.0 };
        let width = if narrow { 84.0 } else { 104.0 };
        let text = egui::RichText::new(current).size(12.5);
        let r = egui::ComboBox::from_id_salt("surface-color").selected_text(text).width(width).show_ui(ui, |ui| {
            for (value, label, ready) in options {
                let r = ui.add_enabled(ready, egui::Button::selectable(app.view.surface == value, label));
                let missing = if value == SurfaceColor::Pressure {
                    "Lance d’abord la soufflerie"
                } else {
                    "Calcule d’abord les contraintes"
                };
                if r.on_disabled_hover_text(missing).clicked() {
                    app.view.surface = value;
                }
            }
        });
        r.response.on_hover_text("Ce que montre la couleur de l’objet");
    });
}

fn settings(app: &mut App, ui: &mut Ui) {
    ui.set_width(270.0);
    let v = &mut app.view;
    let slide = |ui: &mut Ui, label: &str, value: &mut f32| {
        let mut x = f64::from(*value);
        w::row(ui, label, "", |ui| {
            ui.scope(|ui| {
                ui.set_width(150.0);
                w::slider(ui, &mut x, 0.0..=1.0, false, label)
            })
        });
        *value = x as f32;
    };
    if v.smoke_on {
        w::heading(ui, "Fumée");
        slide(ui, "Quantité", &mut v.smoke.density);
        slide(ui, "Opacité", &mut v.smoke.opacity);
        ui.checkbox(&mut v.smoke.color_by_speed, "Colorer selon la vitesse");
    }
    if v.lines_on {
        w::heading(ui, "Lignes de courant");
        let mut n = f64::from(v.lines.count);
        w::row(ui, "Nombre", "", |ui| {
            ui.scope(|ui| {
                ui.set_width(150.0);
                w::slider(ui, &mut n, 20.0..=600.0, false, "Nombre")
            })
        });
        v.lines.count = n as u32;
        let mut sheet = v.lines.height.is_some();
        ui.checkbox(&mut sheet, "Une seule nappe");
        let mut h = v.lines.height.unwrap_or(0.5);
        if sheet {
            slide(ui, "Hauteur", &mut h);
        }
        v.lines.height = sheet.then_some(h);
    }
    if v.slice_on {
        w::heading(ui, "Coupe");
        let axes = [(SliceAxis::Y, "De profil", ""), (SliceAxis::Z, "À plat", ""), (SliceAxis::X, "De face", "")];
        w::segmented(ui, &mut v.slice.axis, &axes, 270.0);
        let quantities = [
            (Quantity::Speed, "Vitesse", ""),
            (Quantity::Pressure, "Pression", ""),
            (Quantity::Vorticity, "Rotation", "Là où l’air tourne"),
        ];
        w::segmented(ui, &mut v.slice.quantity, &quantities, 270.0);
        slide(ui, "Position", &mut v.slice.position);
        slide(ui, "Opacité", &mut v.slice.opacity);
    }
    if v.vortices_on {
        w::heading(ui, "Tourbillons");
        slide(ui, "Seuil", &mut v.vortices.threshold);
        slide(ui, "Opacité", &mut v.vortices.opacity);
    }
}

struct Legend {
    title: &'static str,
    unit: String,
    map: Colormap,
    lo: f64,
    hi: f64,
}

fn legends(app: &App) -> Vec<Legend> {
    // l'image du banc d'essai a sa propre échelle, de zéro à la zone la plus sollicitée
    if app.bench_trial().is_some() {
        return Vec::new();
    }
    let mut out = Vec::new();
    let (lo, hi) = app.surface_range();
    let q = app.run.as_ref().map(|r| r.info.flow.dynamic_pressure()).unwrap_or(1.0);
    let scaled = |title, map, lo: f64, hi: f64, base: &str| {
        let (_, unit, k) = f::prefixed(lo.abs().max(hi.abs()), base);
        Legend { title, unit, map, lo: lo * k, hi: hi * k }
    };
    match app.view.surface {
        SurfaceColor::Pressure if app.flow_visible() => {
            out.push(scaled("Pression sur l’objet", Colormap::Pressure, f64::from(lo) * q, f64::from(hi) * q, "Pa"));
        }
        SurfaceColor::Stress if app.structure_visible() => {
            out.push(scaled("Contrainte", Colormap::Stress, f64::from(lo), f64::from(hi), "Pa"))
        }
        SurfaceColor::Displacement if app.structure_visible() => {
            let (k, unit) = if hi >= 1.0 {
                (1.0, "m")
            } else if hi >= 1e-4 {
                (1e3, "mm")
            } else {
                (1e6, "µm")
            };
            out.push(Legend {
                title: "Déplacement",
                unit: unit.into(),
                map: Colormap::Speed,
                lo: f64::from(lo) * k,
                hi: f64::from(hi) * k,
            });
        }
        SurfaceColor::Safety if app.structure_visible() => {
            out.push(Legend {
                title: "Coefficient de sécurité",
                unit: String::new(),
                map: Colormap::Safety,
                lo: f64::from(lo),
                hi: f64::from(hi),
            });
        }
        _ => {}
    }
    if let (true, Some(run)) = (app.flow_visible(), &app.run) {
        let v = &app.view;
        let speed = (v.smoke_on && v.smoke.color_by_speed) || v.lines_on || (v.slice_on && v.slice.quantity == Quantity::Speed);
        if speed {
            let k = run.info.flow.speed;
            out.push(Legend {
                title: "Vitesse de l’air",
                unit: "m/s".into(),
                map: Colormap::Speed,
                lo: f64::from(App::SPEED_RANGE.0) * k,
                hi: f64::from(App::SPEED_RANGE.1) * k,
            });
        }
        if v.slice_on && v.slice.quantity == Quantity::Vorticity {
            let (lo, hi) = Renderer::vorticity_range(&run.handle.vis());
            out.push(Legend {
                title: "Rotation de l’air",
                unit: "1/s".into(),
                map: Quantity::Vorticity.colormap(),
                lo: lo.into(),
                hi: hi.into(),
            });
        }
        if v.slice_on && v.slice.quantity == Quantity::Pressure && v.surface != SurfaceColor::Pressure {
            out.push(scaled(
                "Pression de l’air",
                Colormap::Pressure,
                f64::from(App::CP_RANGE.0) * q,
                f64::from(App::CP_RANGE.1) * q,
                "Pa",
            ));
        }
    }
    out
}

fn legend(app: &App, ui: &Ui, rect: Rect) {
    const W: f32 = 190.0;
    const H: f32 = 52.0;
    let p = ui.painter().with_clip_rect(rect);
    // fenêtre étroite : la légende passe au-dessus des boutons de vue
    let lift = if rect.width() < 540.0 { 58.0 } else { 12.0 };
    for (i, l) in legends(app).iter().enumerate() {
        let min = pos2(rect.left() + 12.0, rect.bottom() - lift - H - i as f32 * (H + 6.0));
        let frame = Rect::from_min_size(min, vec2(W + 24.0, H));
        p.rect_filled(frame, 8.0, theme::GLASS);
        let title = f::unit(l.title, &l.unit).replace(f::NNBSP, " · ");
        let title = if l.unit.is_empty() { l.title.to_string() } else { title };
        p.text(frame.min + vec2(12.0, 7.0), Align2::LEFT_TOP, title, theme::body(11.5), theme::WEAK);
        let bar = Rect::from_min_size(frame.min + vec2(12.0, 24.0), vec2(W, 7.0));
        ramp(&p, bar, l.map);
        let step = tick_step(l.lo, l.hi);
        let decimals = f::decimals_for(step, 1).min(6);
        let mut v = (l.lo / step - 1e-6).ceil() * step;
        while v <= l.hi + step * 1e-6 {
            let t = ((v - l.lo) / (l.hi - l.lo)) as f32;
            let x = bar.left() + t * W;
            p.vline(x, bar.bottom()..=bar.bottom() + 3.0, egui::Stroke::new(1.0, theme::WEAK));
            let align = if t < 0.06 {
                Align2::LEFT_TOP
            } else if t > 0.94 {
                Align2::RIGHT_TOP
            } else {
                Align2::CENTER_TOP
            };
            p.text(pos2(x, bar.bottom() + 4.0), align, f::num(v, decimals), theme::body(10.5), theme::TEXT);
            v += step;
        }
    }
}

/// Pas de graduation rond donnant trois à cinq repères.
pub fn tick_step(lo: f64, hi: f64) -> f64 {
    let raw = ((hi - lo).abs() / 4.0).max(1e-12);
    let decade = 10f64.powf(raw.log10().floor());
    [1.0, 2.0, 5.0, 10.0].into_iter().map(|m| m * decade).find(|s| *s >= raw * 0.8).unwrap_or(raw)
}

fn ramp(p: &egui::Painter, bar: Rect, map: Colormap) {
    const N: usize = 48;
    let mut mesh = Mesh::default();
    for i in 0..=N {
        let t = i as f32 / N as f32;
        let [r, g, b] = map.sample(t);
        let c = Color32::from_rgb(r, g, b);
        let x = bar.left() + t * bar.width();
        mesh.colored_vertex(Pos2::new(x, bar.top()), c);
        mesh.colored_vertex(Pos2::new(x, bar.bottom()), c);
        if i > 0 {
            let k = 2 * i as u32;
            mesh.add_triangle(k - 2, k - 1, k);
            mesh.add_triangle(k - 1, k, k + 1);
        }
    }
    p.add(Shape::mesh(mesh));
}
