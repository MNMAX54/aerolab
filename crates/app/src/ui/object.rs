//! Étape 1 : l'objet, sa taille, sa position.

use super::theme;
use super::widgets::{self as w, Number, number, row};
use crate::app::App;
use crate::engine::Origin;
use crate::format as f;
use crate::placement::{Axis, LengthUnit, Pose};
use egui::{Button, RichText, Ui, vec2};

pub fn show(app: &mut App, ui: &mut Ui) {
    let summary = match &app.model {
        Some(_) if !app.open[0] => f::length(app.size()),
        _ => String::new(),
    };
    let mut open = app.open[0];
    w::step(ui, 1, "Objet", &summary, &mut open, |ui| body(app, ui));
    app.open[0] = open;
}

fn body(app: &mut App, ui: &mut Ui) {
    if app.loading.is_some() {
        let cancel = app.loading.as_ref().is_some_and(|j| super::job_progress(ui, j));
        if cancel {
            app.loading = None;
        }
        return;
    }
    let Some(model) = app.model.clone() else {
        w::note(ui, "Dépose un fichier STL ou OBJ n’importe où dans la fenêtre, ou choisis un modèle d’essai au centre.");
        return;
    };
    ui.horizontal(|ui| {
        let room = ui.available_width() - 74.0;
        ui.allocate_ui(vec2(room, 24.0), |ui| {
            ui.set_width(room);
            ui.centered_and_justified(|ui| {
                ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    ui.add(egui::Label::new(RichText::new(&model.name).font(theme::medium(13.0))).truncate())
                });
            });
        });
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui.button("Changer").on_hover_text("Ouvrir un autre fichier, ou choisir un modèle d’essai").clicked() {
                egui::Popup::toggle_id(ui.ctx(), egui::Id::unique("changer"));
            }
        });
    });
    change_menu(app, ui);

    // taille
    let size = model.size.as_dvec3() * app.pose.scale;
    w::value_row(ui, "Dimensions", &f::size3(size.to_array()), "Longueur, largeur et hauteur de l’objet, avant inclinaison");
    let mut unit = LengthUnit::from_scale(app.pose.scale);
    if !matches!(model.origin, Origin::Sample(_)) {
        let options = LengthUnit::ALL.map(|u| (Some(u), u.label(), ""));
        let changed = row(
            ui,
            "Unité du fichier",
            "Un fichier STL ne dit pas son unité. Vérifie que les dimensions sont les bonnes.",
            |ui| w::segmented(ui, &mut unit, &options, 158.0),
        );
        if let (true, Some(u)) = (changed, unit) {
            app.edit_pose(|p| p.scale = u.metres());
            app.commit_pose();
        }
    }
    let longest = app.size();
    let (k, label) = f::metric(longest);
    let mut shown = longest * k;
    let r =
        row(ui, "Longueur voulue", "Plus grande dimension réelle : l’objet est agrandi ou réduit pour l’atteindre.", |ui| {
            let spec = Number {
                unit: label,
                decimals: if k == 1.0 { 3 } else { usize::from(shown < 1000.0) },
                range: 1e-3..=1e5,
                speed: shown * 0.005,
                ..Default::default()
            };
            number(ui, &mut shown, spec)
        });
    if r.changed() && shown > 0.0 {
        let scale = shown / k / model.longest();
        app.edit_pose(|p| p.scale = scale);
    }
    settle(app, &r);
    for warning in &model.warnings {
        w::notice(ui, theme::WARN, warning);
    }

    w::rule(ui);
    angle(app, ui, "Incidence", "Nez vers le haut si positif. C’est l’angle entre l’objet et le vent.", |p| &mut p.pitch);
    angle(app, ui, "Dérapage", "Rotation autour de la verticale. Positif : le nez part vers sa gauche.", |p| &mut p.yaw);
    angle(app, ui, "Roulis", "Inclinaison sur le côté. Positif : le côté droit monte.", |p| &mut p.roll);

    let size = app.size();
    let (k, label) = f::metric(size);
    let decimals = if k == 1.0 { 3 } else { 1 };
    let spec = || Number { unit: label, decimals, speed: 0.004 * size * k, ..Default::default() };
    let mut height = app.height() * k;
    if height.abs() < 1e-4 * size * k {
        height = 0.0;
    }
    let hover = "Distance entre la plateforme et le point le plus bas de l’objet.";
    let r = row(ui, "Hauteur", hover, |ui| number(ui, &mut height, Number { range: 0.0..=1e6, ..spec() }));
    if r.changed() {
        app.set_height(height / k);
    }
    settle(app, &r);
    let (mut x, mut y) = (app.pose.position.x * k, app.pose.position.y * k);
    let (rx, ry) = row(ui, "Position X, Y", "X : dans le sens du vent. Y : sur le côté.", |ui| {
        let ry = number(ui, &mut y, spec());
        (number(ui, &mut x, spec()), ry)
    });
    if rx.changed() || ry.changed() {
        app.pose.position.x = x / k;
        app.pose.position.y = y / k;
    }
    settle(app, &rx.union(ry));

    let mut cg = crate::engine::cg_from_nose(&model, &app.pose, &app.air) * k;
    let hover = "Distance au nez. Sert au moment de tangage et à la stabilité. Au départ : milieu du volume, comme si la matière était pleine et homogène.";
    let spec = Number {
        unit: label,
        decimals: usize::from(k == 1.0) * 3,
        range: -1e5..=1e5,
        speed: longest * k * 0.002,
        ..Default::default()
    };
    if row(ui, "Centre de gravité", hover, |ui| number(ui, &mut cg, spec)).changed() {
        app.air.cg = Some(cg / k);
    }
    ui.add_space(4.0);
    let half = (ui.available_width() - 8.0) * 0.5;
    ui.horizontal(|ui| {
        if w::wide(ui, "Poser", half, true).on_hover_text("Pose l’objet sur la plateforme").clicked() {
            app.set_height(0.0);
            app.commit_pose();
        }
        if w::wide(ui, "Centrer", half, true).on_hover_text("Ramène l’objet au centre de la plateforme").clicked() {
            app.pose.position.x = 0.0;
            app.pose.position.y = 0.0;
            app.commit_pose();
        }
    });
    row(ui, "Quart de tour", "Le nez doit pointer face au vent. Un fichier STL arrive souvent couché ou à l’envers.", |ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        for axis in Axis::ALL.into_iter().rev() {
            let hover = match axis {
                Axis::X => "Bascule sur le côté",
                Axis::Y => "Bascule d’avant en arrière",
                Axis::Z => "Tourne à plat, comme une boussole",
            };
            let text = RichText::new(axis.label()).font(theme::medium(12.5)).color(theme::AXES[axis as usize]);
            if ui.add(Button::new(text).min_size(vec2(49.0, 24.0))).on_hover_text(hover).clicked() {
                app.edit_pose(|p| p.quarter_turn(axis));
                app.commit_pose();
            }
        }
    });
    ui.horizontal(|ui| {
        let can = (app.history.can_undo(), app.history.can_redo());
        if w::wide(ui, "Annuler", half, can.0).on_hover_text("Cmd+Z").clicked() {
            app.undo();
        }
        if w::wide(ui, "Rétablir", half, can.1).on_hover_text("Maj+Cmd+Z").clicked() {
            app.redo();
        }
    });
}

fn angle(app: &mut App, ui: &mut Ui, label: &str, hover: &str, field: impl Fn(&mut Pose) -> &mut f64) {
    let mut value = *field(&mut app.pose);
    let spec = Number { unit: "°", decimals: 1, range: -180.0..=180.0, speed: 0.25, ..Default::default() };
    let r = row(ui, label, hover, |ui| number(ui, &mut value, spec));
    if r.changed() {
        app.edit_pose(|p| *field(p) = value);
    }
    settle(app, &r);
}

/// Fin d'un geste ou d'une saisie : une seule étape d'annulation.
fn settle(app: &mut App, r: &egui::Response) {
    if r.drag_stopped() || r.lost_focus() || (r.changed() && !r.dragged() && !r.has_focus()) {
        app.commit_pose();
    }
}

fn change_menu(app: &mut App, ui: &Ui) {
    let id = egui::Id::unique("changer");
    let anchor = egui::Rect::from_min_size(ui.min_rect().right_top() + vec2(-190.0, 30.0), vec2(190.0, 0.0));
    egui::Popup::new(id, ui.ctx().clone(), anchor, ui.layer_id()).open_memory(None).show(|ui| {
        ui.set_width(190.0);
        if ui.add(Button::new("Choisir un fichier…").min_size(vec2(190.0, 26.0))).clicked() {
            app.pick_file();
        }
        ui.add_space(4.0);
        ui.label(w::small("Modèles d’essai"));
        for s in aero_geom::samples::Sample::ALL {
            let b = Button::new(s.label()).frame_when_inactive(false).min_size(vec2(190.0, 22.0));
            if ui.add(b).on_hover_text(f::typo(s.description())).clicked() {
                app.load_sample(s);
            }
        }
    });
}
