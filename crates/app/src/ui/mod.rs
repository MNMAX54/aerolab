//! Interface : disposition générale. Chaque panneau a son fichier.

mod air;
mod bar;
mod bench;
mod charts;
mod object;
mod polar;
pub mod results;
pub mod structure;
pub mod theme;
mod toolbar;
mod viewport;
pub mod widgets;

use crate::app::{App, Tab};
use crate::engine::Origin;
use crate::format as f;
use crate::jobs::Job;
use egui::{
    Align2, CentralPanel, Color32, CornerRadius, Frame, Key, KeyboardShortcut, Margin, Modifiers, Panel, ScrollArea, Stroke, Ui,
    vec2,
};

pub const SIDE: f32 = 300.0;
const PAD: i8 = 16;

pub fn show(app: &mut App, ui: &mut Ui) {
    shortcuts(app, ui);
    dropped_files(app, ui);
    let line = Stroke::new(1.0, theme::LINE);
    ui.visuals_mut().widgets.noninteractive.bg_stroke = line;
    let side = Frame::new().fill(theme::PANEL);
    let pane = Frame::new().fill(theme::PANEL).inner_margin(Margin::symmetric(PAD, 0));

    Panel::bottom("bar").exact_size(56.0).resizable(false).frame(pane).show(ui, |ui| bar::show(app, ui));
    Panel::left("steps").exact_size(SIDE).resizable(false).frame(side).show(ui, |ui| {
        column(ui, "steps", |ui| {
            object::show(app, ui);
            air::show(app, ui);
            structure::show(app, ui);
        });
    });
    Panel::right("results").exact_size(SIDE).resizable(false).frame(side).show(ui, |ui| {
        Frame::new().inner_margin(Margin { left: PAD, right: PAD, top: 10, bottom: 4 }).show(ui, |ui| {
            let tabs = [
                (Tab::Air, "Air", ""),
                (Tab::Structure, "Structure", ""),
                (Tab::Polar, "Polaire", "Essais à plusieurs incidences"),
                (Tab::Bench, "Pièce", "Banc d’essai : appui, poussée, torsion, soleil, bascule, impression"),
            ];
            let width = ui.available_width();
            widgets::segmented(ui, &mut app.tab, &tabs, width);
        });
        let tab = app.tab;
        column(ui, ("results", tab as u8), |ui| match tab {
            Tab::Air => results::show(app, ui),
            Tab::Structure => structure::results(app, ui),
            Tab::Polar => polar::show(app, ui),
            Tab::Bench => bench::show(app, ui),
        });
    });
    CentralPanel::default().frame(Frame::new()).show(ui, |ui| viewport::show(app, ui));
    overlays(app, ui);
}

/// Colonne défilante avec les mêmes marges partout.
fn column(ui: &mut Ui, id: impl std::hash::Hash + std::fmt::Debug, body: impl FnOnce(&mut Ui)) {
    ScrollArea::vertical().id_salt(id).auto_shrink([false, false]).show(ui, |ui| {
        Frame::new().inner_margin(Margin { left: PAD, right: PAD, top: 4, bottom: 16 }).show(ui, |ui| {
            ui.set_width(SIDE - 2.0 * f32::from(PAD));
            body(ui);
        });
    });
}

fn shortcuts(app: &mut App, ui: &Ui) {
    let undo = KeyboardShortcut::new(Modifiers::COMMAND, Key::Z);
    let redo = KeyboardShortcut::new(Modifiers::COMMAND | Modifiers::SHIFT, Key::Z);
    let open = KeyboardShortcut::new(Modifiers::COMMAND, Key::O);
    if ui.ctx().egui_wants_keyboard_input() {
        return;
    }
    // le raccourci le plus précis d'abord : Maj+Cmd+Z contient Cmd+Z
    if ui.input_mut(|i| i.consume_shortcut(&redo)) {
        app.redo();
    } else if ui.input_mut(|i| i.consume_shortcut(&undo)) {
        app.undo();
    }
    if ui.input_mut(|i| i.consume_shortcut(&open)) {
        app.pick_file();
    }
    if ui.input(|i| i.key_pressed(Key::Escape)) {
        app.tool = crate::app::Tool::None;
    }
}

fn dropped_files(app: &mut App, ui: &Ui) {
    let mut dropped: Vec<_> = ui.input(|i| i.raw.dropped_files.iter().map(|d| d.path().to_path_buf()).collect());
    match dropped.len() {
        0 => {}
        1 => app.load(Origin::File(dropped.remove(0))),
        _ => app.load(Origin::Parts(dropped)),
    }
}

/// Voile de dépôt et messages.
fn overlays(app: &mut App, ui: &Ui) {
    let ctx = ui.ctx();
    let screen = ctx.content_rect();
    if ctx.input(|i| !i.raw.hovered_files.is_empty()) {
        let p = ctx.layer_painter(egui::LayerId::new(egui::Order::Foreground, egui::Id::unique("drop")));
        p.rect_filled(screen, 0.0, Color32::from_black_alpha(170));
        p.rect_stroke(screen.shrink(14.0), 10.0, Stroke::new(2.0, theme::ACCENT), egui::StrokeKind::Inside);
        p.text(
            screen.center(),
            Align2::CENTER_CENTER,
            "Lâche le fichier pour le poser sur la plateforme",
            theme::light(26.0),
            theme::TEXT,
        );
    }
    let mut close = false;
    if let Some(toast) = &app.toast {
        let at = app.viewport.center_bottom() - vec2(0.0, 62.0);
        let edge = if toast.error { theme::ERROR } else { theme::LINE };
        egui::Area::new(egui::Id::unique("toast"))
            .order(egui::Order::Foreground)
            .pivot(Align2::CENTER_BOTTOM)
            .fixed_pos(at)
            .show(ctx, |ui| {
                Frame::new()
                    .fill(Color32::from_rgb(0x1E, 0x21, 0x25))
                    .stroke(Stroke::new(1.0, edge))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::symmetric(14, 10))
                    .show(ui, |ui| {
                        ui.set_max_width((app.viewport.width() - 80.0).clamp(200.0, 460.0));
                        ui.horizontal(|ui| {
                            let room = ui.max_rect().width() - if toast.open.is_some() { 150.0 } else { 76.0 };
                            let text = ui.painter().layout(f::typo(&toast.text), theme::body(13.0), theme::TEXT, room);
                            let (rect, r) = ui.allocate_exact_size(text.size(), egui::Sense::hover());
                            r.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Label, true, &toast.text));
                            ui.painter().galley(rect.min, text, theme::TEXT);
                            if let Some(path) = &toast.open
                                && ui.button("Ouvrir").clicked()
                            {
                                ctx.open_url(egui::OpenUrl::new_tab(export_url(path)));
                            }
                            close = ui.button("Fermer").clicked();
                        });
                    });
            });
    }
    if close {
        app.toast = None;
    }
}

fn export_url(path: &std::path::Path) -> String {
    let encoded: String = path
        .to_string_lossy()
        .bytes()
        .map(|b| match b {
            b'a'..=b'z' | b'A'..=b'Z' | b'0'..=b'9' | b'/' | b'-' | b'_' | b'.' | b'~' | b':' => char::from(b).to_string(),
            _ => format!("%{b:02X}"),
        })
        .collect();
    format!("file://{encoded}")
}

/// Avancement d'une tâche de fond, avec annulation. Renvoie vrai si l'utilisateur annule.
pub(crate) fn job_progress<T: Send + 'static>(ui: &mut Ui, job: &Job<T>) -> bool {
    let stage = job.progress.current_stage();
    ui.add(egui::Label::new(widgets::weak(f::typo(if stage.is_empty() { "Préparation" } else { &stage }))).truncate());
    let width = ui.available_width();
    widgets::progress_bar(ui, job.progress.fraction(), width);
    ui.add_space(2.0);
    ui.button("Annuler").clicked()
}
