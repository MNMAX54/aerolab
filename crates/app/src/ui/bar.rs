//! Barre du bas : l'action principale, l'état du calcul en clair, le temps restant.

use super::widgets as w;
use super::{SIDE, theme};
use crate::app::App;
use crate::format as f;
use egui::{Align, Label, Layout, RichText, Ui, vec2};

pub fn show(app: &mut App, ui: &mut Ui) {
    let (line, _) = (ui.max_rect().expand2(vec2(16.0, 0.0)), ());
    ui.painter().hline(line.x_range(), line.top(), egui::Stroke::new(1.0, theme::LINE));
    ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
        let width = SIDE - 32.0;
        ui.allocate_ui_with_layout(vec2(width, 34.0), Layout::left_to_right(Align::Center), |ui| {
            ui.set_width(width);
            main_action(app, ui, width);
        });
        ui.add_space(24.0);
        status(app, ui);
    });
}

fn main_action(app: &mut App, ui: &mut Ui, width: f32) {
    let half = (width - 8.0) * 0.5;
    if app.preparing.is_some() || app.polar.job.is_some() {
        if w::wide(ui, "Annuler", width, true).clicked() {
            app.preparing = None;
            app.polar.job = None;
        }
    } else if app.run.is_none() || app.run_stale() || app.failed() {
        let label = if app.run.is_some() { "Relancer la soufflerie" } else { "Lancer la soufflerie" };
        let r = w::primary(ui, label, width, app.model.is_some());
        if r.on_disabled_hover_text("Choisis d’abord un objet").clicked() {
            app.start();
        }
    } else {
        let running = app.is_running();
        let label = match (running, app.finished) {
            (true, _) => "Pause",
            (false, true) => "Affiner",
            _ => "Reprendre",
        };
        let r = w::wide(ui, label, half, true);
        let r = if !running && app.finished { r.on_hover_text("Continue la moyenne pour réduire l’incertitude") } else { r };
        if r.clicked() {
            app.set_running(!running);
        }
        if w::wide(ui, "Recommencer", half, true).clicked() {
            app.start();
        }
    }
}

fn status(app: &App, ui: &mut Ui) {
    let warn = app.run_stale() || app.failed();
    let color = if app.failed() {
        theme::ERROR
    } else if warn {
        theme::WARN
    } else {
        theme::TEXT
    };
    let polar = app.polar.job.as_ref().map(|j| j.progress.fraction());
    let live = app.snapshot.as_ref().filter(|_| !app.run_stale() && !app.failed());
    let fraction = match (&app.preparing, polar) {
        (Some(j), _) => Some(j.progress.fraction()),
        (_, Some(p)) => Some(p),
        _ => live.filter(|_| !app.finished).map(|s| s.progress),
    };
    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
        if app.is_running()
            && let Some(s) = live
        {
            let hover = "Travail du processeur graphique : millions de cellules d’air calculées par seconde";
            ui.add(Label::new(w::weak(f::unit(f::num(f64::from(s.mlups), 0), "M cellules/s")))).on_hover_text(f::typo(hover));
            ui.add_space(16.0);
        }
        if let Some(left) = remaining(app) {
            ui.label(w::weak(format!("reste environ {}", f::duration(left))));
            ui.add_space(16.0);
        }
        ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
            let room = ui.available_width();
            let height = if fraction.is_some() { 30.0 } else { 18.0 };
            ui.allocate_ui_with_layout(vec2(room, height), Layout::top_down(Align::Min), |ui| {
                ui.add(Label::new(RichText::new(app.state_text()).font(theme::medium(13.5)).color(color)).truncate());
                if let Some(p) = fraction {
                    ui.add_space(1.0);
                    w::progress_bar(ui, p, room.min(420.0));
                }
            });
        });
    });
}

/// Temps restant estimé, s : d'après l'avancement réel et le débit mesuré.
fn remaining(app: &App) -> Option<f64> {
    let job_left = |fraction: f32, elapsed: f64| (fraction > 0.04).then(|| elapsed * f64::from((1.0 - fraction) / fraction));
    if let Some(j) = &app.polar.job {
        return job_left(j.progress.fraction(), j.started.elapsed().as_secs_f64());
    }
    let snap = app.snapshot.as_ref().filter(|_| app.is_running() && !app.finished)?;
    let run = app.run.as_ref()?;
    app.estimate(&run.info).map(|total| total * f64::from(1.0 - snap.progress))
}
