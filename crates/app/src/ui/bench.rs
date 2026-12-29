//! Banc d'essai d'une pièce : appuyer, pousser, tordre, chauffer, basculer, et voir où ça casse.

use super::widgets::{self as w, Number, number, row};
use crate::app::App;
use crate::diagnostic::Level;
use crate::format as f;
use egui::{Color32, Ui};

pub fn show(app: &mut App, ui: &mut Ui) {
    ui.add_space(6.0);
    w::note(
        ui,
        "Pose la pièce sur la plateforme, appuie dessus, la pousse, la tord, la chauffe au soleil, et dit où elle casse. Matière et remplissage : étape 3.",
    );
    ui.add_space(4.0);
    let running = app.benching.is_some();
    ui.add_enabled_ui(!running, |ui| {
        let s = &mut app.bench_settings;
        let spec = Number { unit: "N", decimals: 0, range: 0.1..=1e6, speed: 1.0, ..Default::default() };
        row(ui, "Effort", "Force appliquée en haut de la pièce. 10 N, c’est le poids de 1 kg.", |ui| {
            number(ui, &mut s.force, spec)
        });
        row(ui, "Couches empilées selon", "Sens d’impression : une pièce imprimée casse surtout entre ses couches.", |ui| {
            w::segmented(ui, &mut s.layers, &[(0, "X", ""), (1, "Y", ""), (2, "Z", "")], 110.0)
        });
        row(ui, "Couleur", "Une pièce sombre chauffe bien plus au soleil.", |ui| {
            let options = [(Some(false), "Claire", ""), (None, "Moyenne", ""), (Some(true), "Sombre", "")];
            w::segmented(ui, &mut s.dark, &options, 170.0)
        });
    });
    if let Some(job) = &app.benching {
        if super::job_progress(ui, job) {
            app.benching = None;
        }
    } else {
        let (width, ready) = (ui.available_width(), app.model.is_some());
        if w::wide(ui, "Tester la pièce", width, ready).clicked() {
            app.start_bench();
        }
    }
    let Some(bench) = app.bench.clone() else { return };
    if app.bench_stale() {
        w::notice(ui, super::theme::WARN, "Ces essais datent d’avant tes derniers changements. Relance « Tester la pièce ».");
    }
    w::rule(ui);
    for x in &bench.diagnosis.findings {
        let color = match x.level {
            Level::Fault => Color32::from_rgb(226, 104, 88),
            Level::Watch => Color32::from_rgb(222, 170, 92),
            Level::Good => Color32::from_rgb(112, 188, 138),
        };
        w::notice(ui, color, &f::typo(&x.text));
        if let Some(idea) = &x.idea {
            w::note(ui, f::typo(idea));
        }
    }
    w::rule(ui);
    w::heading(ui, "Où ça casse");
    w::note(ui, "Clique sur un essai pour le voir en 3D : plus c’est chaud, plus c’est près de casser.");
    for (i, t) in bench.trials.iter().enumerate() {
        let text = format!("{} : {}", t.name, t.limit());
        if ui.selectable_label(app.bench_shown == i, f::typo(&text)).on_hover_text(f::typo(&t.place)).clicked() {
            app.bench_shown = i;
        }
    }
    for (title, rows) in &bench.sections {
        w::rule(ui);
        w::heading(ui, title);
        for (label, value) in rows {
            ui.label(w::weak(f::typo(label)));
            w::note(ui, f::typo(value));
        }
    }
}
