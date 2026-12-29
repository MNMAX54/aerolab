//! Polaire : le même objet essayé à plusieurs incidences.

use super::charts::{self, Chart};
use super::widgets::{self as w, Number, number, row};
use crate::app::{App, Export};
use crate::engine::{PolarPoint, summarize_polar};
use crate::format as f;
use aero_cfd::Quality;
use egui::Ui;

pub fn show(app: &mut App, ui: &mut Ui) {
    ui.add_space(6.0);
    w::note(
        ui,
        "Essaie l’objet à plusieurs incidences, l’une après l’autre, pour trouver son meilleur angle et le moment où il décroche.",
    );
    ui.add_space(4.0);
    let running = app.polar.job.is_some();
    ui.add_enabled_ui(!running, |ui| {
        let s = &mut app.polar.settings;
        let spec = || Number { unit: "°", decimals: 1, range: -90.0..=90.0, speed: 0.2, width: 62.0 };
        row(ui, "Incidences", "Du nez baissé (négatif) au nez levé (positif)", |ui| {
            number(ui, &mut s.to, spec());
            ui.label(w::weak("à"));
            number(ui, &mut s.from, spec());
        });
        row(ui, "Pas", "Écart entre deux essais", |ui| number(ui, &mut s.step, Number { range: 0.5..=30.0, ..spec() }));
        row(ui, "Précision", "", |ui| {
            let options = [Quality::Preview, Quality::Normal, Quality::Fine].map(|q| (q, q.label(), ""));
            w::segmented(ui, &mut s.quality, &options, 170.0)
        });
    });
    let cases = app.polar.settings.angles().len();
    if running {
        if let Some(j) = &app.polar.job
            && super::job_progress(ui, j)
        {
            app.polar.job = None;
        }
    } else {
        let width = ui.available_width();
        let ready = app.reference_area().is_some();
        if w::wide(ui, &format!("Lancer les {cases} essais"), width, ready).clicked() {
            app.start_polar();
        }
    }
    let points = app.polar_points();
    if points.is_empty() {
        return;
    }
    w::rule(ui);
    if !running {
        for s in summarize_polar(&points).sentences {
            ui.add(egui::Label::new(f::typo(&s)).wrap());
            ui.add_space(2.0);
        }
    }
    type Pick = fn(&PolarPoint) -> f64;
    let charts: [(&str, &str, &str, Pick); 4] = [
        ("p-cz", "Cz (portance)", "Monte avec l’incidence, puis chute au décrochage.", |p| p.coefficients.cz),
        ("p-cx", "Cx (traînée)", "Augmente vite quand l’air décolle de la surface.", |p| p.coefficients.cx),
        ("p-f", "Finesse", "Portance divisée par traînée : le sommet donne le meilleur plané.", |p| p.glide()),
        ("p-cm", "Cm (tangage)", "Si la courbe descend, l’objet est stable : l’air ramène le nez vers sa position.", |p| {
            p.coefficients.cm
        }),
    ];
    for (id, title, hover, pick) in charts {
        let line = points.iter().map(|p| [p.angle, pick(p)]).filter(|p| p[1].is_finite()).collect();
        charts::show(
            ui,
            Chart {
                id,
                title,
                hover,
                points: line,
                markers: true,
                window: None,
                level: None,
                x_unit: "°",
                y_range: None,
                height: 104.0,
            },
        );
        ui.add_space(4.0);
    }
    w::note(ui, app.polar.about.clone());
    let width = ui.available_width();
    if !running && w::wide(ui, "Exporter en CSV", width, true).clicked() {
        app.ask_export(Export::PolarCsv);
    }
}
