//! Étape 2 : le vent.

use super::theme;
use super::widgets::{self as w, Number, number, row};
use crate::app::App;
use crate::engine::{AreaMode, ground_label};
use crate::format as f;
use aero_cfd::{BoundaryLayer, Ground, Quality};
use egui::Ui;

pub fn show(app: &mut App, ui: &mut Ui) {
    let summary = if app.open[1] {
        String::new()
    } else {
        format!("{}, {}", f::unit(f::trimmed(app.air.speed, 1), "m/s"), ground_label(app.air.ground))
    };
    let mut open = app.open[1];
    w::step(ui, 2, "Air", &summary, &mut open, |ui| body(app, ui));
    app.open[1] = open;
}

fn body(app: &mut App, ui: &mut Ui) {
    let max = if app.air.water { 30.0 } else { 340.0 };
    let mut kmh = app.air.speed * 3.6;
    row(ui, "Vitesse", "Vitesse du vent, ou de l’objet dans l’air immobile : c’est la même chose.", |ui| {
        let spec = |unit| Number {
            unit,
            decimals: 1,
            range: 0.1..=max * if unit == "m/s" { 1.0 } else { 3.6 },
            speed: 0.2,
            width: 72.0,
        };
        if number(ui, &mut kmh, spec("km/h")).changed() {
            app.air.speed = kmh / 3.6;
        }
        number(ui, &mut app.air.speed, spec("m/s"));
    });
    w::slider(ui, &mut app.air.speed, 1.0..=max.min(120.0), true, "Vitesse du vent");

    let options = [(false, "Air", ""), (true, "Eau", "Eau douce à 20 °C : pour une coque, un sous-marin, un poisson")];
    if row(ui, "Fluide", "", |ui| w::segmented(ui, &mut app.air.water, &options, 158.0)) {
        app.air.speed = app.air.speed.min(if app.air.water { 30.0 } else { 340.0 });
    }
    if !app.air.water {
        let hover = "Plus on monte, plus l’air est fin : les efforts diminuent.";
        row(ui, "Altitude", hover, |ui| {
            number(
                ui,
                &mut app.air.altitude,
                Number { unit: "m", decimals: 0, range: 0.0..=20_000.0, speed: 20.0, ..Default::default() },
            )
        });
    }
    let mut ground = app.air.ground;
    let options = [
        (Ground::None, "Aucun", "Vol libre : la plateforme ne gêne pas l’air"),
        (Ground::Fixed, "Fixe", "Posé sur un sol immobile : maquette, bâtiment"),
        (Ground::Moving, "Route", "Le sol défile avec le vent, comme sous une voiture qui roule"),
    ];
    if row(ui, "Sol", "", |ui| w::segmented(ui, &mut ground, &options, 158.0)) {
        app.set_ground(ground);
    }
    row(
        ui,
        "Couche limite",
        "L’air colle à la surface en une couche très mince, la couche limite. Lisse (laminaire) ou agitée (turbulente), elle change la traînée des formes rondes. Auto choisit d’après la taille et la vitesse.",
        |ui| {
            let options = [
                (BoundaryLayer::Auto, "Auto", ""),
                (BoundaryLayer::Laminar, "Lisse", "Laminaire : petite taille ou faible vitesse"),
                (BoundaryLayer::Turbulent, "Agitée", "Turbulente : grande taille, vitesse élevée ou surface rugueuse"),
            ];
            w::segmented(ui, &mut app.air.boundary_layer, &options, 158.0);
        },
    );

    w::rule(ui);
    w::heading(ui, "Précision");
    let options = Quality::ALL.map(|q| (q, q.label(), ""));
    let width = ui.available_width();
    w::segmented(ui, &mut app.air.quality, &options, width);
    let mlups = app.mlups;
    if let Some(plan) = app.plan() {
        let text = format!(
            "{} de cellules de {} au plus près, {} de mémoire. Durée estimée{}: {}.",
            f::count(plan.cells as f64),
            f::length(plan.finest_cell()),
            f::bytes(plan.memory_bytes as f64),
            f::NNBSP,
            f::duration(plan.estimated_seconds(mlups))
        );
        let heavy = plan.memory_bytes > 5_000_000_000;
        w::note(ui, text);
        if heavy {
            w::notice(
                ui,
                theme::WARN,
                "Beaucoup de mémoire : ferme les autres applications, ou choisis une précision plus basse.",
            );
        }
    }
    ui.checkbox(&mut app.live, "Mode direct").on_hover_text("Relance un aperçu tout seul dès que tu as fini de bouger l’objet.");

    w::rule(ui);
    let hover = "Surface qui sert à calculer Cx et Cz. On prend la vue de dessus pour une aile ou un avion, la vue de face pour le reste et pour tout ce qui est posé au sol.";
    row(ui, "Surface de référence", hover, |ui| {
        let options = [
            (AreaMode::Auto, "Automatique"),
            (AreaMode::Frontal, "Vue de face"),
            (AreaMode::Planform, "Vue de dessus"),
            (AreaMode::Custom, "Valeur choisie"),
        ];
        let current = options.iter().find(|o| o.0 == app.area_mode).map_or("", |o| o.1);
        egui::ComboBox::from_id_salt("surface").selected_text(current).width(118.0).show_ui(ui, |ui| {
            for (mode, label) in options {
                ui.selectable_value(&mut app.area_mode, mode, label);
            }
        });
    });
    if app.area_mode == AreaMode::Custom {
        row(ui, "Valeur", "", |ui| {
            let spec = Number { unit: "m²", decimals: 5, range: 1e-8..=1e6, speed: app.custom_area * 0.01, width: 96.0 };
            number(ui, &mut app.custom_area, spec)
        });
    } else if let Some((area, label)) = app.reference_area() {
        w::value_row(ui, "", &format!("{} ({label})", f::unit(f::sig(area, 3), "m²")), "");
    }
}
