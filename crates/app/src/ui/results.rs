//! Résultats aérodynamiques.

use super::charts::{self, Chart};
use super::{theme, widgets as w};
use crate::app::{App, Export};
use crate::engine::{AeroResult, GRAVITY};
use crate::format as f;
use aero_cfd::SimState;
use egui::{Ui, vec2};

pub fn show(app: &mut App, ui: &mut Ui) {
    ui.add_space(6.0);
    let Some(snap) = app.snapshot.clone() else {
        let text = if app.model.is_some() {
            "Lance la soufflerie : la traînée, la portance et les autres efforts s’afficheront ici, et se préciseront au fil du calcul."
        } else {
            "Les résultats s’afficheront ici."
        };
        w::note(ui, text);
        return;
    };
    if let SimState::Failed(message) = &snap.state {
        w::notice(ui, theme::ERROR, message);
        return;
    }
    if app.run_stale() {
        w::notice(
            ui,
            theme::WARN,
            "Ces résultats datent d'avant tes derniers changements. Relance la soufflerie pour les mettre à jour.",
        );
        ui.add_space(6.0);
    }
    let result = app.aero();
    match &result {
        Some(r) => numbers(app, ui, r),
        None => {
            w::note(ui, "Le vent s’établit autour de l’objet. Les efforts moyens arrivent dès que l’écoulement est installé.");
        }
    }
    w::rule(ui);
    curves(app, ui, result.as_ref());

    if !snap.warnings.is_empty() {
        w::rule(ui);
        w::heading(ui, "À savoir");
        for warning in &snap.warnings {
            w::notice(ui, theme::WARN, warning);
            ui.add_space(2.0);
        }
    }
    if result.is_some() {
        w::rule(ui);
        exports(app, ui);
    }
}

fn numbers(app: &App, ui: &mut Ui, r: &AeroResult) {
    // une même unité pour toutes les forces, sinon elles ne se comparent pas
    let (_, unit, k) = f::prefixed(r.force.length(), "N");
    let decimals = f::decimals_for(r.force.length() * k, 3);
    let kgf = |v: f64| {
        let kg = v / GRAVITY;
        if kg.abs() < 1.0 { f::unit(f::sig(kg * 1e3, 3), "g") } else { f::unit(f::sig(kg, 3), "kg") }
    };
    let color = if app.run_stale() || !r.settled { theme::WEAK } else { theme::TEXT };
    let ci = |v: f64| format!("±{}{}", f::NNBSP, f::margin(v * k, decimals));
    let half = (ui.available_width() - 8.0) * 0.5;
    ui.horizontal_top(|ui| {
        for (label, v, err, hover) in [
            ("Traînée", r.force.x, r.force_ci.x, "Force qui freine l’objet, dans le sens du vent."),
            ("Portance", r.force.z, r.force_ci.z, "Force vers le haut. Négative : l’air plaque l’objet vers le bas."),
        ] {
            ui.allocate_ui(vec2(half, 66.0), |ui| {
                ui.set_width(half);
                let tip = format!(
                    "{hover}\nC’est le poids de {} sur la balance.\n± : incertitude statistique à 95 %, sans l’erreur du modèle.",
                    kgf(v.abs())
                );
                w::hero(ui, label, &f::num(v * k, decimals), &unit, &ci(err), color, &f::typo(&tip));
            });
        }
    });
    if !r.settled {
        w::note(ui, "Valeurs provisoires : la moyenne se précise.".replace(" :", "\u{202F}:"));
    }
    if r.settled && app.run.as_ref().is_some_and(|run| run.info.air.quality == aero_cfd::Quality::Preview) {
        w::note(
            ui,
            "Aperçu : l’ordre de grandeur est bon. Passe en Normal ou Fin pour des valeurs plus justes."
                .replace(" :", "\u{202F}:"),
        );
    }
    ui.add_space(4.0);
    let c = &r.coefficients;
    w::value_row(
        ui,
        "Force latérale",
        &format!("{}  {}", f::unit(f::num(r.force.y * k, decimals), &unit), ci(r.force_ci.y)),
        "Force vers le côté droit de l’objet. Proche de zéro s’il est symétrique et face au vent.",
    );
    let glide = r.glide.map_or("–".into(), |g| f::sig(g, 3));
    w::value_row(
        ui,
        "Finesse",
        &glide,
        "Portance divisée par traînée. En planant, c’est la distance parcourue pour 1 m de descente.",
    );
    w::rule(ui);
    w::value_row(
        ui,
        "Cx (traînée)",
        &coefficient(c.cx),
        "Traînée sans dimension : permet de comparer des objets de tailles différentes.",
    );
    w::value_row(ui, "Cz (portance)", &coefficient(c.cz), "Portance sans dimension.");
    w::value_row(ui, "Cy (latéral)", &coefficient(c.cy), "Force latérale sans dimension.");
    w::rule(ui);
    w::value_row(
        ui,
        "Moment de tangage",
        &f::si(r.moment.y, "N·m"),
        "Tendance à lever le nez (positif) ou à le baisser (négatif), autour du centre de gravité supposé en matière homogène.",
    );
    let cp = r.center_of_pressure.map_or("–".into(), |d| format!("{} du nez", f::length(d)));
    w::value_row(
        ui,
        "Centre de poussée",
        &cp,
        "Point où la force de l’air s’applique, mesuré depuis l’avant de l’objet. Sans portance nette, il n’a pas de sens.",
    );
    w::value_row(ui, "Pression dynamique", &f::si(r.dynamic_pressure, "Pa"), "Pression du vent arrêté net : ½ρV².");
    w::value_row(
        ui,
        "Reynolds",
        &reynolds(r.reynolds),
        "Compare la vitesse à la viscosité de l’air. Deux objets de même forme et de même Reynolds se comportent pareil.",
    );
    w::value_row(
        ui,
        "Mach",
        &f::num(r.mach, if r.mach < 0.1 { 3 } else { 2 }),
        "Vitesse rapportée à celle du son. La simulation est fiable en dessous de 0,3.",
    );
    let label = app.reference_area().map_or("", |a| a.1);
    w::value_row(ui, "Surface de référence", &f::unit(f::sig(r.reference.area, 3), "m²"), label);
}

pub fn coefficient(v: f64) -> String {
    f::num(v, if v.abs() < 0.0995 && v.abs() >= 5e-4 { 4 } else { 3 })
}

pub fn reynolds(re: f64) -> String {
    if re >= 1e6 { f::unit(f::sig(re / 1e6, 3), "millions") } else { f::num(re, 0) }
}

fn curves(app: &App, ui: &mut Ui, result: Option<&AeroResult>) {
    let (Some(snap), Some(run), Some((area, _))) = (&app.snapshot, &app.run, app.reference_area()) else { return };
    let h = &snap.history;
    if h.len() < 8 {
        return;
    }
    // l'à-coup du démarrage écraserait toute la courbe
    let first = h.iter().position(|s| s.t_star > 0.8).unwrap_or(0).min(h.len() - 4);
    let qs = run.info.flow.dynamic_pressure() * area;
    let stride = ((h.len() - first) / 130).max(1);
    let end = h[h.len() - 1];
    let window = result.map(|r| (end.time - r.window * run.info.length / run.info.flow.speed, end.time));
    let c = result.map(|r| r.coefficients);
    for (id, title, axis, level, hover) in [
        ("cx", "Cx au fil du temps", 0, c.map(|c| c.cx), "Zone claire : période retenue pour la moyenne."),
        ("cz", "Cz au fil du temps", 2, c.map(|c| c.cz), "Zone claire : période retenue pour la moyenne."),
    ] {
        // moyenne par paquets : la courbe reste lisible sans effacer les oscillations lentes
        let points: Vec<[f64; 2]> = h[first..]
            .chunks(stride)
            .map(|c| [c[c.len() / 2].time, c.iter().map(|s| s.loads.force[axis]).sum::<f64>() / c.len() as f64 / qs])
            .collect();
        charts::show(
            ui,
            Chart { id, title, hover, points, markers: false, window, level, x_unit: "s", y_range: None, height: 96.0 },
        );
        ui.add_space(4.0);
    }
}

pub fn exports(app: &mut App, ui: &mut Ui) {
    let width = ui.available_width();
    if w::wide(ui, "Exporter le rapport", width, true)
        .on_hover_text("Une page à lire, imprimer ou envoyer, avec images et résultats")
        .clicked()
    {
        app.ask_export(Export::Report);
    }
    let third = (width - 16.0) / 3.0;
    ui.horizontal(|ui| {
        for (what, label, hover) in [
            (Export::Csv, "Efforts", "Tableau CSV des forces au fil du temps, pour un tableur"),
            (Export::Image, "Image", "La vue 3D actuelle, en PNG"),
            (Export::Vtk, "ParaView", "Champ d’air complet au format VTK, pour ParaView"),
        ] {
            if w::wide(ui, label, third, app.run.is_some() || what == Export::Image).on_hover_text(hover).clicked() {
                app.ask_export(what);
            }
        }
    });
}
