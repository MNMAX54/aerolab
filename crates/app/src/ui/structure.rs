//! Étape 3 : matière, fixations, calcul des contraintes ; et ses résultats.

use super::widgets::{self as w, Number, number, row};
use super::{results, theme};
use crate::app::{App, Tool};
use crate::engine::{AddedForce, Attachment, Detail, Direction, LoadKind, SpeedLimit, Verdict};
use crate::format as f;
use aero_render::SurfaceColor;
use egui::{RichText, Ui};

pub fn show(app: &mut App, ui: &mut Ui) {
    let summary = if app.open[2] {
        String::new()
    } else {
        format!("{}, {}", short(&app.structure.material.name), app.structure.attachment_label())
    };
    let mut open = app.open[2];
    w::step(ui, 3, "Structure", &summary, &mut open, |ui| body(app, ui));
    app.open[2] = open;
}

fn short(name: &str) -> &str {
    name.split(['(', ',']).next().unwrap_or(name).trim()
}

fn body(app: &mut App, ui: &mut Ui) {
    material(app, ui);
    let s = &mut app.structure;
    row(ui, "Remplissage", "Plein : bloc de matière. Creux : une peau et un cœur allégé, comme une impression 3D.", |ui| {
        w::segmented(ui, &mut s.shell, &[(false, "Plein", ""), (true, "Creux", "")], 158.0);
    });
    if s.shell {
        let mut mm = s.thickness * 1e3;
        row(ui, "Épaisseur de peau", "", |ui| {
            if number(ui, &mut mm, Number { unit: "mm", decimals: 2, range: 0.05..=1000.0, speed: 0.02, ..Default::default() })
                .changed()
            {
                s.thickness = mm * 1e-3;
            }
        });
        let mut percent = s.infill * 100.0;
        row(ui, "Densité du cœur", "0 % : entièrement creux. 100 % : plein.", |ui| {
            if number(ui, &mut percent, Number { unit: "%", decimals: 0, range: 0.0..=100.0, speed: 0.5, ..Default::default() })
                .changed()
            {
                s.infill = percent * 0.01;
            }
        });
    }

    inserts(app, ui);

    w::rule(ui);
    w::heading(ui, "Fixation");
    let options = [
        (Attachment::Free, "Vol libre", "Rien ne tient l’objet : les efforts de l’air l’accélèrent, comme un avion en vol"),
        (Attachment::Base, "Par la base", "Le dessous de l’objet est collé"),
        (Attachment::Zones, "Zones", "Clique sur l’objet pour choisir où il est tenu"),
    ];
    let width = ui.available_width();
    if w::segmented(ui, &mut app.structure.attachment, &options, width)
        && app.structure.attachment == Attachment::Zones
        && app.structure.zones.is_empty()
    {
        app.tool = Tool::PlaceZone;
    }
    if app.structure.attachment == Attachment::Zones {
        zones(app, ui);
    }

    w::rule(ui);
    ui.checkbox(&mut app.structure.gravity, "Pesanteur").on_hover_text(
        "Compte le poids propre de l’objet. En vol libre, il tombe avec : le poids seul ne crée alors aucune contrainte.",
    );
    forces(app, ui);

    w::rule(ui);
    let options = Detail::ALL.map(|d| (d, d.label(), ""));
    row(ui, "Précision", "Taille des petits cubes de matière qui servent au calcul.", |ui| {
        w::segmented(ui, &mut app.structure.detail, &options, 158.0)
    });
    if app.model.is_some() {
        let element = app.size() / f64::from(app.structure.detail.resolution());
        w::note(ui, format!("Éléments d’environ {}. Une paroi plus mince est mal représentée.", f::length(element)));
    }
    ui.add_space(2.0);
    if let Some(j) = &app.solving {
        if super::job_progress(ui, j) {
            app.solving = None;
        }
        return;
    }
    // l'accent passe à cette action quand la soufflerie a donné son résultat
    let next = app.finished && !app.run_stale() && (app.solved.is_none() || app.struct_stale());
    let enabled = app.model.is_some();
    let clicked = if next {
        w::primary(ui, "Calculer les contraintes", width, enabled)
    } else {
        w::wide(ui, "Calculer les contraintes", width, enabled)
    }
    .clicked();
    if clicked {
        app.solve();
    }
    if enabled && !app.air_loads_ready() {
        w::note(ui, "Sans résultat de soufflerie à jour, seuls le poids et les forces ajoutées comptent.");
    }
}

/// Tubes et longerons d'une autre matière noyés dans l'objet.
fn inserts(app: &mut App, ui: &mut Ui) {
    let mut removed = None;
    for (i, r) in app.structure.inserts.iter_mut().enumerate() {
        ui.horizontal(|ui| {
            let label = ui.add(egui::Label::new(w::small(&r.name)).truncate()).on_hover_text(&r.name).id;
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button("Retirer").clicked() {
                    removed = Some(i);
                }
                let shown = short(&r.material.name).to_owned();
                let choice =
                    egui::ComboBox::from_id_salt(("insert", i)).selected_text(shown).width(104.0).truncate().show_ui(ui, |ui| {
                        for m in &app.materials {
                            if ui.selectable_label(*m == r.material, &m.name).clicked() {
                                r.material = m.clone();
                            }
                        }
                    });
                choice.response.labelled_by(label);
            });
        });
    }
    if let Some(i) = removed {
        app.structure.inserts.remove(i);
    }
    let width = ui.available_width();
    let hint = "Tube ou longeron en carbone, tige en métal : un fichier STL dans le même repère que l’objet, et qui en fait déjà partie.";
    if w::wide(ui, "Ajouter un renfort…", width, app.model.is_some()).on_hover_text(hint).clicked() {
        app.pick_insert();
    }
}

fn material(app: &mut App, ui: &mut Ui) {
    const CUSTOM: &str = "Personnalisé";
    row(ui, "Matériau", "", |ui| {
        let current = app.structure.material.name.clone();
        egui::ComboBox::from_id_salt("material").selected_text(current.clone()).width(158.0).height(320.0).truncate().show_ui(
            ui,
            |ui| {
                for m in &app.materials {
                    if ui.selectable_label(m.name == current, &m.name).clicked() {
                        app.structure.material = m.clone();
                    }
                }
                if ui.selectable_label(current.starts_with(CUSTOM), CUSTOM).clicked() && !current.starts_with(CUSTOM) {
                    // le nom d'origine reste : il porte la faiblesse entre couches et la tenue à la chaleur
                    app.structure.material.name = format!("{CUSTOM}, base {}", short(&current));
                }
            },
        );
    });
    let m = &mut app.structure.material;
    if !m.name.starts_with(CUSTOM) {
        let text = format!(
            "Rigidité {}, limite {}, densité {}",
            f::si(m.young, "Pa"),
            f::si(m.yield_strength, "Pa"),
            f::unit(f::num(m.density, 0), "kg/m³")
        );
        w::note(ui, text);
        return;
    }
    let (mut young, mut limit, mut ultimate) = (m.young * 1e-9, m.yield_strength * 1e-6, m.ultimate_strength * 1e-6);
    let spec = |unit, decimals, range, speed| Number { unit, decimals, range, speed, width: 92.0 };
    row(ui, "Rigidité", "Module d’Young : plus il est grand, moins la matière se déforme.", |ui| {
        number(ui, &mut young, spec("GPa", 3, 1e-4..=2000.0, 0.02))
    });
    row(ui, "Limite d’élasticité", "Contrainte au-delà de laquelle la matière reste déformée.", |ui| {
        number(ui, &mut limit, spec("MPa", 1, 0.01..=10_000.0, 0.5))
    });
    row(ui, "Rupture", "Contrainte qui casse la matière.", |ui| number(ui, &mut ultimate, spec("MPa", 1, 0.01..=10_000.0, 0.5)));
    row(ui, "Densité", "", |ui| number(ui, &mut m.density, spec("kg/m³", 0, 1.0..=25_000.0, 5.0)));
    row(
        ui,
        "Poisson",
        "Rétrécissement sur les côtés quand on étire : 0,3 pour les métaux, 0,35 pour les plastiques.",
        |ui| number(ui, &mut m.poisson, spec("", 2, 0.0..=0.49, 0.002)),
    );
    (m.young, m.yield_strength, m.ultimate_strength) = (young * 1e9, limit * 1e6, ultimate * 1e6);
}

fn place_button(app: &mut App, ui: &mut Ui, tool: Tool, label: &str) {
    let mut on = app.tool == tool;
    let shown = if on { "Clique sur l’objet…" } else { label };
    if w::toggle(ui, &mut on, shown, "Échap pour arrêter").changed() {
        app.tool = if on { tool } else { Tool::None };
    }
}

fn zones(app: &mut App, ui: &mut Ui) {
    let mut removed = None;
    let size = app.size();
    for (i, z) in app.structure.zones.iter_mut().enumerate() {
        row(ui, &format!("Zone {}", i + 1), "Rayon de la zone bloquée", |ui| {
            if ui.button("Retirer").clicked() {
                removed = Some(i);
            }
            let mut mm = z.radius * 1e3;
            if number(ui, &mut mm, Number { unit: "mm", decimals: 1, range: 0.01..=1e5, speed: size * 2.0, ..Default::default() })
                .changed()
            {
                z.radius = mm * 1e-3;
            }
        });
    }
    if let Some(i) = removed {
        app.structure.zones.remove(i);
    }
    place_button(app, ui, Tool::PlaceZone, "Ajouter une zone");
}

fn forces(app: &mut App, ui: &mut Ui) {
    let mut removed = None;
    for (i, force) in app.structure.forces.iter_mut().enumerate() {
        let AddedForce { direction, newtons, .. } = force;
        row(ui, &format!("Force {}", i + 1), "", |ui| {
            if ui.button("Retirer").clicked() {
                removed = Some(i);
            }
            number(
                ui,
                newtons,
                Number { unit: "N", decimals: 2, range: 0.0..=1e7, speed: 0.1f64.max(*newtons * 0.01), ..Default::default() },
            );
        });
        row(ui, "", "", |ui| {
            egui::ComboBox::from_id_salt(("direction", i)).selected_text(direction.label()).width(158.0).show_ui(ui, |ui| {
                for (d, label) in Direction::ALL {
                    ui.selectable_value(direction, d, label);
                }
            });
        });
    }
    if let Some(i) = removed {
        app.structure.forces.remove(i);
    }
    place_button(app, ui, Tool::PlaceForce, "Ajouter une force");
}

// ---------------------------------------------------------------- résultats

pub fn results(app: &mut App, ui: &mut Ui) {
    ui.add_space(6.0);
    if let Some(j) = &app.solving {
        if super::job_progress(ui, j) {
            app.solving = None;
        }
        return;
    }
    let Some(solved) = app.solved.clone() else {
        w::note(
            ui,
            "Règle la matière et la fixation à l’étape 3, puis calcule les contraintes : tu verras où l’objet force et s’il tient.",
        );
        ui.add_space(4.0);
        if app.model.is_some() && !app.open[2] && ui.button("Ouvrir l’étape 3").clicked() {
            app.open[2] = true;
        }
        return;
    };
    if app.struct_stale() {
        w::notice(ui, theme::WARN, "Ces contraintes datent d'avant tes derniers changements. Recalcule-les à l'étape 3.");
        ui.add_space(6.0);
    }
    let c = &app.combined;
    let safety = f64::from(c.safety_factor);
    let verdict = Verdict::of(safety);
    let ink = match verdict {
        // un calcul grossier ne mérite pas le vert
        Verdict::Solid | Verdict::Fair if solved.is_rough() => theme::WARN,
        Verdict::Solid | Verdict::Fair => theme::GOOD,
        Verdict::Tight => theme::WARN,
        Verdict::Fails => theme::ERROR,
    };
    w::hero(
        ui,
        "Coefficient de sécurité",
        &safety_text(safety),
        "",
        "",
        ink,
        "Limite du matériau divisée par la contrainte la plus forte. Sous 1, la matière cède. On vise en général 1,5 à 3.",
    );
    ui.add(egui::Label::new(solved.verdict_text(safety).replace(" :", "\u{202F}:")).wrap());
    ui.add_space(6.0);
    let (stress, unit, _) = f::prefixed(f64::from(c.max_von_mises), "Pa");
    w::hero(
        ui,
        "Contrainte maximale",
        &f::sig(stress, 3),
        &unit,
        &format!("limite du matériau {}", f::si(solved.settings.material.yield_strength, "Pa")),
        theme::TEXT,
        "Contrainte équivalente de von Mises, hors voisinage immédiat des fixations et des forces ponctuelles où le calcul exagère. Son emplacement est marqué sur l’objet.",
    );
    ui.add_space(4.0);
    w::value_row(
        ui,
        "Flèche maximale",
        &f::length(f64::from(c.max_displacement)),
        "Plus grand déplacement d’un point de l’objet.",
    );
    let mass = solved.fem.mass;
    w::value_row(ui, "Masse", &if mass < 1.0 { f::unit(f::sig(mass * 1e3, 3), "g") } else { f::unit(f::sig(mass, 3), "kg") }, "");
    let factors = solved.factors(app.speed, app.load_factor);
    let sum = |pick: fn(&aero_fem::CaseResult) -> glam::DVec3| {
        solved.fem.cases.iter().zip(&factors).map(|(c, k)| pick(c) * *k).sum::<glam::DVec3>()
    };
    if solved.settings.attachment == Attachment::Free {
        let a = sum(|c| c.rigid_acceleration);
        w::value_row(
            ui,
            "Accélération",
            &f::unit(f::sig(a.length(), 3), "m/s²"),
            "Rien ne retient l’objet : c’est l’accélération que lui donnent toutes les forces réunies.",
        );
    } else {
        let r = sum(|c| c.reaction_force);
        w::value_row(ui, "Effort sur la fixation", &f::si(r.length(), "N"), "Force totale que la fixation doit encaisser.");
    }

    w::rule(ui);
    w::heading(ui, "Et si…");
    if solved.has_air() {
        let mut v = app.speed;
        row(
            ui,
            "Vitesse du vent",
            "Les efforts de l’air varient comme le carré de la vitesse : pas besoin de tout recalculer.",
            |ui| number(ui, &mut v, Number { unit: "m/s", decimals: 1, range: 0.0..=1000.0, speed: 0.2, ..Default::default() }),
        );
        w::slider(ui, &mut v, 0.0..=(solved.speed * 4.0).min(340.0), false, "Vitesse du vent simulée");
        app.speed = v.max(0.0);
        let limit = app.limit.map_or("…".into(), |l| l.text());
        w::value_row(
            ui,
            "Vitesse limite",
            &limit,
            "Vitesse à laquelle la contrainte atteint la limite du matériau, à cette position et à ce facteur de charge.",
        );
        if matches!(app.limit, Some(SpeedLimit::At(v)) if v > 100.0) {
            w::note(ui, "Au-delà de 100 m/s environ, l’air se comprime\u{202F}: cette limite n’est qu’indicative.");
        }
    }
    if solved.kinds.contains(&LoadKind::Gravity) && solved.settings.attachment != Attachment::Free {
        let mut n = app.load_factor;
        row(ui, "Facteur de charge", "Multiplie le poids : 1 au repos, 2 à 4 dans un virage serré ou un choc léger.", |ui| {
            number(ui, &mut n, Number { unit: "g", decimals: 1, range: -20.0..=100.0, speed: 0.05, ..Default::default() })
        });
        w::slider(ui, &mut n, 0.0..=10.0, false, "Facteur de charge");
        app.load_factor = n;
    }

    w::rule(ui);
    ui.checkbox(&mut app.view.deform, "Montrer la déformation");
    if app.view.deform {
        let mut n = app.amplification();
        row(
            ui,
            "Amplifiée",
            "La vraie déformation est souvent invisible à l’œil : elle est agrandie à l’écran.",
            |ui| {
                if app.view.amplification.is_some() && ui.button("Auto").clicked() {
                    app.view.amplification = None;
                }
                ui.label(RichText::new(format!("×{}{}", f::NNBSP, f::trimmed(n, 0))));
            },
        );
        let top = (n * 5.0).max(100.0);
        if w::slider(ui, &mut n, 1.0..=top, true, "Amplification").changed() {
            app.view.amplification = Some(n.round().max(1.0));
        }
        ui.checkbox(&mut app.view.ghost, "Garder la forme d’origine en transparence");
    }
    if !solved.fem.warnings.is_empty() {
        w::rule(ui);
        w::heading(ui, "À savoir");
        for warning in &solved.fem.warnings {
            w::notice(ui, theme::WARN, warning);
            ui.add_space(2.0);
        }
    }
    w::rule(ui);
    results::exports(app, ui);
    if matches!(app.view.surface, SurfaceColor::Plain | SurfaceColor::Pressure) && app.structure_visible() {
        ui.add_space(4.0);
        if ui.button("Colorer par contrainte").clicked() {
            app.view.surface = SurfaceColor::Stress;
        }
    }
}

pub fn safety_text(s: f64) -> String {
    if s > 100.0 { "plus de 100".into() } else { f::sig(s, if s >= 10.0 { 3 } else { 2 }) }
}
