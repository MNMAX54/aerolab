//! Petits éléments d'interface réutilisés partout : lignes alignées, choix segmentés, grands nombres.

use super::theme::{self, ACCENT, HOVER, LINE, ON_ACCENT, RAISED, SELECTED, TEXT, WEAK};
use crate::format as f;
use egui::{
    Align, Align2, Button, Color32, CornerRadius, DragValue, Label, Layout, Rect, Response, RichText, Role, Sense, Stroke,
    StrokeKind, Ui, Vec2, WidgetInfo, pos2, vec2,
};
use std::ops::RangeInclusive;

pub const ROW: f32 = 24.0;

pub fn weak(text: impl Into<String>) -> RichText {
    RichText::new(text).color(WEAK)
}
pub fn small(text: impl Into<String>) -> RichText {
    RichText::new(text).color(WEAK).size(11.5)
}

/// Texte secondaire sur plusieurs lignes.
pub fn note(ui: &mut Ui, text: impl Into<String>) -> Response {
    ui.add(Label::new(small(text)).wrap())
}

/// Remarque importante : trait de couleur à gauche, texte lisible.
pub fn notice(ui: &mut Ui, color: Color32, text: &str) {
    let r = ui.horizontal(|ui| {
        ui.add_space(10.0);
        ui.add(Label::new(RichText::new(f::typo(text)).size(12.0)).wrap());
    });
    let rect = r.response.rect;
    let bar = Rect::from_min_max(rect.min, pos2(rect.min.x + 2.0, rect.max.y));
    ui.painter().rect_filled(bar, 1.0, color);
}

/// Ligne « libellé ......... réglage », explication au survol du libellé.
pub fn row<R>(ui: &mut Ui, label: &str, hover: &str, add: impl FnOnce(&mut Ui) -> R) -> R {
    ui.allocate_ui_with_layout(vec2(ui.available_width(), ROW), Layout::left_to_right(Align::Center), |ui| {
        let r = ui.add(Label::new(weak(label)).selectable(false).sense(Sense::hover()));
        if !hover.is_empty() {
            r.on_hover_text(hover);
        }
        ui.with_layout(Layout::right_to_left(Align::Center), add).inner
    })
    .inner
}

/// Ligne de résultat en lecture seule.
pub fn value_row(ui: &mut Ui, label: &str, value: &str, hover: &str) {
    ui.allocate_ui_with_layout(vec2(ui.available_width(), 20.0), Layout::left_to_right(Align::Center), |ui| {
        let r = ui.add(Label::new(weak(label)).sense(Sense::hover()));
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let v = ui.add(Label::new(RichText::new(value).color(TEXT)).truncate().sense(Sense::hover()));
            if !hover.is_empty() {
                v.on_hover_text(hover);
                r.on_hover_text(hover);
            }
        });
    });
}

pub struct Number<'a> {
    pub unit: &'a str,
    pub decimals: usize,
    pub range: RangeInclusive<f64>,
    pub speed: f64,
    pub width: f32,
}

impl Default for Number<'_> {
    fn default() -> Self {
        Self { unit: "", decimals: 1, range: f64::MIN..=f64::MAX, speed: 0.1, width: 78.0 }
    }
}

/// Champ numérique à la française : se glisse ou se saisit au clavier.
pub fn number(ui: &mut Ui, value: &mut f64, spec: Number) -> Response {
    let decimals = spec.decimals;
    let suffix = if spec.unit.is_empty() { String::new() } else { format!("{}{}", f::NNBSP, spec.unit) };
    ui.scope(|ui| {
        ui.spacing_mut().button_padding.x = 7.0;
        ui.spacing_mut().interact_size = vec2(spec.width, 22.0);
        ui.add(
            DragValue::new(value)
                .range(spec.range)
                .speed(spec.speed)
                .max_decimals(decimals)
                .suffix(suffix)
                .update_while_editing(false)
                .custom_formatter(move |v, _| f::trimmed(v, decimals))
                .custom_parser(f::parse),
        )
    })
    .inner
}

/// Choix exclusif en cellules égales. Renvoie vrai si la valeur a changé.
pub fn segmented<T: PartialEq + Copy>(ui: &mut Ui, value: &mut T, options: &[(T, &str, &str)], width: f32) -> bool {
    let before = *value;
    let (rect, base) = ui.allocate_exact_size(vec2(width, ROW), Sense::hover());
    ui.painter().rect_filled(rect, 5.0, RAISED);
    let font = theme::body(12.5);
    let texts: Vec<f32> = options.iter().map(|o| ui.painter().layout_no_wrap(o.1.into(), font.clone(), TEXT).size().x).collect();
    // cellules égales, sauf si un libellé n'y tient pas : la place est alors répartie selon les textes
    let equal = width / options.len() as f32;
    let spare = (width - texts.iter().sum::<f32>()) / options.len() as f32;
    let fits = texts.iter().all(|t| t + 8.0 <= equal);
    let mut left = rect.left();
    for ((option, label, hover), text) in options.iter().zip(&texts) {
        let r = Rect::from_min_size(pos2(left, rect.top()), vec2(if fits { equal } else { text + spare }, ROW));
        left = r.right();
        let id = base.id.with(*label);
        let response = ui.interact(r, id, Sense::click());
        let selected = *value == *option;
        response.widget_info(|| WidgetInfo::selected(Role::RadioButton, ui.is_enabled(), selected, *label));
        if response.clicked() {
            *value = *option;
        }
        let fill = if selected {
            SELECTED
        } else if response.hovered() {
            HOVER
        } else {
            Color32::TRANSPARENT
        };
        ui.painter().rect_filled(r.shrink(1.5), 4.0, fill);
        if response.has_focus() {
            ui.painter().rect_stroke(r.shrink(1.5), 4.0, Stroke::new(1.0, ACCENT), StrokeKind::Inside);
        }
        let color = if selected {
            ACCENT
        } else if ui.is_enabled() {
            TEXT
        } else {
            WEAK
        };
        ui.painter().text(r.center(), Align2::CENTER_CENTER, *label, font.clone(), color);
        if !hover.is_empty() {
            response.on_hover_text(*hover);
        }
    }
    *value != before
}

/// Bouton à bascule (calque affiché ou non).
pub fn toggle(ui: &mut Ui, on: &mut bool, label: &str, hover: &str) -> Response {
    let color = if *on { ACCENT } else { TEXT };
    let fill = if *on { SELECTED } else { RAISED };
    let mut r = ui.add(Button::new(RichText::new(label).color(color).size(12.5)).fill(fill).min_size(vec2(0.0, ROW)));
    let state = *on;
    r.widget_info(|| WidgetInfo::selected(Role::CheckBox, true, state, label));
    if r.clicked() {
        *on = !*on;
        r.mark_changed();
    }
    if hover.is_empty() { r } else { r.on_hover_text(hover) }
}

/// L'action principale du moment, seule à porter la couleur d'accent.
pub fn primary(ui: &mut Ui, label: &str, width: f32, enabled: bool) -> Response {
    let (ink, fill) = if enabled { (ON_ACCENT, ACCENT) } else { (WEAK, RAISED) };
    let text = RichText::new(label).font(theme::medium(13.5)).color(ink);
    ui.add_enabled_ui(enabled, |ui| ui.add_sized([width, 32.0], Button::new(text).fill(fill))).inner
}

pub fn wide(ui: &mut Ui, label: &str, width: f32, enabled: bool) -> Response {
    ui.add_enabled_ui(enabled, |ui| ui.add_sized([width, 28.0], Button::new(label))).inner
}

/// Grand nombre avec son unité en petit, et l'incertitude en dessous.
pub fn hero(ui: &mut Ui, label: &str, value: &str, unit: &str, below: &str, color: Color32, hover: &str) -> Response {
    let r = ui
        .vertical(|ui| {
            ui.spacing_mut().item_spacing.y = 1.0;
            ui.label(weak(label));
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 5.0;
                let v = ui.painter().layout_no_wrap(value.into(), theme::light(29.0), color);
                let u = ui.painter().layout_no_wrap(unit.into(), theme::body(13.0), WEAK);
                let (rect, r) = ui.allocate_exact_size(vec2(v.size().x + 5.0 + u.size().x, 32.0), Sense::hover());
                r.widget_info(|| WidgetInfo::labeled(Role::Label, true, format!("{label} {value} {unit}")));
                // même ligne de base pour le nombre et l'unité
                let base = rect.bottom() - 7.0;
                let at = |g: &egui::Galley| {
                    base - g.rows.first().map_or(0.0, |row| row.pos.y + row.glyphs.first().map_or(0.0, |g| g.pos.y))
                };
                let (vy, uy) = (at(&v), at(&u));
                let x = rect.left() + v.size().x + 5.0;
                ui.painter().galley(pos2(rect.left(), vy), v, color);
                ui.painter().galley(pos2(x, uy), u, WEAK);
            });
            if !below.is_empty() {
                ui.label(small(below));
            }
        })
        .response;
    if hover.is_empty() { r } else { r.on_hover_text(hover) }
}

/// Filet horizontal discret entre deux groupes.
pub fn rule(ui: &mut Ui) {
    ui.add_space(5.0);
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 1.0), Sense::hover());
    ui.painter().rect_filled(rect, 0.0, LINE);
    ui.add_space(5.0);
}

pub fn heading(ui: &mut Ui, text: &str) -> Response {
    ui.label(RichText::new(text).font(theme::medium(13.0)).color(TEXT))
}

/// Étape numérotée du panneau de gauche ; fermée, elle garde un résumé d'une ligne.
pub fn step(ui: &mut Ui, number: u32, title: &str, summary: &str, open: &mut bool, body: impl FnOnce(&mut Ui)) {
    let (rect, r) = ui.allocate_exact_size(vec2(ui.available_width(), 38.0), Sense::click());
    let expanded = *open;
    r.widget_info(|| WidgetInfo::selected(Role::Button, true, expanded, format!("{number} {title}")));
    if r.clicked() {
        *open = !*open;
    }
    let p = ui.painter();
    let mid = rect.center().y;
    let ink = if r.hovered() { Color32::WHITE } else { TEXT };
    p.text(pos2(rect.left(), mid), Align2::LEFT_CENTER, number.to_string(), theme::medium(14.5), WEAK);
    let t = p.text(pos2(rect.left() + 18.0, mid), Align2::LEFT_CENTER, title, theme::medium(14.5), ink);
    // chevron dessiné : vers le bas si ouvert, vers la droite sinon
    let c = pos2(rect.right() - 5.0, mid);
    let points = if expanded {
        [c + vec2(-4.0, -2.0), c + vec2(0.0, 2.0), c + vec2(4.0, -2.0)]
    } else {
        [c + vec2(-2.0, -4.0), c + vec2(2.0, 0.0), c + vec2(-2.0, 4.0)]
    };
    p.line(points.to_vec(), Stroke::new(1.4, WEAK));
    let room = c.x - 14.0 - t.right() - 12.0;
    if !summary.is_empty() && room > 30.0 {
        let mut job = egui::text::LayoutJob::simple_singleline(summary.into(), theme::body(12.0), WEAK);
        job.wrap = egui::text::TextWrapping::truncate_at_width(room);
        let g = ui.fonts_mut(|f| f.layout_job(job));
        ui.painter().galley(pos2(c.x - 14.0 - g.size().x, mid - g.size().y * 0.5), g, WEAK);
    }
    if expanded {
        body(ui);
        ui.add_space(8.0);
    }
    let (line, _) = ui.allocate_exact_size(vec2(ui.available_width(), 1.0), Sense::hover());
    ui.painter().rect_filled(line, 0.0, LINE);
}

/// Curseur pleine largeur, sans valeur affichée (elle est donnée par un champ à côté).
pub fn slider(ui: &mut Ui, value: &mut f64, range: RangeInclusive<f64>, logarithmic: bool, label: &str) -> Response {
    ui.scope(|ui| {
        ui.spacing_mut().slider_width = ui.available_width();
        ui.spacing_mut().interact_size.y = 18.0;
        let r = ui.add(
            egui::Slider::new(value, range).logarithmic(logarithmic).show_value(false).clamping(egui::SliderClamping::Never),
        );
        r.widget_info(|| WidgetInfo::labeled(Role::Slider, true, label));
        r
    })
    .inner
}

pub fn progress_bar(ui: &mut Ui, fraction: f32, width: f32) {
    let (rect, _) = ui.allocate_exact_size(Vec2::new(width, 4.0), Sense::hover());
    ui.painter().rect_filled(rect, CornerRadius::same(2), RAISED);
    let mut fill = rect;
    fill.set_width(rect.width() * fraction.clamp(0.0, 1.0));
    ui.painter().rect_filled(fill, CornerRadius::same(2), ACCENT);
}
