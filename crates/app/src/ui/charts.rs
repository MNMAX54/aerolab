//! Courbes : une seule série par graphique, le titre la nomme.

use super::{theme, widgets as w};
use crate::format as f;
use egui::{Color32, Ui, vec2};
use egui_plot::{
    AxisHints, GridInput, GridMark, HLine, HoverPosition, Line, LineStyle, MarkerShape, Plot, PlotPoints, Points, Span,
};

pub struct Chart<'a> {
    pub id: &'a str,
    pub title: &'a str,
    pub hover: &'a str,
    pub points: Vec<[f64; 2]>,
    /// Points marqués (un par essai) plutôt qu'une courbe continue
    pub markers: bool,
    /// Zone grisée : fenêtre de moyenne
    pub window: Option<(f64, f64)>,
    /// Trait horizontal : moyenne retenue
    pub level: Option<f64>,
    pub x_unit: &'a str,
    pub y_range: Option<(f64, f64)>,
    pub height: f32,
}

const INK: Color32 = Color32::from_rgb(0xC9, 0xCF, 0xD5);

/// Étendue lisible : marge de 12 %, et jamais une échelle nulle.
pub fn padded(lo: f64, hi: f64) -> (f64, f64) {
    let span = (hi - lo).max(0.02 * hi.abs().max(lo.abs())).max(1e-4);
    let mid = 0.5 * (lo + hi);
    (mid - 0.62 * span, mid + 0.62 * span)
}

/// Trois à cinq graduations rondes.
fn ticks(input: GridInput) -> Vec<GridMark> {
    let (lo, hi) = input.bounds;
    let step = super::toolbar::tick_step(lo, hi);
    let first = (lo / step).ceil() as i64;
    (0..8).map(|i| (first + i) as f64 * step).take_while(|v| *v <= hi).map(|value| GridMark { value, step_size: step }).collect()
}

pub fn show(ui: &mut Ui, chart: Chart) {
    let Chart { id, title, hover, points, markers, window, level, x_unit, y_range, height } = chart;
    let last = points.last().copied();
    ui.horizontal(|ui| {
        ui.label(w::weak(title)).on_hover_text(hover);
        if let Some(v) = level.or(last.filter(|_| !markers).map(|p| p[1])) {
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.label(f::sig(v, 3)));
        }
    });
    if points.is_empty() {
        ui.allocate_space(vec2(ui.available_width(), height));
        return;
    }
    let (x0, x1) = (points[0][0], points[points.len() - 1][0]);
    let seen = |i: fn(f64, f64) -> f64, start| points.iter().map(|p| p[1]).filter(|v| v.is_finite()).fold(start, i);
    let (y0, y1) = y_range.unwrap_or_else(|| padded(seen(f64::min, f64::INFINITY), seen(f64::max, f64::NEG_INFINITY)));
    let decimals = f::decimals_for((y1 - y0) / 3.0, 1).min(5);
    let x_decimals = f::decimals_for((x1 - x0) / 4.0, 1).min(5);
    let (xu, name) = (x_unit.to_string(), title.to_string());
    let label = move |p: &HoverPosition<'_>| {
        let HoverPosition::NearDataPoint { position, .. } = p else { return None };
        let x = f::unit(f::num(position.x, x_decimals + 1), &xu);
        Some(format!("{name}  {}\n{x}", f::num(position.y, decimals + 1)))
    };
    let xu = x_unit.to_string();
    Plot::new(id)
        .height(height)
        .allow_drag(false)
        .allow_zoom(false)
        .allow_scroll(false)
        .allow_boxed_zoom(false)
        .allow_axis_zoom_drag(false)
        .allow_double_click_reset(false)
        .show_background(false)
        .show_x(true)
        .show_y(false)
        .grid_color(theme::LINE)
        .grid_spacing(1.0..=2.0)
        .x_grid_spacer(ticks)
        .y_grid_spacer(ticks)
        // sans cela, les libellés espacés de moins de 60 points disparaissent
        .custom_x_axes(vec![AxisHints::new_x().label_spacing(egui::Rangef::new(18.0, 24.0))])
        .custom_y_axes(vec![AxisHints::new_y().min_thickness(42.0).label_spacing(egui::Rangef::new(10.0, 14.0))])
        .x_axis_formatter(move |m, r| {
            // unité sur la première graduation seulement : à droite, elle déborderait
            let first = m.value - m.step_size < *r.start();
            let v = f::num(m.value, f::decimals_for(m.step_size, 1).min(6));
            if first { f::unit(v, &xu) } else { v }
        })
        .y_axis_formatter(move |m, _| f::num(m.value, f::decimals_for(m.step_size, 1).min(6)))
        .label_formatter(label)
        .show(ui, move |plot| {
            let pad = if markers { 0.04 * (x1 - x0) } else { 0.0 };
            plot.set_plot_bounds_x(x0 - pad..=(x1 + pad).max(x0 + 1e-9));
            plot.set_plot_bounds_y(y0..=y1);
            if let Some((a, b)) = window {
                plot.span(Span::new("", a..=b).fill(Color32::from_white_alpha(12)).border_width(0.0));
            }
            if y0 < 0.0 && y1 > 0.0 {
                plot.hline(HLine::new("", 0.0).color(Color32::from_rgb(0x4A, 0x51, 0x58)).width(1.0));
            }
            if let Some(v) = level {
                plot.hline(HLine::new("", v).color(theme::WEAK).width(1.0).style(LineStyle::dashed_dense()));
            }
            plot.line(Line::new(title, PlotPoints::from(points.clone())).color(INK).width(if markers { 2.0 } else { 1.5 }));
            if markers {
                plot.points(Points::new(title, PlotPoints::from(points)).color(INK).radius(4.0).shape(MarkerShape::Circle));
            }
        });
}
