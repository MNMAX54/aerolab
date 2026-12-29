//! Aspect : graphite sombre, une seule couleur d'accent, chiffres de même largeur.

use egui::epaint::text::{FontData, FontDefinitions};
use egui::{Color32, CornerRadius, FontFamily, FontId, Stroke, TextStyle, Vec2, Visuals};
use std::sync::Arc;

pub const PANEL: Color32 = Color32::from_rgb(0x17, 0x19, 0x1C);
pub const RAISED: Color32 = Color32::from_rgb(0x23, 0x27, 0x2B);
pub const HOVER: Color32 = Color32::from_rgb(0x2D, 0x32, 0x37);
pub const LINE: Color32 = Color32::from_rgb(0x2B, 0x2F, 0x34);
pub const TEXT: Color32 = Color32::from_rgb(0xE8, 0xEA, 0xEC);
pub const WEAK: Color32 = Color32::from_rgb(0x9D, 0xA5, 0xAD);
pub const ACCENT: Color32 = Color32::from_rgb(0x5C, 0xC3, 0xD0);
pub const ON_ACCENT: Color32 = Color32::from_rgb(0x0C, 0x1C, 0x1F);
pub const SELECTED: Color32 = Color32::from_rgb(0x20, 0x3A, 0x40);
pub const WARN: Color32 = Color32::from_rgb(0xE2, 0xAE, 0x52);
pub const ERROR: Color32 = Color32::from_rgb(0xEE, 0x7B, 0x68);
pub const GOOD: Color32 = Color32::from_rgb(0x7F, 0xC4, 0x8C);
/// Fond des étiquettes posées sur la vue 3D
pub const GLASS: Color32 = Color32::from_rgba_premultiplied(0x13, 0x15, 0x18, 0xE8);

/// Axes : rouge, vert, bleu adoucis (convention de tous les logiciels 3D).
pub const AXES: [Color32; 3] =
    [Color32::from_rgb(0xE0, 0x70, 0x68), Color32::from_rgb(0x86, 0xBF, 0x6E), Color32::from_rgb(0x6F, 0x9F, 0xEA)];

pub fn medium(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name("medium".into()))
}
pub fn light(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name("light".into()))
}
pub fn body(size: f32) -> FontId {
    FontId::proportional(size)
}

/// Police du système si elle existe (chiffres tabulaires), sinon celle fournie par egui.
fn fonts() -> FontDefinitions {
    let mut defs = FontDefinitions::default();
    let fallback = defs.families.get(&FontFamily::Proportional).cloned().unwrap_or_default();
    // (famille, fichier, indice dans la collection)
    let candidates: [[(&str, &str, u32); 3]; 3] = [
        [
            ("regular", "/System/Library/Fonts/HelveticaNeue.ttc", 0),
            ("medium", "/System/Library/Fonts/HelveticaNeue.ttc", 10),
            ("light", "/System/Library/Fonts/HelveticaNeue.ttc", 7),
        ],
        [
            ("regular", "C:\\Windows\\Fonts\\segoeui.ttf", 0),
            ("medium", "C:\\Windows\\Fonts\\seguisb.ttf", 0),
            ("light", "C:\\Windows\\Fonts\\segoeuil.ttf", 0),
        ],
        [
            ("regular", "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf", 0),
            ("medium", "/usr/share/fonts/truetype/noto/NotoSans-Medium.ttf", 0),
            ("light", "/usr/share/fonts/truetype/noto/NotoSans-Light.ttf", 0),
        ],
    ];
    let set = candidates.iter().find(|set| set.iter().all(|(_, path, _)| std::path::Path::new(path).exists()));
    for family in ["regular", "medium", "light"] {
        let mut chain = fallback.clone();
        let found = set.and_then(|s| s.iter().find(|c| c.0 == family));
        if let Some((_, path, index)) = found
            && let Ok(bytes) = std::fs::read(path)
        {
            let mut data = FontData::from_owned(bytes);
            data.index = *index;
            data.tweak.thin_space_width = 0.75;
            defs.font_data.insert(family.into(), Arc::new(data));
            chain.insert(0, family.into());
            if family != "regular" {
                chain.insert(1, "regular".into());
            }
        }
        let key = if family == "regular" { FontFamily::Proportional } else { FontFamily::Name(family.into()) };
        defs.families.insert(key, chain);
    }
    defs
}

pub fn install(ctx: &egui::Context) {
    ctx.set_fonts(fonts());
    ctx.set_theme(egui::Theme::Dark);
    let mut v = Visuals::dark();
    v.panel_fill = PANEL;
    v.window_fill = Color32::from_rgb(0x1C, 0x1F, 0x23);
    v.window_stroke = Stroke::new(1.0, Color32::from_rgb(0x36, 0x3B, 0x41));
    v.window_corner_radius = CornerRadius::same(8);
    v.menu_corner_radius = CornerRadius::same(8);
    v.extreme_bg_color = Color32::from_rgb(0x10, 0x12, 0x14);
    v.faint_bg_color = RAISED;
    v.weak_text_color = Some(WEAK);
    v.selection.bg_fill = SELECTED;
    v.selection.stroke = Stroke::new(1.0, ACCENT);
    v.hyperlink_color = ACCENT;
    v.warn_fg_color = WARN;
    v.error_fg_color = ERROR;
    v.slider_trailing_fill = true;
    v.disabled_alpha = 0.45;
    let radius = CornerRadius::same(5);
    let w = &mut v.widgets;
    w.noninteractive.bg_stroke = Stroke::new(1.0, LINE);
    w.noninteractive.fg_stroke = Stroke::new(1.0, TEXT);
    for (state, fill, text) in [
        (&mut w.inactive, RAISED, TEXT),
        (&mut w.hovered, HOVER, Color32::WHITE),
        (&mut w.active, HOVER, Color32::WHITE),
        (&mut w.open, HOVER, TEXT),
    ] {
        state.bg_fill = fill;
        state.weak_bg_fill = fill;
        state.bg_stroke = Stroke::NONE;
        state.fg_stroke = Stroke::new(1.0, text);
        state.expansion = 0.0;
        state.corner_radius = radius;
    }
    // rail et poignée des curseurs
    w.inactive.bg_fill = Color32::from_rgb(0x3A, 0x40, 0x46);
    ctx.set_visuals(v);
    ctx.all_styles_mut(|s| {
        s.text_styles = [
            (TextStyle::Body, body(13.0)),
            (TextStyle::Button, body(13.0)),
            (TextStyle::Small, body(11.5)),
            (TextStyle::Heading, medium(14.5)),
            (TextStyle::Monospace, FontId::monospace(12.0)),
        ]
        .into();
        s.spacing.item_spacing = Vec2::new(8.0, 6.0);
        s.spacing.button_padding = Vec2::new(10.0, 4.0);
        s.spacing.interact_size = Vec2::new(36.0, 24.0);
        s.spacing.slider_rail_height = 3.0;
        s.spacing.tooltip_width = 300.0;
        s.spacing.menu_margin = egui::Margin::same(10);
        s.interaction.selectable_labels = false;
        s.interaction.tooltip_delay = 0.35;
        s.explanation_tooltips = false;
        s.animation_time = 0.1;
    });
}
