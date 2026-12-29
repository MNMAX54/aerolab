//! Rapport autonome : une page HTML en français, lisible à l'écran et à l'impression.

use crate::diagnostic::Diagnosis;
use crate::engine::*;
use crate::export::{base64, png_bytes};
use crate::format as f;
use crate::placement::Pose;
use crate::ui::results::reynolds;
use crate::ui::structure::safety_text;
use anyhow::Result;
use std::fmt::Write as _;

/// Nappe de lignes de courant à mi-hauteur : elle montre l'air sans cacher l'objet.
pub const FLOW_LINES: aero_render::StreamlineSettings = aero_render::StreamlineSettings { count: 30, height: Some(0.5) };

pub struct Figure {
    pub caption: String,
    pub png: Vec<u8>,
}

impl Figure {
    pub fn new(caption: &str, image: &image::RgbaImage) -> Result<Self> {
        Ok(Self { caption: caption.into(), png: png_bytes(image)? })
    }
}

pub struct Section {
    pub title: &'static str,
    pub rows: Vec<(String, String)>,
}

#[derive(Default)]
pub struct Report {
    pub name: String,
    pub date: String,
    /// Phrases de tête : l'essentiel sans lire les tableaux
    pub summary: Vec<String>,
    pub sections: Vec<Section>,
    pub figures: Vec<Figure>,
    pub warnings: Vec<String>,
    pub polar: Vec<PolarPoint>,
    pub polar_about: String,
    pub diagnosis: Option<Diagnosis>,
}

/// Structure telle qu'affichée : résultat, vitesse et facteur de charge des curseurs, vitesse limite.
pub struct StructView<'a> {
    pub result: &'a StructResult,
    pub combined: &'a aero_fem::Combined,
    pub speed: f64,
    pub load_factor: f64,
    pub limit: Option<SpeedLimit>,
}

fn escape(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}

/// Date du jour (UTC), « 24 décembre 2026 ».
pub fn today() -> String {
    let days = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs() / 86_400);
    date_from_days(days as i64)
}

fn date_from_days(days: i64) -> String {
    const MONTHS: [&str; 12] =
        ["janvier", "février", "mars", "avril", "mai", "juin", "juillet", "août", "septembre", "octobre", "novembre", "décembre"];
    // calendrier grégorien compté depuis le 1er mars de l'an 0
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    let day = if day == 1 { "1er".into() } else { day.to_string() };
    format!("{day} {} {year}", MONTHS[month as usize - 1])
}

fn rows<const N: usize>(items: [(&str, String); N]) -> Vec<(String, String)> {
    items.into_iter().map(|(a, b)| (a.to_string(), b)).collect()
}

impl Report {
    pub fn new(model: &Model, pose: &Pose, height: f64) -> Self {
        let size = (model.size.as_dvec3() * pose.scale).to_array();
        let deg = |v: f64| f::unit(f::trimmed(v, 1), "°");
        let object = Section {
            title: "Objet",
            rows: rows([
                ("Modèle", model.name.clone()),
                ("Dimensions (longueur, largeur, hauteur)", f::size3(size)),
                ("Triangles", f::num(model.triangles_in as f64, 0)),
                ("Incidence", deg(pose.pitch)),
                ("Dérapage", deg(pose.yaw)),
                ("Roulis", deg(pose.roll)),
                ("Hauteur au-dessus de la plateforme", f::length(if height.abs() < 1e-9 { 0.0 } else { height })),
            ]),
        };
        Self {
            name: model.name.clone(),
            date: today(),
            sections: vec![object],
            warnings: model.warnings.clone(),
            ..Self::default()
        }
    }

    pub fn add_air(&mut self, info: &CaseInfo, r: &AeroResult, area_label: &str, warnings: &[String]) {
        let fluid = &info.flow.fluid;
        self.sections.push(Section {
            title: "Conditions d’essai",
            rows: rows([
                (
                    "Vitesse",
                    format!(
                        "{} ({})",
                        f::unit(f::trimmed(info.flow.speed, 2), "m/s"),
                        f::unit(f::num(info.flow.speed * 3.6, 0), "km/h")
                    ),
                ),
                ("Fluide", format!("{}, {}", info.air.fluid_label(), f::unit(f::sig(fluid.density, 4), "kg/m³"))),
                ("Sol", ground_label(info.air.ground).into()),
                (
                    "Précision",
                    format!(
                        "{}, {} de cellules, {} au plus près",
                        info.air.quality.label(),
                        f::count(info.cells as f64),
                        f::length(info.finest_cell)
                    ),
                ),
                ("Pression dynamique", f::si(r.dynamic_pressure, "Pa")),
                ("Reynolds", reynolds(r.reynolds)),
                ("Mach", f::num(r.mach, 3)),
            ]),
        });
        let with = |v: f64, ci: f64, unit: &str| {
            let (_, u, k) = f::prefixed(r.force.length(), unit);
            let d = f::decimals_for(r.force.length() * k, 3);
            format!("{} ±{}{}", f::num(v * k, d), f::NNBSP, f::unit(f::margin(ci * k, d), &u))
        };
        let coefficient = |v: f64, ci: f64| format!("{} ±{}{}", f::num(v, 3), f::NNBSP, f::margin(ci, 3));
        let (c, e) = (&r.coefficients, &r.coefficients_ci);
        self.sections.push(Section {
            title: "Efforts de l’air",
            rows: rows([
                ("Traînée", with(r.force.x, r.force_ci.x, "N")),
                ("Portance", with(r.force.z, r.force_ci.z, "N")),
                ("Force latérale", with(r.force.y, r.force_ci.y, "N")),
                ("Finesse (portance / traînée)", r.glide.map_or("–".into(), |g| f::sig(g, 3))),
                ("Cx", coefficient(c.cx, e.x)),
                ("Cz", coefficient(c.cz, e.z)),
                ("Cy", coefficient(c.cy, e.y)),
                ("Moment de tangage au centre de gravité", f::si(r.moment.y, "N·m")),
                ("Cm (tangage)", f::num(c.cm, 3)),
                ("Centre de poussée, depuis le nez", r.center_of_pressure.map_or("–".into(), f::length)),
                ("Surface de référence", format!("{} ({area_label})", f::unit(f::sig(r.reference.area, 3), "m²"))),
                ("Longueur de référence", f::length(r.reference.length)),
            ]),
        });
        self.summary.push(format!(
            "À {}, l’air freine l’objet avec {} et le {} avec {}.",
            f::unit(f::trimmed(info.flow.speed, 1), "m/s"),
            f::si(r.force.x, "N"),
            if r.force.z >= 0.0 { "porte" } else { "plaque vers le bas" },
            f::si(r.force.z.abs(), "N")
        ));
        if !r.settled {
            self.warnings
                .push("La moyenne n'était pas encore stable au moment de l'export : ces efforts sont provisoires.".into());
        }
        self.warnings.extend_from_slice(warnings);
    }

    pub fn add_structure(&mut self, s: &StructView) {
        let (r, c, m) = (s.result, s.combined, &s.result.settings.material);
        let mut loads = Vec::new();
        for k in &r.kinds {
            loads.push(match k {
                LoadKind::Air => format!("air à {}", f::unit(f::trimmed(s.speed, 1), "m/s")),
                LoadKind::Gravity => format!("pesanteur × {}", f::trimmed(s.load_factor, 1)),
                LoadKind::Added => match r.settings.forces.len() {
                    1 => "1 force ajoutée".into(),
                    n => format!("{n} forces ajoutées"),
                },
            });
        }
        self.sections.push(Section {
            title: "Structure",
            rows: rows([
                ("Matériau", m.name.clone()),
                ("Rigidité, limite d’élasticité", format!("{}, {}", f::si(m.young, "Pa"), f::si(m.yield_strength, "Pa"))),
                ("Remplissage", r.settings.fill_label()),
                ("Renforts", r.settings.inserts_label()),
                ("Fixation", r.settings.attachment_label().into()),
                ("Chargement", loads.join(", ")),
                ("Éléments", format!("{} de {}", f::num(r.fem.elements as f64, 0), f::length(r.fem.element_size))),
                ("Masse", f::unit(f::sig(r.fem.mass, 3), "kg")),
            ]),
        });
        let safety = f64::from(c.safety_factor);
        self.sections.push(Section {
            title: "Contraintes",
            rows: rows([
                ("Contrainte maximale (von Mises)", f::si(f64::from(c.max_von_mises), "Pa")),
                ("Coefficient de sécurité", safety_text(safety)),
                ("Flèche maximale", f::length(f64::from(c.max_displacement))),
                ("Vitesse limite", s.limit.filter(|_| r.has_air()).map_or("–".into(), SpeedLimit::text)),
            ]),
        });
        self.summary.push(format!("{} Coefficient de sécurité : {}.", r.verdict_text(safety), safety_text(safety)));
        self.warnings.extend(r.fem.warnings.iter().cloned());
    }

    pub fn to_html(&self) -> String {
        let t = |s: &str| escape(&f::typo(s));
        let mut h = String::with_capacity(4_000 + self.figures.iter().map(|f| f.png.len() * 4 / 3).sum::<usize>());
        let _ = write!(
            h,
            "<!DOCTYPE html>\n<html lang=\"fr\"><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width\">\
             <title>{0} : rapport AéroLab</title><style>{STYLE}</style></head><body><main>\
             <header><p class=\"kind\">Rapport d’essai AéroLab, {1}</p><h1>{0}</h1>",
            t(&self.name),
            t(&self.date)
        );
        for s in &self.summary {
            let _ = write!(h, "<p class=\"lead\">{}</p>", t(s));
        }
        h.push_str("</header>");
        for fig in &self.figures {
            let _ = write!(
                h,
                "<figure><img alt=\"{0}\" src=\"data:image/png;base64,{1}\"><figcaption>{0}</figcaption></figure>",
                t(&fig.caption),
                base64(&fig.png)
            );
        }
        let table = |h: &mut String, title: &str, rows: &[(String, String)]| {
            let _ = write!(h, "<section><h2>{}</h2><table>", t(title));
            for (a, b) in rows {
                let _ = write!(h, "<tr><th scope=\"row\">{}</th><td>{}</td></tr>", t(a), t(b));
            }
            h.push_str("</table></section>");
        };
        if let Some(d) = &self.diagnosis {
            h.push_str("<section class=\"wide\"><h2>Défauts et améliorations</h2>");
            for x in &d.findings {
                let _ = write!(h, "<p><strong>{}.</strong> {}", x.level.label(), t(&x.text));
                if let Some(idea) = &x.idea {
                    let _ = write!(h, "<br>Amélioration\u{202f}: {}", t(idea));
                }
                h.push_str("</p>");
            }
            h.push_str("</section>");
            table(&mut h, "Efforts maximaux", &d.maxima);
            if !d.drag.is_empty() {
                table(&mut h, "D'où vient la traînée", &d.drag);
            }
        }
        for s in &self.sections {
            table(&mut h, s.title, &s.rows);
        }
        if !self.polar.is_empty() {
            let _ = write!(h, "<section class=\"wide\"><h2>Polaire</h2><p>{}</p>", t(&self.polar_about));
            for s in summarize_polar(&self.polar).sentences {
                let _ = write!(h, "<p>{}</p>", t(&s));
            }
            h.push_str("<table class=\"grid\"><thead><tr><th>Incidence</th><th>Cx</th><th>Cz</th><th>Finesse</th><th>Cm</th></tr></thead><tbody>");
            for p in &self.polar {
                let c = &p.coefficients;
                let _ = write!(
                    h,
                    "<tr><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td>{}</td></tr>",
                    f::unit(f::trimmed(p.angle, 1), "°"),
                    f::num(c.cx, 3),
                    f::num(c.cz, 3),
                    f::num(p.glide(), 1),
                    f::num(c.cm, 3)
                );
            }
            h.push_str("</tbody></table></section>");
        }
        if !self.warnings.is_empty() {
            h.push_str("<section class=\"wide\"><h2>À savoir</h2><ul>");
            for w in &self.warnings {
                let _ = write!(h, "<li>{}</li>", t(w));
            }
            h.push_str("</ul></section>");
        }
        let _ = write!(h, "<section class=\"wide\"><h2>Limites</h2><p>{}</p></section></main></body></html>", t(LIMITS));
        h
    }
}

const LIMITS: &str = "Ces résultats viennent d'une simulation, pas d'un essai réel. Les marges ± ne couvrent que le bruit de la moyenne : \
l'erreur du modèle s'y ajoute, souvent 5 à 20 % sur la traînée, davantage quand l'air décolle de la surface ou quand la grille est grossière. \
L'air est supposé peu compressible (sous Mach 0,3). Les contraintes supposent une matière homogène, qui se déforme peu et sans jeu, sans fatigue, \
sans flambage ni vibration ; une pièce imprimée en 3D est plus faible entre ses couches. Pour une pièce dont dépend la sécurité de quelqu'un, \
fais vérifier le calcul et essaie la pièce réelle.";

const STYLE: &str = "\
:root{color-scheme:light}*{box-sizing:border-box}\
body{margin:0;background:#fff;color:#1b1f23;font:15px/1.55 'Helvetica Neue',Helvetica,Arial,sans-serif;font-variant-numeric:tabular-nums}\
main{max-width:980px;margin:0 auto;padding:48px 32px 64px;display:grid;grid-template-columns:1fr 1fr;gap:28px 40px}\
header,figure:first-of-type,.wide{grid-column:1/-1}\
h1{font-size:34px;font-weight:300;line-height:1.15;margin:4px 0 14px;overflow-wrap:anywhere}h2{font-size:15px;font-weight:600;margin:0 0 6px}\
.kind{color:#5d666f;margin:0}.lead{font-size:18px;line-height:1.5;margin:0 0 4px;max-width:46em}p{margin:0 0 8px;max-width:65em}\
figure{margin:0}img{width:100%;display:block;border-radius:4px}figcaption{color:#5d666f;font-size:13px;margin-top:6px}\
table{border-collapse:collapse;width:100%}th,td{padding:5px 0;border-top:1px solid #e2e5e8;vertical-align:top;font-weight:400;text-align:left}\
th{color:#5d666f;padding-right:16px}td{text-align:right}.grid th,.grid td{text-align:right}.grid th:first-child,.grid td:first-child{text-align:left}\
ul{margin:0;padding-left:1.2em}li{margin-bottom:4px}\
@media(max-width:720px){main{grid-template-columns:1fr;padding:28px 18px}}\
@media print{main{padding:0;max-width:none}section,figure{break-inside:avoid}@page{margin:16mm}}";

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dates() {
        assert_eq!(date_from_days(0), "1er janvier 1970");
        assert_eq!(date_from_days(20_811), "24 décembre 2026");
        assert_eq!(date_from_days(11_016), "29 février 2000");
    }

    #[test]
    fn html_is_self_contained_and_escaped() {
        let image = image::RgbaImage::from_pixel(4, 3, image::Rgba([10, 20, 30, 255]));
        let report = Report {
            name: "<aile> & \"co\"".into(),
            date: "24 décembre 2026".into(),
            sections: vec![Section { title: "Objet", rows: vec![("Cx".into(), "0,25".into())] }],
            figures: vec![Figure::new("Pression", &image).unwrap()],
            warnings: vec!["Mach 0.4 : trop vite".into()],
            ..Default::default()
        };
        let html = report.to_html();
        assert!(html.contains("&lt;aile&gt; &amp; &quot;co&quot;") && !html.contains("<aile>"));
        assert!(html.contains("data:image/png;base64,iVBORw0KGgo"));
        assert!(html.contains("Mach 0,4\u{202F}: trop vite") && html.contains("<h2>Limites</h2>"));
        assert!(!html.contains("http://") && !html.contains("https://"));
        assert_eq!(html.matches("<section").count(), html.matches("</section>").count());
    }
}
