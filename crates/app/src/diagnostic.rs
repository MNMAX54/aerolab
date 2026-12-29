//! Diagnostic en clair : efforts maximaux, défauts, améliorations chiffrées. Aucune règle ne dépend d'un calcul de plus.

use crate::engine::{AeroResult, CaseInfo, Model, PolarPoint, summarize_polar, upright};
use crate::format as f;
use crate::report::StructView;
use aero_cfd::{Ground, ProbeSample};
use glam::{DVec3, Vec3};

const G: f64 = 9.806_65;
/// Marge de stabilité confortable, en part de la corde moyenne
const GOOD_MARGIN: f64 = 0.08;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    Fault,
    Watch,
    Good,
}

impl Level {
    pub fn label(self) -> &'static str {
        match self {
            Level::Fault => "Défaut",
            Level::Watch => "À surveiller",
            Level::Good => "Point fort",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Finding {
    pub level: Level,
    pub text: String,
    /// Ce qu'on peut changer, avec un chiffre quand c'est possible
    pub idea: Option<String>,
}

#[derive(Clone, Debug, Default)]
pub struct Diagnosis {
    /// Efforts maximaux : libellé, valeur
    pub maxima: Vec<(String, String)>,
    /// D'où vient la traînée : zone, valeur
    pub drag: Vec<(String, String)>,
    pub findings: Vec<Finding>,
}

pub struct Inputs<'a> {
    pub model: &'a Model,
    pub info: &'a CaseInfo,
    pub aero: &'a AeroResult,
    pub polar: &'a [PolarPoint],
    pub structure: Option<&'a StructView<'a>>,
    /// Effort moyen sur chaque élément de paroi, repère soufflerie
    pub wall: &'a [(Vec3, Vec3)],
    pub probes: &'a [ProbeSample],
    pub planform: f64,
    /// Masse réelle en ordre de vol, kg (sinon celle du calcul de structure)
    pub mass: Option<f64>,
    /// Vitesse la plus élevée prévue, m/s (sinon 1,5 fois la vitesse d'essai)
    pub top_speed: Option<f64>,
}

/// Incidence où `value` atteint `target`, par interpolation entre les points de la polaire.
fn angle_where(points: &[PolarPoint], value: impl Fn(&PolarPoint) -> f64, target: f64) -> Option<f64> {
    points.windows(2).find_map(|w| {
        let (a, b) = (value(&w[0]) - target, value(&w[1]) - target);
        (a * b <= 0.0 && a != b).then(|| w[0].angle + (w[1].angle - w[0].angle) * a / (a - b))
    })
}

fn deg(a: f64) -> String {
    f::unit(f::num(a, 1), "°")
}
fn newtons(v: f64) -> String {
    f::unit(f::sig(v, 3), "N")
}
fn speed(v: f64) -> String {
    format!("{} ({} km/h)", f::unit(f::num(v, 1), "m/s"), f::num(v * 3.6, 0))
}

pub fn diagnose(i: &Inputs) -> Diagnosis {
    let mut d = Diagnosis::default();
    let (level, lo, hi) = upright(i.model, &i.info.pose);
    let place = |world: DVec3| {
        let p = level.to_world(i.info.pose.to_local(world));
        let side = p.y - 0.5 * (lo.y + hi.y);
        let side = match side.abs() {
            s if s < 0.03 * (hi.y - lo.y) => "sur l'axe".to_string(),
            s => format!("à {} {} de l'axe", f::length(s), if side > 0.0 { "à droite" } else { "à gauche" }),
        };
        format!("à {} du nez, {side}", f::length(p.x - lo.x))
    };
    let flying = i.info.air.ground == Ground::None && i.polar.len() >= 3;
    let mass = i.mass.or(i.structure.map(|s| s.result.fem.mass)).filter(|m| *m > 0.0);
    let flow = &i.info.flow;
    let top = i.top_speed.unwrap_or(1.5 * flow.speed).max(flow.speed);
    let pressure = |v: f64| 0.5 * flow.fluid.density * v * v * i.aero.reference.area;
    let summary = summarize_polar(i.polar);
    let cz_max = i.polar.iter().map(|p| p.coefficients.cz).fold(i.aero.coefficients.cz, f64::max);
    let cx_min = i.polar.iter().map(|p| p.coefficients.cx).fold(i.aero.coefficients.cx, f64::min);

    // --- efforts maximaux
    let mut push = |label: &str, value: String| d.maxima.push((label.into(), value));
    push("Vitesse maximale étudiée", speed(top));
    push("Traînée à cette vitesse", newtons(pressure(top) * cx_min.max(0.0)));
    // rapport entre l'effort le plus dur et celui de l'essai : ressource à fond en vol, simple V² sinon
    let mut worst = (top / flow.speed).powi(2);
    if flying && cz_max > 0.0 {
        let lift = pressure(top) * cz_max;
        push("Portance maximale (nez cabré à fond à cette vitesse)", newtons(lift));
        if let Some(m) = mass {
            push("Soit un facteur de charge de", format!("{} fois le poids", f::num(lift / (m * G), 1)));
        }
        if i.aero.force.z > 0.05 * lift {
            worst = lift / i.aero.force.z;
        }
    }
    if let Some(s) = i.structure {
        let (c, material) = (s.combined, &s.result.settings.material);
        let layers = material.layer_strength();
        let strength = material.yield_strength * layers;
        let stress = f64::from(c.max_von_mises) * worst;
        let safety = strength / stress.max(1e-9);
        let at = i.model.display.positions.get(c.max_von_mises_at).map(|p| place(i.info.pose.to_world(*p)));
        let at = at.unwrap_or_default();
        push("Contrainte maximale dans ce cas", format!("{}, {at}", f::si(stress, "Pa")));
        push("Flèche maximale dans ce cas", f::length(f64::from(c.max_displacement) * worst));
        let note = if layers < 1.0 {
            format!(" (résistance entre couches : {} % du matériau)", f::num(100.0 * layers, 0))
        } else {
            String::new()
        };
        let shown = if safety > 100.0 { "plus de 100".into() } else { f::sig(safety, 2) };
        push("Coefficient de sécurité dans ce cas", format!("{shown}{note}"));
        if let (true, Some(m), true) = (flying, mass, i.aero.force.z > 0.0) {
            let n = safety * worst * i.aero.force.z / (m * G) / 1.5;
            push("Facteur de charge à ne pas dépasser (marge 1,5)", if n > 50.0 { "plus de 50".into() } else { f::num(n, 1) });
        }
        let rough = s.result.is_rough();
        let thicker = format!("Renforce {at} : paroi plus épaisse, nervure ou longeron, congé dans l'angle.");
        d.findings.push(match safety {
            s if s < 1.0 => Finding { level: Level::Fault, text: format!("Ça casse dans le cas le plus dur : la contrainte dépasse {} fois ce que la matière supporte.", f::num(1.0 / s, 1)), idea: Some(thicker) },
            s if s < 2.0 => Finding { level: Level::Watch, text: format!("Peu de marge dans le cas le plus dur : coefficient de sécurité de {}.", f::num(s, 1)), idea: Some(thicker) },
            s if s < 15.0 => Finding { level: Level::Good, text: format!("La structure encaisse le cas le plus dur, avec un coefficient de sécurité de {}.", f::num(s, 1)), idea: None },
            _ if rough => Finding { level: Level::Watch, text: "La structure semble loin de sa limite, mais ses parois sont trop fines pour que ce calcul en soit sûr.".into(), idea: Some("Teste à part la pièce la plus fine, ou celle que l'image montre comme point faible, avant d'alléger quoi que ce soit.".into()) },
            _ => Finding { level: Level::Good, text: "La structure est très loin de sa limite, même dans le cas le plus dur.".into(), idea: Some("Tu peux alléger : peau plus mince ou moins de remplissage là où la contrainte reste claire sur l'image, puis refaire l'essai.".into()) },
        });
        let bend = f64::from(c.max_displacement) * worst / (hi - lo).max_element();
        if bend > 0.02 {
            d.findings.push(Finding { level: Level::Watch, text: format!("L'objet est souple : il fléchit de {} % de sa taille dans le cas le plus dur, ce qui change sa forme donc ses efforts.", f::num(100.0 * bend, 1)), idea: Some("Raidis avec un longeron ou un tube carbone dans le sens de la longueur.".into()) });
        }
        if rough {
            d.findings.push(Finding {
                level: Level::Watch,
                text: "Des parois sont plus fines que les éléments du calcul : contraintes et flèche sont approchées.".into(),
                idea: Some("Refais le calcul de structure avec --finesse fin, ou isole la pièce qui t'inquiète.".into()),
            });
        }
    }

    // --- d'où vient la traînée
    let (length, half) = (hi.x - lo.x, 0.5 * (hi.y - lo.y));
    let zones = ["Avant (premier quart)", "Milieu", "Arrière (dernier quart)"];
    let mut along = [0.0; 3];
    let mut wings = 0.0;
    for (p, force) in i.wall {
        let q = level.to_world(i.info.pose.to_local(p.as_dvec3()));
        let x = (q.x - lo.x) / length;
        along[if x < 0.25 {
            0
        } else if x < 0.75 {
            1
        } else {
            2
        }] += f64::from(force.x);
        if (q.y - 0.5 * (lo.y + hi.y)).abs() > 0.2 * half {
            wings += f64::from(force.x);
        }
    }
    let total: f64 = along.iter().sum();
    if total > 0.0 {
        let share = |v: f64| format!("{} ({} %)", newtons(v), f::num(100.0 * v / total, 0));
        d.drag.extend(zones.iter().zip(along).map(|(z, v)| (z.to_string(), share(v))));
        if 2.0 * half > 0.8 * length {
            d.drag.push(("Partie centrale (20 % de l'envergure)".into(), share(total - wings)));
            d.drag.push(("Ailes".into(), share(wings)));
        }
    }

    // --- air décollé : le frottement y est dirigé contre le vent
    let mesh = i.model.display.transformed(&i.info.pose.matrix());
    let (mut wet, mut detached, mut center) = (0.0, 0.0, DVec3::ZERO);
    if i.probes.len() == mesh.positions.len() {
        for (t, tri) in mesh.triangles.iter().enumerate() {
            let a = mesh.area_vector(t);
            let size = f64::from(a.length());
            let flow: f32 = tri.iter().map(|&v| i.probes[v as usize][1]).sum();
            // faces tournées vers l'avant ou l'arrière, et cavités sans écoulement : hors sujet
            if a.x.abs() > 0.8 * a.length() || flow == 0.0 {
                continue;
            }
            wet += size;
            if flow < 0.0 {
                detached += size;
                center += tri.iter().map(|&v| mesh.positions[v as usize].as_dvec3()).sum::<DVec3>() * (size / 3.0);
            }
        }
    }
    let share = detached / f64::max(wet, 1e-12);
    if wet > 0.0 {
        d.findings.push(if share > 0.05 {
            Finding {
                level: if share > 0.2 { Level::Fault } else { Level::Watch },
                text: format!("L'air décolle sur {} % de la surface, en moyenne {}.", f::num(100.0 * share, 0), place(center / detached)),
                idea: Some("Adoucis la forme juste en amont de cette zone : arrière plus long et effilé, arête arrondie, raccord progressif (12° de pente au plus vers l'arrière).".into()),
            }
        } else {
            Finding { level: Level::Good, text: "L'air suit bien la surface : presque aucun décollement à cette incidence.".into(), idea: None }
        });
    }

    if flying {
        flight(i, &mut d, &summary, mass, cz_max, cx_min, along, total);
    } else if i.info.air.ground != Ground::None {
        let lift = i.aero.force.z * (top / flow.speed).powi(2);
        if let Some(m) = i.mass.filter(|m| lift > 0.05 * m * G) {
            d.findings.push(Finding {
                level: Level::Watch,
                text: format!(
                    "À {}, l'air soulève l'objet de {}, soit {} % de son poids.",
                    speed(top),
                    newtons(lift),
                    f::num(100.0 * lift / (m * G), 0)
                ),
                idea: Some("Un becquet à l'arrière et un fond plat qui remonte vers l'arrière plaquent au sol.".into()),
            });
        }
    }
    let side = i.aero.force.y.abs() / i.aero.force.length().max(1e-12);
    if i.info.pose.yaw == 0.0 && i.info.pose.roll == 0.0 && side > 0.05 && i.aero.settled {
        d.findings.push(Finding {
            level: Level::Watch,
            text: format!(
                "L'air pousse de côté avec {} alors que l'objet est face au vent : il n'est pas symétrique.",
                newtons(i.aero.force.y.abs())
            ),
            idea: Some("Vérifie qu'aucune pièce ne manque ou n'est décalée d'un côté.".into()),
        });
    }
    d.findings.sort_by_key(|f| f.level);
    d
}

/// Ce qui n'a de sens que pour un objet qui vole : porter son poids, être stable, planer.
#[expect(clippy::too_many_arguments)]
fn flight(
    i: &Inputs,
    d: &mut Diagnosis,
    summary: &crate::engine::PolarSummary,
    mass: Option<f64>,
    cz_max: f64,
    cx_min: f64,
    along: [f64; 3],
    total: f64,
) {
    let (flow, area) = (&i.info.flow, i.aero.reference.area);
    let mut cruise = None;
    if let Some(m) = mass {
        let need = m * G / (flow.dynamic_pressure() * area);
        let slowest = (2.0 * m * G / (flow.fluid.density * area * cz_max.max(1e-6))).sqrt();
        let tested = if summary.stall.is_some() { "au décrochage" } else { "à la plus forte incidence essayée" };
        d.maxima.push(("Vitesse minimale de vol".into(), format!("{} {tested}", speed(slowest))));
        cruise = angle_where(i.polar, |p| p.coefficients.cz, need);
        d.findings.push(match cruise {
            Some(a) => Finding {
                level: if a > 8.0 { Level::Watch } else { Level::Good },
                text: format!(
                    "Il porte ses {} à {} avec {} d'incidence.",
                    f::unit(f::sig(m, 3), "kg"),
                    speed(flow.speed),
                    deg(a)
                ),
                idea: (a > 8.0).then(|| {
                    format!(
                        "Vole plus vite, allège, ou agrandis l'aile : {} % de surface en plus ramènerait l'incidence vers 5°.",
                        f::num(100.0 * (a / 5.0 - 1.0), 0)
                    )
                }),
            },
            None if need > cz_max => Finding {
                level: Level::Fault,
                text: format!(
                    "Il ne porte pas ses {} à {} : il lui faut au moins {}.",
                    f::unit(f::sig(m, 3), "kg"),
                    speed(flow.speed),
                    speed(slowest)
                ),
                idea: Some(format!(
                    "Vole plus vite, ou multiplie la surface de l'aile par {}.",
                    f::num(need / cz_max.max(1e-6), 1)
                )),
            },
            None => Finding {
                level: Level::Good,
                text: "Il porte largement son poids à cette vitesse, même à la plus faible incidence essayée.".into(),
                idea: None,
            },
        });
    }
    let (_, lo, hi) = upright(i.model, &i.info.pose);
    let chord = i.planform / (hi.y - lo.y).max(1e-9);
    if let Some(neutral) = summary.neutral_point {
        let cg = i.polar[0].cg;
        let margin = (neutral - cg) / chord;
        let target = neutral - GOOD_MARGIN * chord;
        let shift = f::length((cg - target).abs());
        let percent = f::num(100.0 * margin, 1);
        let goal = format!(
            "Avance le centre de gravité de {shift} (à {} du nez) pour une marge de 8 % : batterie ou lest vers l'avant.",
            f::length(target)
        );
        d.findings.push(match margin {
            m if m < 0.0 => Finding { level: Level::Fault, text: format!("Instable en tangage : le centre de gravité est derrière le foyer (marge de {percent} % de la corde)."), idea: Some(goal) },
            m if m < 0.05 => Finding { level: Level::Watch, text: format!("Stable, mais de peu : marge de {percent} % de la corde. Un léger écart de centrage suffit à le rendre instable."), idea: Some(goal) },
            m if m < 0.25 => Finding { level: Level::Good, text: format!("Stable en tangage, avec une marge de {percent} % de la corde."), idea: None },
            _ => Finding { level: Level::Watch, text: format!("Très stable (marge de {percent} % de la corde) : lourd à piloter, et plus de traînée pour le tenir en équilibre."), idea: Some(format!("Recule le centre de gravité vers {} du nez.", f::length(neutral - 0.15 * chord))) },
        });
    }
    if let (Some(balance), Some(cruise)) = (angle_where(i.polar, |p| p.coefficients.cm, 0.0), cruise)
        && (balance - cruise).abs() > 1.5
    {
        let hand = if balance < cruise { "à cabrer" } else { "à piquer" };
        d.findings.push(Finding { level: Level::Watch, text: format!("Gouvernes au neutre, il se cale à {} d'incidence alors qu'il lui en faut {} : il faudra tenir de la gouverne {hand}.", deg(balance), deg(cruise)), idea: Some("Intègre ce calage à la forme (bord de fuite légèrement relevé ou rabaissé, calage de l'empennage) pour voler gouvernes au neutre.".into()) });
    }
    if let Some((angle, glide)) = summary.best_glide {
        let zones = ["l'avant", "le milieu", "l'arrière"];
        let worst = (0..3).max_by(|&a, &b| along[a].total_cmp(&along[b])).unwrap_or(1);
        let share = f::num(100.0 * along[worst] / total.max(1e-12), 0);
        d.findings.push(if cx_min > 0.035 {
            Finding { level: Level::Watch, text: format!("Traînée élevée pour une aile : Cx minimal de {}, finesse maximale de {} à {}.", f::num(cx_min, 3), f::num(glide, 1), deg(angle)), idea: Some(format!("Elle se fait surtout sur {} de la longueur ({share} %) : bouche les joints, ponce la surface, arrondis les raccords et affine le bord de fuite. Le calcul la surestime un peu : compare des versions entre elles plutôt que la valeur brute.", zones[worst])) }
        } else {
            Finding { level: Level::Good, text: format!("Forme fine : finesse maximale de {} à {} d'incidence.", f::num(glide, 1), deg(angle)), idea: None }
        });
    }
    if let (Some(stall), Some(c)) = (summary.stall, cruise)
        && stall - c < 4.0
    {
        d.findings.push(Finding {
            level: Level::Fault,
            text: format!("Il vole trop près du décrochage : {} d'écart seulement.", deg(stall - c)),
            idea: Some("Vole plus vite ou allège ; arrondis davantage le bord d'attaque.".into()),
        });
    }
}

impl Diagnosis {
    pub fn to_json(&self) -> serde_json::Value {
        let table = |rows: &[(String, String)]| {
            rows.iter().map(|(l, v)| (l.clone(), v.clone().into())).collect::<serde_json::Map<_, _>>()
        };
        serde_json::json!({
            "efforts_maximaux": table(&self.maxima),
            "origine_trainee": table(&self.drag),
            "constats": self.findings.iter().map(|x| serde_json::json!({
                "niveau": x.level.label(), "constat": x.text, "amelioration": x.idea,
            })).collect::<Vec<_>>(),
        })
    }

    /// Sections de texte pour la console.
    pub fn print(&self) {
        let title = |t: &str| println!("\n{}", f::typo(t));
        if !self.maxima.is_empty() {
            title("EFFORTS MAXIMAUX");
            self.maxima.iter().for_each(|(l, v)| println!("  {} : {}", f::typo(l), f::typo(v)));
        }
        if !self.drag.is_empty() {
            title("D'OÙ VIENT LA TRAÎNÉE");
            self.drag.iter().for_each(|(l, v)| println!("  {} : {}", f::typo(l), f::typo(v)));
        }
        title("DIAGNOSTIC");
        for x in &self.findings {
            println!("  [{}] {}", x.level.label(), f::typo(&x.text));
            if let Some(idea) = &x.idea {
                println!("      Amélioration : {}", f::typo(idea));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use aero_cfd::Coefficients;

    fn point(angle: f64) -> PolarPoint {
        let coefficients = Coefficients { cz: 0.06 * angle, ..Default::default() };
        PolarPoint { angle, coefficients, ci: DVec3::ZERO, force: DVec3::ZERO, cg: 0.3, length: 1.0 }
    }

    #[test]
    fn angle_is_interpolated_between_polar_points() {
        let polar: Vec<_> = [-4.0, 0.0, 4.0, 8.0].map(point).into();
        assert!((angle_where(&polar, |p| p.coefficients.cz, 0.36).unwrap() - 6.0).abs() < 1e-9);
        assert!(angle_where(&polar, |p| p.coefficients.cz, 0.6).is_none());
    }

    #[test]
    fn faults_come_first() {
        assert!(Level::Fault < Level::Watch && Level::Watch < Level::Good);
    }
}
