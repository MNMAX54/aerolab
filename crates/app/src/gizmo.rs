//! Poignées de déplacement et de rotation, dessinées par-dessus la vue 3D à taille constante à l'écran.

use crate::format as f;
use crate::placement::{Axis, Pose, wrap_degrees};
use crate::ui::theme;
use aero_render::Camera;
use egui::{Align2, Color32, Painter, Pos2, Rect, Stroke, pos2, vec2};
use glam::{DVec3, Vec2, Vec3};

/// Caméra et rectangle d'écran (points egui) : passage monde <-> écran.
#[derive(Clone, Copy)]
pub struct View {
    pub camera: Camera,
    pub rect: Rect,
}

impl View {
    pub fn aspect(&self) -> f32 {
        self.rect.width() / self.rect.height().max(1.0)
    }
    pub fn to_screen(&self, p: DVec3) -> Option<Pos2> {
        let ndc = self.camera.project(p.as_vec3(), self.aspect())?;
        let c = self.rect.center();
        Some(pos2(c.x + ndc.x * self.rect.width() * 0.5, c.y - ndc.y * self.rect.height() * 0.5))
    }
    pub fn ray(&self, p: Pos2) -> (Vec3, Vec3) {
        let d = p - self.rect.center();
        self.camera.ray(Vec2::new(2.0 * d.x / self.rect.width(), -2.0 * d.y / self.rect.height()), self.aspect())
    }
    /// Longueur monde d'un point d'écran à la profondeur de `at`.
    pub fn world_per_point(&self, at: DVec3) -> f64 {
        let d = if self.camera.orthographic { self.camera.distance } else { (at.as_vec3() - self.camera.eye()).length() };
        f64::from(2.0 * (self.camera.fov_y * 0.5).tan() * d / self.rect.height().max(1.0))
    }
    /// Direction du point vers l'œil.
    fn toward_eye(&self, at: DVec3) -> DVec3 {
        if self.camera.orthographic {
            (self.camera.eye() - self.camera.target).as_dvec3().normalize_or(DVec3::Z)
        } else {
            (self.camera.eye().as_dvec3() - at).normalize_or(DVec3::Z)
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Handle {
    Move(Axis),
    Turn(Axis),
}

impl Handle {
    fn axis(self) -> Axis {
        match self {
            Handle::Move(a) | Handle::Turn(a) => a,
        }
    }
    pub fn hint(self) -> &'static str {
        match self {
            Handle::Move(Axis::X) => "Avancer ou reculer",
            Handle::Move(Axis::Y) => "Décaler sur le côté",
            Handle::Move(Axis::Z) => "Monter ou descendre",
            Handle::Turn(Axis::X) => "Roulis",
            Handle::Turn(Axis::Y) => "Incidence",
            Handle::Turn(Axis::Z) => "Dérapage",
        }
    }
}

const RING: f64 = 82.0;
const ARROW: (f64, f64) = (24.0, 118.0);
const PICK: f32 = 8.0;
const SEGMENTS: usize = 72;

pub struct Drag {
    pub handle: Handle,
    start: Pose,
    /// Déplacement (m) ou angle (degrés) au début, puis dernière valeur vue
    last: f64,
    origin: f64,
    total: f64,
    pointer: Pos2,
}

#[derive(Default)]
pub struct Gizmo {
    pub hover: Option<Handle>,
    pub drag: Option<Drag>,
}

/// Deux axes du plan perpendiculaire à `axis`, dans le sens direct.
fn plane(axis: Axis) -> (DVec3, DVec3) {
    match axis {
        Axis::X => (DVec3::Y, DVec3::Z),
        Axis::Y => (DVec3::Z, DVec3::X),
        Axis::Z => (DVec3::X, DVec3::Y),
    }
}

/// Abscisse, sur l'axe passant par `center`, du point le plus proche du rayon.
fn along_axis(view: &View, center: DVec3, axis: DVec3, p: Pos2) -> Option<f64> {
    let (o, d) = view.ray(p);
    let (o, d) = (o.as_dvec3(), d.as_dvec3());
    let b = axis.dot(d);
    let det = 1.0 - b * b;
    let w = center - o;
    (det > 1e-4).then(|| (b * d.dot(w) - axis.dot(w)) / det)
}

/// Angle (degrés) du pointeur autour de l'anneau.
fn around_axis(view: &View, center: DVec3, axis: Axis, p: Pos2, grabbed: Pos2) -> f64 {
    let n = axis.unit();
    let (o, d) = view.ray(p);
    let (o, d) = (o.as_dvec3(), d.as_dvec3());
    let facing = n.dot(d);
    if facing.abs() > 0.18 {
        let hit = o + d * (n.dot(center - o) / facing) - center;
        let (u, v) = plane(axis);
        return hit.dot(v).atan2(hit.dot(u)).to_degrees();
    }
    // anneau vu par la tranche : on suit la tangente à l'écran, un rayon d'anneau valant un radian
    let tangent = n.cross(view.toward_eye(center)).normalize_or(DVec3::X);
    let a = view.to_screen(center).unwrap_or(grabbed);
    let b = view.to_screen(center + tangent * view.world_per_point(center) * RING).unwrap_or(a + vec2(1.0, 0.0));
    let t = b - a;
    f64::from((p - grabbed).dot(t) / t.length_sq().max(1.0)).to_degrees()
}

fn segment_distance(p: Pos2, a: Pos2, b: Pos2) -> f32 {
    let ab = b - a;
    let t = ((p - a).dot(ab) / ab.length_sq().max(1e-6)).clamp(0.0, 1.0);
    (p - (a + ab * t)).length()
}

struct RingPoint {
    at: Pos2,
    front: bool,
}

fn ring(view: &View, center: DVec3, axis: Axis) -> Vec<RingPoint> {
    let (u, v) = plane(axis);
    let r = RING * view.world_per_point(center);
    let eye = view.toward_eye(center);
    let edge_on = axis.unit().dot(eye).abs() > 0.985;
    (0..=SEGMENTS)
        .filter_map(|i| {
            let t = i as f64 / SEGMENTS as f64 * std::f64::consts::TAU;
            let dir = u * t.cos() + v * t.sin();
            Some(RingPoint { at: view.to_screen(center + dir * r)?, front: edge_on || dir.dot(eye) > -0.02 })
        })
        .collect()
}

fn arrow(view: &View, center: DVec3, axis: Axis) -> Option<(Pos2, Pos2)> {
    let k = view.world_per_point(center);
    let a = view.to_screen(center + axis.unit() * ARROW.0 * k)?;
    let b = view.to_screen(center + axis.unit() * ARROW.1 * k)?;
    // flèche pointée vers l'œil : inutilisable, on la masque
    ((b - a).length() > 26.0).then_some((a, b))
}

impl Gizmo {
    pub fn is_dragging(&self) -> bool {
        self.drag.is_some()
    }

    pub fn pick(view: &View, center: DVec3, p: Pos2) -> Option<Handle> {
        let arrows = Axis::ALL.into_iter().filter_map(|axis| {
            let (a, b) = arrow(view, center, axis)?;
            Some((Handle::Move(axis), segment_distance(p, a, b) - 1.0))
        });
        let rings = Axis::ALL.into_iter().filter_map(|axis| {
            let pts = ring(view, center, axis);
            let d = pts.windows(2).filter(|w| w[0].front && w[1].front).map(|w| segment_distance(p, w[0].at, w[1].at));
            Some((Handle::Turn(axis), d.min_by(f32::total_cmp)?))
        });
        arrows.chain(rings).filter(|h| h.1 < PICK).min_by(|a, b| a.1.total_cmp(&b.1)).map(|h| h.0)
    }

    pub fn begin(&mut self, view: &View, pose: &Pose, handle: Handle, pointer: Pos2) {
        let origin = match handle {
            Handle::Move(axis) => along_axis(view, pose.position, axis.unit(), pointer).unwrap_or(0.0),
            Handle::Turn(axis) => around_axis(view, pose.position, axis, pointer, pointer),
        };
        self.drag = Some(Drag { handle, start: *pose, last: origin, origin, total: 0.0, pointer });
    }

    /// Placement correspondant au pointeur ; `snap` : pas de 5° ou de 1 % de la taille.
    pub fn update(&mut self, view: &View, pointer: Pos2, snap: bool, size: f64) -> Option<Pose> {
        let drag = self.drag.as_mut()?;
        let step = |v: f64, s: f64| if snap && s > 0.0 { (v / s).round() * s } else { v };
        let start = drag.start;
        match drag.handle {
            Handle::Move(axis) => {
                if let Some(v) = along_axis(view, start.position, axis.unit(), pointer) {
                    drag.total = v - drag.origin;
                }
                let mut pose = start;
                pose.position += axis.unit() * step(drag.total, 0.01 * size);
                Some(pose)
            }
            Handle::Turn(axis) => {
                let a = around_axis(view, start.position, axis, pointer, drag.pointer);
                drag.total += wrap_degrees(a - drag.last);
                drag.last = a;
                Some(start.rotated(axis, step(drag.total, 5.0)))
            }
        }
    }

    pub fn draw(&self, painter: &Painter, view: &View, center: DVec3) {
        let active = self.drag.as_ref().map(|d| d.handle).or(self.hover);
        let dragging = self.is_dragging();
        let ink = |h: Handle| {
            let c = theme::AXES[h.axis() as usize];
            match active {
                Some(a) if a == h => (Color32::WHITE, 3.0),
                Some(_) if dragging => (c.gamma_multiply(0.25), 1.5),
                _ => (c, 2.2),
            }
        };
        for axis in Axis::ALL {
            let (color, width) = ink(Handle::Turn(axis));
            for w in ring(view, center, axis).windows(2) {
                let front = w[0].front && w[1].front;
                let c = if front { color } else { color.gamma_multiply(0.22) };
                painter.line_segment([w[0].at, w[1].at], Stroke::new(if front { width } else { 1.0 }, c));
            }
        }
        for axis in Axis::ALL {
            let Some((a, b)) = arrow(view, center, axis) else { continue };
            let (color, width) = ink(Handle::Move(axis));
            let d = (b - a).normalized();
            let side = d.rot90() * 5.5;
            painter.line_segment([a, b - d * 10.0], Stroke::new(width, color));
            painter.add(egui::Shape::convex_polygon(vec![b, b - d * 14.0 + side, b - d * 14.0 - side], color, Stroke::NONE));
            if !dragging {
                painter.text(b + d * 9.0, Align2::CENTER_CENTER, axis.label(), theme::medium(11.0), color);
            }
        }
    }

    /// Lecture chiffrée pendant le geste.
    pub fn readout(&self, pose: &Pose, height: f64) -> Option<String> {
        let drag = self.drag.as_ref()?;
        let deg = |v: f64| f::unit(f::num(v, 1), "°");
        Some(match drag.handle {
            Handle::Turn(Axis::X) => format!("Roulis  {}", deg(pose.roll)),
            Handle::Turn(Axis::Y) => format!("Incidence  {}", deg(pose.pitch)),
            Handle::Turn(Axis::Z) => format!("Dérapage  {}", deg(pose.yaw)),
            Handle::Move(Axis::X) => format!("X  {}", f::length(pose.position.x)),
            Handle::Move(Axis::Y) => format!("Y  {}", f::length(pose.position.y)),
            Handle::Move(Axis::Z) => format!("Hauteur  {}", f::length(height)),
        })
    }

    /// Point visible d'une poignée, pour les tests et l'aide.
    pub fn grab_point(view: &View, center: DVec3, handle: Handle) -> Option<Pos2> {
        match handle {
            Handle::Move(axis) => arrow(view, center, axis).map(|(a, b)| a + (b - a) * 0.85),
            Handle::Turn(axis) => {
                let pts = ring(view, center, axis);
                pts.iter().filter(|p| p.front && Self::pick(view, center, p.at) == Some(handle)).map(|p| p.at).nth(2)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn view() -> View {
        View { camera: Camera::default(), rect: Rect::from_min_size(pos2(300.0, 40.0), vec2(800.0, 600.0)) }
    }

    #[test]
    fn dragging_an_arrow_follows_the_pointer() {
        let (view, pose) = (view(), Pose::new(1.0));
        for axis in Axis::ALL {
            let Some(from) = Gizmo::grab_point(&view, pose.position, Handle::Move(axis)) else { continue };
            assert_eq!(Gizmo::pick(&view, pose.position, from), Some(Handle::Move(axis)));
            let mut g = Gizmo::default();
            g.begin(&view, &pose, Handle::Move(axis), from);
            // viser exactement le point déplacé de 0,2 m le long de l'axe
            let origin = g.drag.as_ref().unwrap().origin;
            let to = view.to_screen(axis.unit() * (origin + 0.2)).unwrap();
            let moved = g.update(&view, to, false, 1.0).unwrap();
            assert!((moved.position - axis.unit() * 0.2).length() < 1e-3, "{axis:?} {}", moved.position);
        }
    }

    #[test]
    fn turning_the_y_ring_changes_incidence_and_snaps() {
        let (view, pose) = (view(), Pose::new(1.0));
        let (u, v) = plane(Axis::Y);
        let r = RING * view.world_per_point(DVec3::ZERO);
        let at = |deg: f64| view.to_screen((u * deg.to_radians().cos() + v * deg.to_radians().sin()) * r).unwrap();
        let mut g = Gizmo::default();
        g.begin(&view, &pose, Handle::Turn(Axis::Y), at(0.0));
        let mut turned = pose;
        for i in 1..=17 {
            turned = g.update(&view, at(f64::from(i)), false, 1.0).unwrap();
        }
        assert!((turned.pitch - 17.0).abs() < 0.1 && turned.yaw.abs() < 1e-6, "{turned:?}");
        assert_eq!(g.update(&view, at(17.0), true, 1.0).unwrap().pitch, 15.0);
    }
}
