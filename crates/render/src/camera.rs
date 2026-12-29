//! Caméra orbitale (Z vertical).

use aero_geom::Aabb;
use glam::{Mat4, Vec2, Vec3, Vec4};
use std::f32::consts::{FRAC_PI_2, PI, TAU};

/// Plans de coupe en multiples de `distance`. En orthographique, la vue commence derrière l'œil pour ne pas trancher l'objet
/// quand on zoome.
const NEAR: f32 = 0.004;
const FAR: f32 = 4000.0;
const ORTHO_BACK: f32 = 100.0;
const ORTHO_FAR: f32 = 400.0;
const DISTANCE_RANGE: (f32, f32) = (1e-4, 1e6);
const ORBIT_SPEED: f32 = 0.0075;
/// Part de la vue occupée par un objet cadré.
const FRAME_FILL: f32 = 0.82;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    pub target: Vec3,
    pub distance: f32,
    /// Azimut en radians : 0 = caméra placée du côté -Y (vent de gauche à droite), positif en tournant autour de +Z.
    pub yaw: f32,
    /// Élévation en radians, -π/2..π/2, positive au-dessus de l'horizon.
    pub pitch: f32,
    pub fov_y: f32,
    pub orthographic: bool,
}

impl Default for Camera {
    fn default() -> Self {
        Self { target: Vec3::ZERO, distance: 3.0, yaw: -0.6, pitch: 0.35, fov_y: 0.7, orthographic: false }
    }
}

impl Camera {
    /// Repère de la caméra dans le monde : droite, haut, avant (défini même à la verticale).
    pub fn axes(&self) -> (Vec3, Vec3, Vec3) {
        let (sin_yaw, cos_yaw) = finite(self.yaw, 0.0).sin_cos();
        let (sin_pitch, cos_pitch) = finite(self.pitch, 0.0).sin_cos();
        let right = Vec3::new(cos_yaw, sin_yaw, 0.0);
        let forward = Vec3::new(-sin_yaw * cos_pitch, cos_yaw * cos_pitch, -sin_pitch);
        (right, right.cross(forward), forward)
    }

    pub fn eye(&self) -> Vec3 {
        self.center() - self.axes().2 * self.radius()
    }

    pub fn view(&self) -> Mat4 {
        let (right, up, forward) = self.axes();
        let eye = self.eye();
        Mat4::from_cols(
            Vec4::new(right.x, up.x, -forward.x, 0.0),
            Vec4::new(right.y, up.y, -forward.y, 0.0),
            Vec4::new(right.z, up.z, -forward.z, 0.0),
            Vec4::new(-right.dot(eye), -up.dot(eye), forward.dot(eye), 1.0),
        )
    }

    /// Profondeur wgpu (0..1), plans proche et lointain déduits de `distance`.
    pub fn projection(&self, aspect: f32) -> Mat4 {
        let (tan_x, tan_y) = self.half_tangents(aspect);
        let d = self.radius();
        if self.orthographic {
            let (near, far) = (-ORTHO_BACK * d, ORTHO_FAR * d);
            let depth = 1.0 / (far - near);
            Mat4::from_cols(
                Vec4::new(1.0 / (tan_x * d), 0.0, 0.0, 0.0),
                Vec4::new(0.0, 1.0 / (tan_y * d), 0.0, 0.0),
                Vec4::new(0.0, 0.0, -depth, 0.0),
                Vec4::new(0.0, 0.0, -near * depth, 1.0),
            )
        } else {
            let (near, far) = (NEAR * d, FAR * d);
            let depth = far / (near - far);
            Mat4::from_cols(
                Vec4::new(1.0 / tan_x, 0.0, 0.0, 0.0),
                Vec4::new(0.0, 1.0 / tan_y, 0.0, 0.0),
                Vec4::new(0.0, 0.0, depth, -1.0),
                Vec4::new(0.0, 0.0, near * depth, 0.0),
            )
        }
    }

    pub fn view_projection(&self, aspect: f32) -> Mat4 {
        self.projection(aspect) * self.view()
    }

    /// Rayon monde passant par un point de la vue ; `ndc` dans [-1, 1]², y vers le haut. Renvoie (origine, direction unitaire).
    pub fn ray(&self, ndc: Vec2, aspect: f32) -> (Vec3, Vec3) {
        let (right, up, forward) = self.axes();
        let (tan_x, tan_y) = self.half_tangents(aspect);
        let across = right * (ndc.x * tan_x) + up * (ndc.y * tan_y);
        if self.orthographic {
            let d = self.radius();
            (self.eye() + (across - forward * ORTHO_BACK) * d, forward)
        } else {
            (self.eye(), (forward + across).normalize())
        }
    }

    /// Projette un point monde ; `None` s'il est derrière la caméra. Résultat en NDC (y vers le haut).
    pub fn project(&self, p: Vec3, aspect: f32) -> Option<Vec2> {
        let (right, up, forward) = self.axes();
        let (tan_x, tan_y) = self.half_tangents(aspect);
        let d = self.radius();
        let v = p - self.eye();
        let depth = v.dot(forward);
        let (scale, nearest) = if self.orthographic { (d, -ORTHO_BACK * d) } else { (depth, NEAR * d) };
        (depth > nearest).then(|| Vec2::new(v.dot(right) / (tan_x * scale), v.dot(up) / (tan_y * scale)))
    }

    /// Glisser d'orbite, en pixels (y vers le bas, comme la souris).
    pub fn orbit(&mut self, delta: Vec2) {
        if !delta.is_finite() {
            return;
        }
        self.yaw = (finite(self.yaw, 0.0) - delta.x * ORBIT_SPEED + PI).rem_euclid(TAU) - PI;
        self.pitch = (finite(self.pitch, 0.0) + delta.y * ORBIT_SPEED).clamp(-FRAC_PI_2, FRAC_PI_2);
    }

    /// Glisser latéral, en pixels, pour une vue de `height` pixels de haut.
    pub fn pan(&mut self, delta: Vec2, height: f32) {
        if !delta.is_finite() || height.is_nan() || height < 1.0 {
            return;
        }
        let (right, up, _) = self.axes();
        let metres_per_pixel = 2.0 * self.radius() * self.half_tangents(1.0).1 / height;
        self.target = self.center() + (up * delta.y - right * delta.x) * metres_per_pixel;
    }

    /// `factor` > 1 rapproche ; `toward` : point monde vers lequel zoomer (sous le curseur), qui reste immobile à l'écran.
    pub fn zoom(&mut self, factor: f32, toward: Option<Vec3>) {
        if !(factor.is_finite() && factor > 0.0) {
            return;
        }
        let before = self.radius();
        self.distance = (before / factor).clamp(DISTANCE_RANGE.0, DISTANCE_RANGE.1);
        // Homothétie de centre `toward` : l'œil et la cible s'en rapprochent dans le même rapport, sa projection ne bouge pas.
        if let Some(point) = toward.filter(|p| p.is_finite()) {
            self.target = point + (self.center() - point) * (self.distance / before);
        }
    }

    /// Cadre une boîte sans changer l'orientation.
    pub fn frame(&mut self, bounds: Aabb, aspect: f32) {
        if bounds.is_empty() || !bounds.diagonal().is_finite() {
            return;
        }
        let (right, up, forward) = self.axes();
        let (tan_x, tan_y) = self.half_tangents(aspect);
        let half = bounds.size() * 0.5;
        // Plus petite distance qui garde les huit coins dans la pyramide de vue.
        let fit = (0..8)
            .map(|i| {
                let sign = |bit: u32| if i >> bit & 1 == 1 { 1.0 } else { -1.0 };
                let corner = half * Vec3::new(sign(0), sign(1), sign(2));
                let span = (corner.dot(right).abs() / tan_x).max(corner.dot(up).abs() / tan_y) / FRAME_FILL;
                if self.orthographic { span } else { span - corner.dot(forward) }
            })
            .fold(0.0, f32::max);
        self.target = bounds.center();
        self.distance = if fit > 0.0 { fit.clamp(DISTANCE_RANGE.0, DISTANCE_RANGE.1) } else { self.radius() };
    }

    /// Tangentes des demi-angles de vue, horizontale et verticale.
    pub(crate) fn half_tangents(&self, aspect: f32) -> (f32, f32) {
        let tan_y = (finite(self.fov_y, 0.7).clamp(0.02, 2.8) * 0.5).tan();
        (tan_y * finite(aspect, 1.0).clamp(1e-3, 1e3), tan_y)
    }

    /// `distance` ramenée dans des bornes calculables.
    pub(crate) fn radius(&self) -> f32 {
        finite(self.distance, 3.0).clamp(DISTANCE_RANGE.0, DISTANCE_RANGE.1)
    }

    fn center(&self) -> Vec3 {
        if self.target.is_finite() { self.target } else { Vec3::ZERO }
    }
}

fn finite(value: f32, fallback: f32) -> f32 {
    if value.is_finite() { value } else { fallback }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cameras() -> Vec<Camera> {
        let mut all = Vec::new();
        for orthographic in [false, true] {
            for (yaw, pitch) in [(0.0, 0.0), (-0.6, 0.35), (2.4, -0.9), (1.0, FRAC_PI_2), (-3.0, -FRAC_PI_2)] {
                for (distance, target) in
                    [(0.03, Vec3::new(0.01, 0.0, 0.02)), (3.0, Vec3::ZERO), (120.0, Vec3::new(10.0, -25.0, 8.0))]
                {
                    all.push(Camera { target, distance, yaw, pitch, fov_y: 0.7, orthographic });
                }
            }
        }
        all
    }

    #[test]
    fn ray_and_project_are_inverses() {
        for camera in cameras() {
            for ndc in [Vec2::ZERO, Vec2::new(0.9, -0.7), Vec2::new(-0.35, 0.98), Vec2::new(-1.0, -1.0)] {
                let (origin, direction) = camera.ray(ndc, 1.6);
                assert!((direction.length() - 1.0).abs() < 1e-5);
                let start = if camera.orthographic { ORTHO_BACK } else { 0.0 };
                for depth in [0.4, 1.0, 5.0] {
                    let p = origin + direction * ((start + depth) * camera.distance);
                    let back = camera.project(p, 1.6).expect("point devant la caméra");
                    assert!((back - ndc).length() < 2e-3, "{camera:?} {ndc} -> {back}");
                }
            }
        }
    }

    #[test]
    fn matrix_agrees_with_project() {
        for camera in cameras() {
            let m = camera.view_projection(1.6);
            for offset in [Vec3::ZERO, Vec3::new(0.2, -0.1, 0.15), Vec3::new(-0.3, 0.25, -0.2)] {
                let p = camera.target + offset * camera.distance;
                let clip = m * p.extend(1.0);
                let ndc = clip.truncate() / clip.w;
                assert!((0.0..=1.0).contains(&ndc.z), "profondeur {}", ndc.z);
                assert!((camera.project(p, 1.6).unwrap() - ndc.truncate()).length() < 1e-3);
            }
        }
    }

    #[test]
    fn default_view_shows_the_wind_going_right() {
        let camera = Camera { yaw: 0.0, ..Camera::default() };
        assert!(camera.eye().y < 0.0);
        assert!(camera.project(Vec3::X, 1.5).unwrap().x > 0.0);
        assert!(camera.project(Vec3::Z, 1.5).unwrap().y > 0.0);
        // Un azimut positif tourne l'œil autour de +Z (de -Y vers +X).
        assert!(Camera { yaw: 0.3, ..camera }.eye().x > 0.0);
    }

    #[test]
    fn nothing_is_projected_from_behind() {
        let camera = Camera::default();
        assert_eq!(camera.project(camera.eye() - camera.axes().2, 1.0), None);
    }

    #[test]
    fn zoom_keeps_the_point_under_the_cursor() {
        for mut camera in cameras() {
            let point = camera.target + Vec3::new(0.2, 0.15, -0.1) * camera.distance;
            let before = camera.project(point, 1.3).unwrap();
            camera.zoom(1.7, Some(point));
            camera.zoom(0.8, Some(point));
            assert!((camera.project(point, 1.3).unwrap() - before).length() < 1e-3);
        }
    }

    #[test]
    fn pan_follows_the_mouse() {
        for mut camera in cameras() {
            let (point, height) = (camera.target, 800.0);
            camera.pan(Vec2::new(80.0, 40.0), height);
            let moved = camera.project(point, 1.0).unwrap() * height * 0.5;
            assert!((moved - Vec2::new(80.0, -40.0)).length() < 0.05, "{moved}");
        }
    }

    #[test]
    fn framing_contains_the_box_and_fills_the_view() {
        let bounds = Aabb { min: Vec3::new(-4.0, -6.0, 0.0), max: Vec3::new(5.0, 6.0, 2.5) };
        for mut camera in cameras() {
            for aspect in [0.5, 1.0, 2.2] {
                camera.frame(bounds, aspect);
                let reach = (0..8)
                    .map(|i| {
                        let pick = |bit: u32, lo: f32, hi: f32| if i >> bit & 1 == 1 { hi } else { lo };
                        let (a, b) = (bounds.min, bounds.max);
                        let corner = Vec3::new(pick(0, a.x, b.x), pick(1, a.y, b.y), pick(2, a.z, b.z));
                        camera.project(corner, aspect).unwrap().abs().max_element()
                    })
                    .fold(0.0, f32::max);
                assert!((reach - FRAME_FILL).abs() < 1e-3, "{reach}");
            }
        }
    }

    #[test]
    fn nonsense_never_reaches_the_matrices() {
        let mut camera = Camera {
            target: Vec3::NAN,
            distance: f32::NAN,
            yaw: f32::INFINITY,
            pitch: f32::NAN,
            fov_y: 0.0,
            orthographic: false,
        };
        camera.orbit(Vec2::splat(f32::NAN));
        camera.pan(Vec2::ONE, 0.0);
        camera.zoom(0.0, None);
        camera.frame(Aabb::EMPTY, f32::NAN);
        assert!(camera.view_projection(f32::NAN).is_finite());
        for _ in 0..200 {
            camera.zoom(3.0, Some(Vec3::ONE));
        }
        assert!(camera.view_projection(1.0).is_finite() && camera.distance > 0.0);
    }
}
