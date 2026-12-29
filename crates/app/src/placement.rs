//! Taille et position de l'objet dans la soufflerie, annulables.

use aero_geom::{Aabb, TriMesh};
use glam::{Affine3A, DMat3, DQuat, DVec3, EulerRot, Vec3};

/// Unité supposée du fichier.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LengthUnit {
    Millimetre,
    Centimetre,
    Metre,
    Inch,
}

impl LengthUnit {
    pub const ALL: [LengthUnit; 4] = [Self::Millimetre, Self::Centimetre, Self::Metre, Self::Inch];

    pub fn metres(self) -> f64 {
        match self {
            Self::Millimetre => 1e-3,
            Self::Centimetre => 1e-2,
            Self::Metre => 1.0,
            Self::Inch => 0.0254,
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Self::Millimetre => "mm",
            Self::Centimetre => "cm",
            Self::Metre => "m",
            Self::Inch => "pouces",
        }
    }
    /// Un fichier STL n'a pas d'unité. Au-delà de 10, le plus grand côté est presque toujours en millimètres.
    pub fn guess(longest_side: f64) -> Self {
        if longest_side > 10.0 { Self::Millimetre } else { Self::Metre }
    }
    pub fn from_scale(scale: f64) -> Option<Self> {
        Self::ALL.into_iter().find(|u| (u.metres() / scale - 1.0).abs() < 1e-9)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    X,
    Y,
    Z,
}

impl Axis {
    pub const ALL: [Axis; 3] = [Axis::X, Axis::Y, Axis::Z];
    pub fn unit(self) -> DVec3 {
        match self {
            Axis::X => DVec3::X,
            Axis::Y => DVec3::Y,
            Axis::Z => DVec3::Z,
        }
    }
    pub fn label(self) -> &'static str {
        ["X", "Y", "Z"][self as usize]
    }
}

/// Placement complet : `monde = position + R · échelle · fichier`, le maillage étant centré sur l'origine.
///
/// `R = Rz(lacet) · Ry(incidence) · Rx(roulis) · base`. Le nez pointe vers -X : une rotation positive autour de +Y le lève.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    /// Mètres par unité du fichier
    pub scale: f64,
    /// Orientation de base, faite de quarts de tour
    pub base: DQuat,
    /// Degrés
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
    /// Centre de l'objet, m
    pub position: DVec3,
}

impl Pose {
    pub fn new(scale: f64) -> Self {
        Self { scale, base: DQuat::IDENTITY, roll: 0.0, pitch: 0.0, yaw: 0.0, position: DVec3::ZERO }
    }

    pub fn attitude(&self) -> DQuat {
        DQuat::from_rotation_z(self.yaw.to_radians())
            * DQuat::from_rotation_y(self.pitch.to_radians())
            * DQuat::from_rotation_x(self.roll.to_radians())
    }
    pub fn rotation(&self) -> DQuat {
        self.attitude() * self.base
    }
    pub fn matrix(&self) -> Affine3A {
        let m = DMat3::from_quat(self.rotation()) * self.scale;
        Affine3A::from_mat3_translation(m.as_mat3(), self.position.as_vec3())
    }
    pub fn to_world(&self, local: Vec3) -> DVec3 {
        self.position + self.rotation() * (local.as_dvec3() * self.scale)
    }
    pub fn to_local(&self, world: DVec3) -> Vec3 {
        (self.rotation().inverse() * (world - self.position) / self.scale).as_vec3()
    }

    /// Boîte englobante exacte une fois l'objet placé.
    pub fn bounds(&self, mesh: &TriMesh) -> Aabb {
        let m = self.matrix();
        Aabb::from_points(mesh.positions.iter().map(|&p| m.transform_point3(p)))
    }
    /// Hauteur du point le plus bas au-dessus de la plateforme, m.
    pub fn height(&self, mesh: &TriMesh) -> f64 {
        self.position.z + self.lowest(mesh)
    }
    fn lowest(&self, mesh: &TriMesh) -> f64 {
        let row = (self.rotation().inverse() * DVec3::Z * self.scale).as_vec3();
        let low = mesh.positions.iter().fold(f32::INFINITY, |a, p| a.min(p.dot(row)));
        if low.is_finite() { f64::from(low) } else { 0.0 }
    }
    pub fn set_height(&mut self, mesh: &TriMesh, height: f64) {
        self.position.z = height - self.lowest(mesh);
    }

    /// Applique `change` ; un objet posé sur la plateforme y reste posé.
    pub fn change_keeping_contact(&mut self, mesh: &TriMesh, change: impl FnOnce(&mut Pose)) {
        let before = self.height(mesh);
        let size = f64::from(mesh.aabb().diagonal()) * self.scale;
        let resting = before.abs() < 1e-3 * size;
        let center = self.position.z;
        let ratio = self.scale;
        change(self);
        if resting {
            self.set_height(mesh, 0.0);
        } else if self.scale != ratio {
            // changement d'échelle : la hauteur suit la taille
            self.position = DVec3::new(self.position.x, self.position.y, center) * (self.scale / ratio);
        }
    }

    pub fn quarter_turn(&mut self, axis: Axis) {
        let turned = DQuat::from_axis_angle(axis.unit(), std::f64::consts::FRAC_PI_2) * self.base;
        // on retombe exactement sur l'une des 24 orientations, sans accumuler d'erreur d'arrondi
        let m = DMat3::from_quat(turned);
        self.base = DQuat::from_mat3(&DMat3::from_cols(m.x_axis.round(), m.y_axis.round(), m.z_axis.round())).normalize();
    }

    /// Rotation supplémentaire autour d'un axe de la soufflerie (poignées), redécomposée en roulis, incidence, dérapage.
    pub fn rotated(&self, axis: Axis, degrees: f64) -> Pose {
        let q = DQuat::from_axis_angle(axis.unit(), degrees.to_radians()) * self.attitude();
        let (yaw, pitch, roll) = q.to_euler(EulerRot::ZYX);
        let tidy = |rad: f64| {
            let d = rad.to_degrees();
            if (d - d.round()).abs() < 1e-6 { d.round() + 0.0 } else { d }
        };
        Pose { roll: tidy(roll), pitch: tidy(pitch), yaw: tidy(yaw), ..*self }
    }

    /// Même objet, orienté « droit » (seulement les quarts de tour).
    pub fn upright(&self) -> Pose {
        Pose { roll: 0.0, pitch: 0.0, yaw: 0.0, ..*self }
    }
}

/// Ramène un angle dans ]-180, 180].
pub fn wrap_degrees(a: f64) -> f64 {
    let r = (a + 180.0).rem_euclid(360.0) - 180.0;
    if r == -180.0 { 180.0 } else { r }
}

/// Annuler / rétablir.
#[derive(Default)]
pub struct History {
    undo: Vec<Pose>,
    redo: Vec<Pose>,
    /// Dernier état validé
    committed: Option<Pose>,
}

impl History {
    const MAX: usize = 200;

    pub fn reset(&mut self, pose: Pose) {
        *self = Self { committed: Some(pose), ..Self::default() };
    }
    /// À appeler à la fin d'un geste : mémorise l'état précédent s'il y a eu un changement.
    pub fn commit(&mut self, pose: Pose) {
        if let Some(old) = self.committed.replace(pose)
            && old != pose
        {
            self.undo.push(old);
            if self.undo.len() > Self::MAX {
                self.undo.remove(0);
            }
            self.redo.clear();
        }
    }
    pub fn undo(&mut self) -> Option<Pose> {
        let previous = self.undo.pop()?;
        self.redo.extend(self.committed.replace(previous));
        Some(previous)
    }
    pub fn redo(&mut self) -> Option<Pose> {
        let next = self.redo.pop()?;
        self.undo.extend(self.committed.replace(next));
        Some(next)
    }
    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }
    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Objet de 2 × 1 × 0,5 dont le nez est le point (-1, 0, 0).
    fn body() -> TriMesh {
        let p = |x: f32, y: f32, z: f32| Vec3::new(x, y, z);
        TriMesh {
            positions: vec![p(-1.0, 0.0, 0.0), p(1.0, 0.5, 0.25), p(1.0, -0.5, 0.25), p(1.0, 0.0, -0.25)],
            triangles: vec![[0, 1, 2], [0, 2, 3], [0, 3, 1], [1, 3, 2]],
        }
    }

    #[test]
    fn positive_incidence_lifts_the_nose() {
        let mut pose = Pose::new(1.0);
        pose.pitch = 10.0;
        let nose = pose.to_world(Vec3::new(-1.0, 0.0, 0.0));
        assert!((nose.z - 10f64.to_radians().sin()).abs() < 1e-6, "{nose}");
        assert!(nose.x < 0.0);
        // et c'est bien une rotation positive autour de +Y
        assert!(pose.rotation().dot(DQuat::from_rotation_y(10f64.to_radians())) > 1.0 - 1e-12);
    }

    #[test]
    fn matrix_and_points_agree() {
        let pose = Pose { roll: 12.0, pitch: -7.0, yaw: 30.0, position: DVec3::new(0.3, -0.2, 1.0), ..Pose::new(0.01) };
        let p = Vec3::new(12.0, 5.0, -3.0);
        assert!((pose.matrix().transform_point3(p).as_dvec3() - pose.to_world(p)).length() < 1e-6);
        assert!((pose.to_local(pose.to_world(p)) - p).length() < 1e-4);
    }

    #[test]
    fn quarter_turns_are_exact_and_cycle() {
        for axis in Axis::ALL {
            let mut pose = Pose::new(1.0);
            for n in 1..=4 {
                pose.quarter_turn(axis);
                let m = DMat3::from_quat(pose.base);
                assert!(
                    (m - DMat3::from_axis_angle(axis.unit(), f64::from(n) * std::f64::consts::FRAC_PI_2))
                        .abs_diff_eq(DMat3::ZERO, 1e-12)
                );
            }
        }
        // demi-tour sur Z : un nez vers +X revient face au vent
        let mut pose = Pose::new(1.0);
        pose.quarter_turn(Axis::Z);
        pose.quarter_turn(Axis::Z);
        assert!((pose.to_world(Vec3::X) + DVec3::X).length() < 1e-9);
    }

    #[test]
    fn gizmo_rotation_changes_only_the_matching_angle() {
        let pose = Pose { pitch: 5.0, ..Pose::new(1.0) };
        let turned = pose.rotated(Axis::Y, 10.0);
        assert!((turned.pitch - 15.0).abs() < 1e-6 && turned.roll.abs() < 1e-6 && turned.yaw.abs() < 1e-6);
        // cas général : l'orientation finale est bien la composition des deux rotations
        let pose = Pose { roll: 20.0, pitch: 5.0, yaw: -40.0, ..Pose::new(1.0) };
        let expected = DQuat::from_rotation_x(0.3) * pose.rotation();
        assert!(pose.rotated(Axis::X, 0.3f64.to_degrees()).rotation().dot(expected).abs() > 1.0 - 1e-10);
    }

    #[test]
    fn a_resting_object_stays_on_the_platform() {
        let mesh = body();
        let mut pose = Pose::new(1.0);
        pose.set_height(&mesh, 0.0);
        pose.change_keeping_contact(&mesh, |p| p.pitch = 25.0);
        assert!(pose.height(&mesh).abs() < 1e-6 && f64::from(pose.bounds(&mesh).min.z).abs() < 1e-6);
        pose.set_height(&mesh, 0.7);
        let z = pose.position.z;
        pose.change_keeping_contact(&mesh, |p| p.pitch = 0.0);
        assert_eq!(pose.position.z, z, "un objet en l'air tourne autour de son centre");
    }

    #[test]
    fn unit_guess() {
        assert_eq!(LengthUnit::guess(250.0), LengthUnit::Millimetre);
        assert_eq!(LengthUnit::guess(10.5), LengthUnit::Millimetre);
        assert_eq!(LengthUnit::guess(1.2), LengthUnit::Metre);
        assert_eq!(LengthUnit::from_scale(0.0254), Some(LengthUnit::Inch));
        assert_eq!(LengthUnit::from_scale(0.0031), None);
    }

    #[test]
    fn undo_redo() {
        let mut h = History::default();
        let a = Pose::new(1.0);
        let b = Pose { yaw: 5.0, ..a };
        h.reset(a);
        h.commit(a);
        assert!(!h.can_undo());
        h.commit(b);
        assert_eq!(h.undo(), Some(a));
        assert_eq!(h.redo(), Some(b));
        assert_eq!(h.redo(), None);
        h.undo();
        h.commit(Pose { yaw: 9.0, ..a });
        assert!(!h.can_redo(), "un nouveau geste efface ce qui était annulé");
    }

    #[test]
    fn angles_wrap() {
        assert_eq!(wrap_degrees(190.0), -170.0);
        assert_eq!(wrap_degrees(-180.0), 180.0);
    }
}
