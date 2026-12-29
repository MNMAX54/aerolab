//! Maillage triangulaire indexé et boîte englobante.

use glam::{Affine3A, Vec3};

/// Boîte englobante alignée sur les axes. Vide : `min > max`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

impl Aabb {
    pub const EMPTY: Self = Self { min: Vec3::splat(f32::INFINITY), max: Vec3::splat(f32::NEG_INFINITY) };

    pub fn from_points(points: impl IntoIterator<Item = Vec3>) -> Self {
        points.into_iter().fold(Self::EMPTY, |b, p| b.including(p))
    }
    #[must_use]
    pub fn including(self, p: Vec3) -> Self {
        Self { min: self.min.min(p), max: self.max.max(p) }
    }
    #[must_use]
    pub fn union(self, o: Self) -> Self {
        Self { min: self.min.min(o.min), max: self.max.max(o.max) }
    }
    #[must_use]
    pub fn expanded(self, margin: f32) -> Self {
        Self { min: self.min - Vec3::splat(margin), max: self.max + Vec3::splat(margin) }
    }
    pub fn is_empty(&self) -> bool {
        !(self.min.cmple(self.max).all())
    }
    pub fn center(&self) -> Vec3 {
        (self.min + self.max) * 0.5
    }
    pub fn size(&self) -> Vec3 {
        if self.is_empty() { Vec3::ZERO } else { self.max - self.min }
    }
    pub fn diagonal(&self) -> f32 {
        self.size().length()
    }
    pub fn contains(&self, p: Vec3) -> bool {
        p.cmpge(self.min).all() && p.cmple(self.max).all()
    }
}

/// Triangles indexés, orientés en sens direct vu de l'extérieur (normale sortante).
#[derive(Clone, Debug, Default)]
pub struct TriMesh {
    pub positions: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
}

impl TriMesh {
    pub fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }
    pub fn aabb(&self) -> Aabb {
        Aabb::from_points(self.triangles.iter().flatten().map(|&i| self.positions[i as usize]))
    }
    pub fn triangle(&self, i: usize) -> [Vec3; 3] {
        self.triangles[i].map(|v| self.positions[v as usize])
    }
    /// Vecteur d'aire (norme = aire du triangle, direction = normale sortante).
    pub fn area_vector(&self, i: usize) -> Vec3 {
        let [a, b, c] = self.triangle(i);
        (b - a).cross(c - a) * 0.5
    }
    pub fn surface_area(&self) -> f64 {
        (0..self.triangles.len()).map(|i| f64::from(self.area_vector(i).length())).sum()
    }
    /// Copie transformée ; l'orientation est corrigée si la transformation est un miroir.
    #[must_use]
    pub fn transformed(&self, m: &Affine3A) -> TriMesh {
        let mirror = m.matrix3.determinant() < 0.0;
        TriMesh {
            positions: self.positions.iter().map(|&p| m.transform_point3(p)).collect(),
            triangles: self.triangles.iter().map(|&[a, b, c]| if mirror { [a, c, b] } else { [a, b, c] }).collect(),
        }
    }
    pub fn append(&mut self, other: &TriMesh) {
        let base = self.positions.len() as u32;
        self.positions.extend_from_slice(&other.positions);
        self.triangles.extend(other.triangles.iter().map(|t| t.map(|i| i + base)));
    }
}
