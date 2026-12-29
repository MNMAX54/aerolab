//! Volume, aire, centre de gravité et inertie d'un solide homogène fermé.

use crate::TriMesh;
use crate::topology::{Edges, openings};
use glam::{DMat3, DVec3};
use rayon::prelude::*;

#[derive(Clone, Copy, Debug)]
pub struct MassProperties {
    pub volume: f64,
    pub area: f64,
    pub centroid: DVec3,
    /// Tenseur d'inertie autour du centre de gravité pour une masse volumique de 1 kg/m³.
    pub inertia: DMat3,
}

/// En dessous de cette fraction de `aire^1,5`, le volume enveloppé est du bruit (feuille sans épaisseur).
const NO_VOLUME: f64 = 1e-7;

/// Intègre par tétraèdres signés. Les trous sont d'abord refermés par des bouchons (un éventail par bord) ; une feuille sans
/// épaisseur a un volume et une inertie nuls, et son centre est celui de sa surface.
///
/// Une zone commune à plusieurs corps fermés qui se recouvrent compte plusieurs fois.
pub fn mass_properties(mesh: &TriMesh) -> MassProperties {
    if mesh.is_empty() {
        return MassProperties { volume: 0.0, area: 0.0, centroid: DVec3::ZERO, inertia: DMat3::ZERO };
    }
    // origine proche de l'objet : les tétraèdres restent petits et leur somme précise
    let origin = mesh.aabb().center().as_dvec3();
    let corners = |i: usize| mesh.triangle(i).map(|p| p.as_dvec3() - origin);
    let (area, first_moment) = (0..mesh.triangles.len())
        .into_par_iter()
        .map(|i| {
            let [a, b, c] = corners(i);
            let area = (b - a).cross(c - a).length() * 0.5;
            (area, (a + b + c) * (area / 3.0))
        })
        .reduce(|| (0.0, DVec3::ZERO), |x, y| (x.0 + y.0, x.1 + y.1));
    let caps = openings(mesh, &Edges::new(&mesh.triangles)).into_iter().flat_map(|o| {
        let center = o.center - origin;
        o.edges.into_iter().map(move |[a, b]| [b - origin, a - origin, center])
    });
    let total = (0..mesh.triangles.len())
        .into_par_iter()
        .map(|i| Moments::of_tetrahedron(corners(i)))
        .reduce(|| Moments::ZERO, Moments::plus);
    let total = caps.map(Moments::of_tetrahedron).fold(total, Moments::plus);
    if total.volume.abs() < NO_VOLUME * area.powf(1.5) {
        let centroid = origin + first_moment / area.max(f64::MIN_POSITIVE);
        return MassProperties { volume: 0.0, area, centroid, inertia: DMat3::ZERO };
    }
    let g = total.first / total.volume;
    // matrice des moments d'ordre 2 ramenée au centre de gravité (Huygens), puis tenseur d'inertie
    let second = (total.second - outer(g, g) * total.volume) * total.volume.signum();
    let trace = second.x_axis.x + second.y_axis.y + second.z_axis.z;
    MassProperties {
        volume: total.volume.abs(),
        area,
        centroid: origin + g,
        inertia: DMat3::from_diagonal(DVec3::splat(trace)) - second,
    }
}

/// Intégrales de 1, x et x xᵀ sur un volume.
#[derive(Clone, Copy)]
struct Moments {
    volume: f64,
    first: DVec3,
    second: DMat3,
}

impl Moments {
    // `DMat3::default()` est l'identité, pas zéro
    const ZERO: Self = Self { volume: 0.0, first: DVec3::ZERO, second: DMat3::ZERO };

    /// Tétraèdre signé de sommets origine, a, b, c.
    fn of_tetrahedron([a, b, c]: [DVec3; 3]) -> Self {
        let volume = a.dot(b.cross(c)) / 6.0;
        let sum = a + b + c;
        let second = (outer(a, a) + outer(b, b) + outer(c, c) + outer(sum, sum)) * (volume / 20.0);
        Self { volume, first: sum * (volume / 4.0), second }
    }
    fn plus(self, o: Self) -> Self {
        Self { volume: self.volume + o.volume, first: self.first + o.first, second: self.second + o.second }
    }
}

fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}
