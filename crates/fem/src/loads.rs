//! Masse, efforts nodaux et équilibre d'ensemble.

use crate::PointForce;
use crate::cells::{Cells, Grid};
use crate::element::{FIRST, shape_functions, shape_moments};
use crate::system::Nodes;
use glam::{DMat3, DVec3};

/// Au-delà de cette distance de la matière (en cellules), une force n'est plus appliquée.
const REACH: usize = 3;
/// Une cellule qui reçoit plus que cette part de la somme des forces du cas porte une force concentrée.
const CONCENTRATED_SHARE: f64 = 0.05;
/// Ou plus que ce multiple de la moyenne des cellules chargées.
const CONCENTRATED_RATIO: f64 = 25.0;

/// Masse, centre de gravité et inertie autour de celui-ci.
#[derive(Clone, Copy, Debug)]
pub struct Inertia {
    pub mass: f64,
    pub center: DVec3,
    pub tensor: DMat3,
}

fn cell_center(grid: &Grid, index: u32) -> DVec3 {
    grid.origin + DVec3::from_array(grid.coords(index as usize).map(|c| c as f64 + 0.5)) * grid.h
}

/// `(r² I - r rᵀ)` à partir des moments d'ordre 2.
fn inertia_of(second: DMat3) -> DMat3 {
    DMat3::from_diagonal(DVec3::splat(second.x_axis.x + second.y_axis.y + second.z_axis.z)) - second
}

fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

pub fn inertia(cells: &Cells, density: f64) -> Inertia {
    let grid = &cells.grid;
    let half = 0.5 * grid.h;
    // moments autour du centre de la grille, pour l'arrondi
    let reference = grid.origin + 0.5 * grid.h * DVec3::from_array(grid.dims.map(|d| d as f64));
    let (mut zeroth, mut first, mut second) = (0.0, DVec3::ZERO, DMat3::ZERO);
    for c in 0..cells.len() {
        let m = &cells.moments_of(c).mass;
        let at = cell_center(grid, cells.index[c]) - reference;
        let local = half * DVec3::from_array(FIRST.map(|i| m[i]));
        let square = |p: usize, q: usize| half * half * m[FIRST[p] + FIRST[q]];
        zeroth += m[0];
        first += m[0] * at + local;
        second += m[0] * outer(at, at) + outer(at, local) + outer(local, at);
        second += DMat3::from_cols_array_2d(&std::array::from_fn(|p| std::array::from_fn(|q| square(p, q))));
    }
    let unit = density * grid.h.powi(3);
    let center = first / zeroth;
    Inertia {
        mass: unit * zeroth,
        center: reference + center,
        tensor: unit * inertia_of(second - zeroth * outer(center, center)),
    }
}

/// Efforts nodaux du champ d'accélération `linear + angular × (x - center)`, masse cohérente.
pub fn body_force(cells: &Cells, nodes: &Nodes, density: f64, linear: DVec3, angular: DVec3, center: DVec3, f: &mut [[f64; 3]]) {
    let unit = density * cells.grid.h.powi(3);
    let half = 0.5 * cells.grid.h;
    for c in 0..cells.len() {
        let shapes = shape_moments(&cells.moments_of(c).mass);
        let at = linear + angular.cross(cell_center(&cells.grid, cells.index[c]) - center);
        for (n, [value, x, y, z]) in nodes.of(cells, c).into_iter().zip(shapes) {
            let force = unit * (at * value + angular.cross(DVec3::new(x, y, z)) * half);
            (0..3).for_each(|k| f[n][k] += force[k]);
        }
    }
}

/// Résultante et moment en `center` d'efforts nodaux.
pub fn resultant(cells: &Cells, nodes: &Nodes, f: &[[f64; 3]], center: DVec3) -> (DVec3, DVec3) {
    let center = cells.grid.to_cells(center);
    f.iter().enumerate().fold((DVec3::ZERO, DVec3::ZERO), |(force, moment), (n, &f)| {
        let f = DVec3::from_array(f);
        (force + f, moment + (nodes.position(cells, n) - center).cross(f) * cells.grid.h)
    })
}

/// Cellule active qui contient `p` (unités de cellule), sinon la plus proche à moins de `reach` cellules.
pub fn locate(cells: &Cells, p: DVec3, reach: usize) -> Option<usize> {
    if !p.is_finite() {
        return None;
    }
    let grid = &cells.grid;
    let base = p.to_array().map(|x| x.floor().clamp(-1e6, 1e6) as i64);
    let at = |d: [i64; 3]| -> Option<usize> {
        let c = [base[0] + d[0], base[1] + d[1], base[2] + d[2]];
        let inside = (0..3).all(|a| c[a] >= 0 && c[a] < grid.dims[a] as i64);
        inside.then(|| cells.at(grid.index(c.map(|x| x as usize)))).flatten()
    };
    if let Some(cell) = at([0; 3]) {
        return Some(cell);
    }
    for r in 1..=reach as i64 {
        let mut best: Option<(f64, usize)> = None;
        for dx in -r..=r {
            for dy in -r..=r {
                for dz in -r..=r {
                    let Some(cell) = at([dx, dy, dz]) else { continue };
                    let corner = DVec3::new((base[0] + dx) as f64, (base[1] + dy) as f64, (base[2] + dz) as f64);
                    let distance = (p - p.clamp(corner, corner + 1.0)).length_squared();
                    if best.is_none_or(|b| distance < b.0) {
                        best = Some((distance, cell));
                    }
                }
            }
        }
        // une cellule de l'anneau suivant est au moins à r : inutile de continuer si l'on a trouvé mieux
        if let Some((distance, cell)) = best
            && distance <= (r * r) as f64
        {
            return Some(cell);
        }
    }
    None
}

/// Ce qu'il est advenu des forces ponctuelles d'un cas.
#[derive(Default)]
pub struct PointLoads {
    /// Positions (unités de cellule) des forces concentrées.
    pub concentrated: Vec<DVec3>,
    /// Forces ignorées : trop loin de la matière conservée, ou non finies.
    pub ignored: usize,
    pub ignored_sum: DVec3,
}

/// Répartit chaque force sur les 8 nœuds de sa cellule. Les poids ne sont pas bornés hors de la cellule : force et moment
/// restent exacts.
///
/// Un cas mélange efforts d'air (beaucoup de petites forces réparties) et forces ajoutées à la main. Une force est dite
/// concentrée quand sa cellule reçoit plus de 5 % de la somme des intensités du cas, ou plus de 25 fois la moyenne des
/// cellules chargées : aucune pression répartie n'atteint cela, un effort ponctuel si.
pub fn point_forces(cells: &Cells, nodes: &Nodes, forces: &[PointForce], f: &mut [[f64; 3]]) -> PointLoads {
    let mut out = PointLoads::default();
    let mut applied: Vec<(usize, DVec3, f64)> = Vec::with_capacity(forces.len());
    for force in forces.iter().filter(|p| p.force != glam::Vec3::ZERO) {
        let vector = force.force.as_dvec3();
        let at = cells.grid.to_cells(force.position.as_dvec3());
        let Some(cell) = locate(cells, at, REACH).filter(|_| vector.is_finite()) else {
            out.ignored += 1;
            if vector.is_finite() {
                out.ignored_sum += vector;
            }
            continue;
        };
        let corner = cells.grid.coords(cells.index[cell] as usize).map(|c| c as f64);
        let weights = shape_functions((at - DVec3::from_array(corner)).to_array());
        for (n, w) in nodes.of(cells, cell).into_iter().zip(weights) {
            (0..3).for_each(|k| f[n][k] += w * vector[k]);
        }
        applied.push((cell, at, vector.length()));
    }
    applied.sort_by_key(|a| a.0);
    let groups: Vec<_> = applied.chunk_by(|a, b| a.0 == b.0).map(|g| (g, g.iter().map(|a| a.2).sum::<f64>())).collect();
    let total: f64 = groups.iter().map(|g| g.1).sum();
    let limit = (CONCENTRATED_SHARE * total).min(CONCENTRATED_RATIO * total / groups.len().max(1) as f64);
    for (group, sum) in groups {
        if sum > limit {
            out.concentrated.extend(group.iter().filter(|a| a.2 > 0.1 * sum).map(|a| a.1));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Fill;
    use aero_geom::{Bvh, Progress, samples::cuboid};
    use glam::Vec3;
    use std::sync::Arc;

    /// Force et moment nodaux exacts, y compris pour des points légèrement hors des cellules actives ; le champ
    /// d'accélération opposé rétablit l'équilibre des forces et des moments.
    #[test]
    fn nodal_loads_keep_force_and_moment() {
        let bvh = Bvh::build(Arc::new(cuboid(Vec3::new(1.0, 0.33, 0.27))));
        let cells = Cells::build(&bvh, Fill::Solid, 2.0, 17, &Progress::new()).unwrap();
        let nodes = Nodes::new(&cells);
        let forces: Vec<PointForce> = (0..200)
            .map(|i| {
                let t = i as f32;
                let direction = Vec3::new((1.7 * t).sin(), (2.3 * t).sin(), (3.1 * t).sin());
                let position = (direction * 3.0).clamp(Vec3::NEG_ONE, Vec3::ONE) * Vec3::new(0.56, 0.2, 0.17);
                PointForce { position, force: Vec3::new((0.9 * t).cos(), (1.3 * t).cos(), 0.4) }
            })
            .collect();
        let mut f = vec![[0.0; 3]; nodes.len()];
        let points = point_forces(&cells, &nodes, &forces, &mut f);
        assert_eq!(points.ignored, 0);
        let body = inertia(&cells, 1000.0);
        let (force, moment) = resultant(&cells, &nodes, &f, body.center);
        let expected = forces.iter().fold((DVec3::ZERO, DVec3::ZERO), |(s, m), p| {
            let v = p.force.as_dvec3();
            (s + v, m + (p.position.as_dvec3() - body.center).cross(v))
        });
        assert!(force.distance(expected.0) < 1e-9 * expected.0.length());
        assert!(moment.distance(expected.1) < 1e-6 * expected.1.length());

        let (linear, angular) = (force / body.mass, body.tensor.inverse() * moment);
        body_force(&cells, &nodes, 1000.0, -linear, -angular, body.center, &mut f);
        let (force_left, moment_left) = resultant(&cells, &nodes, &f, body.center);
        assert!(force_left.length() < 1e-9 * force.length(), "{force_left}");
        assert!(moment_left.length() < 1e-9 * moment.length(), "{moment_left}");
    }
}
