//! Résultats aux points de mesure : déplacement par les fonctions de forme, contraintes par ajustement local.

use crate::cells::{Cells, FIRST_CUT};
use crate::element::{Bubbles, CellStress, FIRST, FULL, Hexa, shape_functions};
use crate::loads::locate;
use crate::system::Nodes;
use glam::{DVec3, Vec3};
use rayon::prelude::*;
use std::array::from_fn;

/// Un point de mesure plus loin que cela de la matière (en cellules) est sur un morceau ignoré.
const REACH: usize = 2;

/// Contraintes (module d'Young unité) dans chaque cellule, pour les déplacements nodaux `u` en mètres.
pub fn cell_stresses(cells: &Cells, nodes: &Nodes, hexa: &Hexa, u: &[[f64; 3]]) -> Vec<CellStress> {
    let full = hexa.bubbles(&FULL);
    let stress = |c: usize| {
        let local = nodes.of(cells, c).map(|n| u[n].map(|x| x / cells.grid.h));
        let own: Bubbles;
        let bubbles = if cells.kind[c] < FIRST_CUT {
            &full
        } else {
            own = hexa.bubbles(&cells.moments_of(c).stiffness);
            &own
        };
        hexa.cell_stress(bubbles, &local)
    };
    (0..cells.len()).into_par_iter().map(stress).collect()
}

/// Point de mesure rattaché à une cellule active.
#[derive(Clone, Copy)]
pub struct Probe {
    cell: usize,
    /// Position en unités de cellule
    at: DVec3,
}

pub fn probes(cells: &Cells, samples: &[Vec3]) -> Vec<Option<Probe>> {
    let probe = |p: &Vec3| {
        let at = cells.grid.to_cells(p.as_dvec3());
        locate(cells, at, REACH).map(|cell| Probe { cell, at })
    };
    samples.par_iter().map(probe).collect()
}

impl Probe {
    pub fn position(&self) -> DVec3 {
        self.at
    }

    pub fn displacement(&self, cells: &Cells, nodes: &Nodes, u: &[[f64; 3]]) -> [f64; 3] {
        let corner = DVec3::from_array(cells.grid.coords(cells.index[self.cell] as usize).map(|c| c as f64));
        // au plus une demi-cellule d'extrapolation : au-delà le point n'est pas sur cette matière
        let weights = shape_functions((self.at - corner).clamp(DVec3::splat(-0.5), DVec3::splat(1.5)).to_array());
        let nodes = nodes.of(cells, self.cell);
        from_fn(|k| nodes.iter().zip(weights).map(|(&n, w)| w * u[n][k]).sum())
    }

    /// Cellules reliées à celle du point par la matière, dans le cube 3 x 3 x 3 qui l'entoure : une paroi voisine mais
    /// séparée n'influence pas le résultat.
    fn patch(&self, cells: &Cells) -> Vec<usize> {
        let home = cells.grid.coords(cells.index[self.cell] as usize);
        let mut patch = Vec::with_capacity(27);
        patch.push(self.cell);
        let mut next = 0;
        while next < patch.len() {
            for c in cells.neighbours(patch[next]) {
                let at = cells.grid.coords(cells.index[c] as usize);
                if (0..3).all(|a| at[a].abs_diff(home[a]) <= 1) && !patch.contains(&c) {
                    patch.push(c);
                }
            }
            next += 1;
        }
        patch
    }

    /// Contrainte au point : champ linéaire le plus proche, au sens des moindres carrés dans la matière, des contraintes
    /// calculées dans les cellules voisines. L'extrapolation à la surface garde les pics ; une direction sans information
    /// (matière trop mince) est remplacée par la moyenne.
    pub fn stress(&self, cells: &Cells, stresses: &[CellStress]) -> [f64; 6] {
        let mut normal = [[0.0; 4]; 4];
        let mut rhs = [[0.0; 6]; 4];
        for c in self.patch(cells) {
            let m = &cells.moments_of(c).stiffness;
            let s = &stresses[c];
            let corner = DVec3::from_array(cells.grid.coords(cells.index[c] as usize).map(|c| c as f64));
            // position du centre de matière par rapport au point, et moments d'ordre 2 autour de lui
            let center: [f64; 3] = from_fn(|p| m[FIRST[p]] / m[0]);
            let d: [f64; 3] = from_fn(|p| corner[p] + 0.5 * (1.0 + center[p]) - self.at[p]);
            // décroissance rapide : au bord d'un trou, une cellule de plus suffirait à lisser le pic
            let w = m[0] / (0.25 + d.iter().map(|d| d * d).sum::<f64>()).powi(2);
            normal[0][0] += w;
            for p in 0..3 {
                normal[p + 1][0] += w * d[p];
                for q in 0..=p {
                    let spread = m[FIRST[p] + FIRST[q]] / m[0] - center[p] * center[q];
                    normal[p + 1][q + 1] += w * (d[p] * d[q] + 0.25 * spread);
                }
            }
            for k in 0..6 {
                rhs[0][k] += w * s.mean[k];
                (0..3).for_each(|p| rhs[p + 1][k] += w * (d[p] * s.mean[k] + 0.5 * s.slope[p][k]));
            }
        }
        solve_at_origin(normal, rhs)
    }
}

/// Valeur à l'origine du champ linéaire ajusté : élimination en gardant la constante pour la fin, une pente mal déterminée
/// étant prise nulle.
fn solve_at_origin(mut a: [[f64; 4]; 4], mut b: [[f64; 6]; 4]) -> [f64; 6] {
    for i in 0..4 {
        for j in i + 1..4 {
            a[i][j] = a[j][i];
        }
    }
    // étendue de la matière autour de son centre : en dessous de 0,02 cellule (écart-type), pas de pente
    let floor = 4e-4 * a[0][0];
    for p in (1..4).rev() {
        let mean = a[p][0] / a[0][0];
        let spread = a[p][p] - mean * a[p][0];
        if spread <= floor {
            continue;
        }
        let (pivot_row, pivot_rhs) = (a[p], b[p]);
        for i in 0..p {
            let factor = a[i][p] / pivot_row[p];
            (0..4).for_each(|j| a[i][j] -= factor * pivot_row[j]);
            (0..6).for_each(|k| b[i][k] -= factor * pivot_rhs[k]);
        }
    }
    b[0].map(|x| x / a[0][0])
}

/// Vrai si le point est à moins de deux cellules d'un nœud bloqué.
pub fn near_fixed(cells: &Cells, nodes: &Nodes, fixed: &[bool], at: DVec3) -> bool {
    const RADIUS: f64 = 2.0;
    let grid = &cells.grid;
    let range = |a: usize| {
        let low = (at[a] - RADIUS).ceil().max(0.0) as usize;
        let high = (at[a] + RADIUS).floor().max(-1.0) + 1.0;
        low..(high as usize).min(grid.dims[a])
    };
    range(0).any(|x| {
        range(1).any(|y| {
            range(2).any(|z| {
                let close = at.distance_squared(DVec3::new(x as f64, y as f64, z as f64)) <= RADIUS * RADIUS;
                close && nodes.at(grid.index([x, y, z])).is_some_and(|n| fixed[n])
            })
        })
    })
}
