//! Assemblage : numérotation des nœuds, matrice de raideur, gradient conjugué.

use crate::cells::{Cells, FIRST_CUT, NONE};
use crate::element::{FULL, Hexa, Matrix24};
use crate::multigrid::Level;
use crate::sparse::{Block, Csr, combine_into, dot};
use aero_geom::Progress;
use glam::DVec3;
use rayon::prelude::*;
use std::array::from_fn;

/// Raideur fictive ajoutée aux cellules coupées, relative à la matière pleine : elle borne le conditionnement des cellules
/// presque vides (un tiers d'itérations en moins sur une aile). Son effet est invisible sur un objet courant, de l'ordre de
/// 0,1 % sur une plaque épaisse de 0,4 cellule et de 1 % à 0,2 cellule.
const FICTITIOUS: f64 = 3e-5;
pub const MAX_ITERATIONS: usize = 1500;

/// Nœuds des cellules actives, croissants dans l'ordre de la grille.
pub struct Nodes {
    /// Index de grille
    pub index: Vec<u32>,
    lookup: Vec<u32>,
}

impl Nodes {
    pub fn new(cells: &Cells) -> Self {
        let mut lookup = vec![NONE; cells.grid.len()];
        for &c in &cells.index {
            (0..8).for_each(|a| lookup[c as usize + cells.grid.corner_offset(a)] = 0);
        }
        let mut index = Vec::new();
        for (i, slot) in lookup.iter_mut().enumerate().filter(|(_, s)| **s != NONE) {
            *slot = index.len() as u32;
            index.push(i as u32);
        }
        Self { index, lookup }
    }
    pub fn len(&self) -> usize {
        self.index.len()
    }
    /// Les 8 nœuds d'une cellule active.
    pub fn of(&self, cells: &Cells, cell: usize) -> [usize; 8] {
        from_fn(|a| self.lookup[cells.index[cell] as usize + cells.grid.corner_offset(a)] as usize)
    }
    /// Nœud actif à cet index de grille.
    pub fn at(&self, index: usize) -> Option<usize> {
        self.lookup.get(index).filter(|&&n| n != NONE).map(|&n| n as usize)
    }
    /// Position en unités de cellule depuis l'origine de la grille.
    pub fn position(&self, cells: &Cells, node: usize) -> DVec3 {
        DVec3::from_array(cells.grid.coords(self.index[node] as usize).map(|c| c as f64))
    }
}

/// Raideur des cellules, en N/m.
pub struct Stiffness {
    hexa: Hexa,
    scale: f64,
    full: Matrix24,
}

impl Stiffness {
    pub fn new(hexa: Hexa, young: f64, h: f64) -> Self {
        Self { hexa, scale: young * h, full: hexa.stiffness(&FULL) }
    }

    pub fn of(&self, cells: &Cells, cell: usize) -> Matrix24 {
        let m = &cells.moments_of(cell).stiffness;
        if cells.kind[cell] < FIRST_CUT {
            return self.full.map(|row| row.map(|k| k * m[0] * self.scale));
        }
        let mut k = self.hexa.stiffness(m);
        for (row, full) in k.iter_mut().zip(&self.full) {
            row.iter_mut().zip(full).for_each(|(k, f)| *k = self.scale * (*k + FICTITIOUS * f));
        }
        k
    }
}

/// Matrice de raideur des nœuds libres. `free[n]` : inconnue du nœud `n`, ou `NONE` s'il est bloqué.
pub fn assemble(cells: &Cells, nodes: &Nodes, free: &[u32], stiffness: &Stiffness) -> Csr<3, 3> {
    let rank: [[u32; 8]; 8] = from_fn(|a| from_fn(|b| cells.grid.neighbour_rank(a, b)));
    let unknowns: Vec<u32> = (0..nodes.len() as u32).filter(|&n| free[n as usize] != NONE).collect();
    // voisinage de chaque inconnue : un bit par nœud voisin, dans l'ordre de la grille
    let mut near = vec![0u32; unknowns.len()];
    for c in 0..cells.len() {
        let unknown = nodes.of(cells, c).map(|n| free[n]);
        for a in (0..8).filter(|&a| unknown[a] != NONE) {
            for b in (0..8).filter(|&b| unknown[b] != NONE) {
                near[unknown[a] as usize] |= 1 << rank[a][b];
            }
        }
    }
    let mut start = Vec::with_capacity(unknowns.len() + 1);
    start.push(0usize);
    near.iter().for_each(|m| start.push(start[start.len() - 1] + m.count_ones() as usize));
    let entries = start[unknowns.len()];
    let mut out = Csr { start, col: vec![0; entries], val: vec![[[0.0; 3]; 3]; entries], cols: unknowns.len() };

    // chaque tranche d'inconnues calcule elle-même les cellules qui la touchent : aucun partage en écriture, et les
    // cellules calculées deux fois se limitent à une section de l'objet par tranche
    let slice = unknowns.len().div_ceil(4 * rayon::current_num_threads()).max(500);
    let mut jobs = Vec::new();
    let (mut cols, mut vals) = (&mut out.col[..], &mut out.val[..]);
    for first in (0..unknowns.len()).step_by(slice) {
        let last = (first + slice).min(unknowns.len());
        let length = out.start[last] - out.start[first];
        let (col, col_rest) = cols.split_at_mut(length);
        let (val, val_rest) = vals.split_at_mut(length);
        (cols, vals) = (col_rest, val_rest);
        jobs.push((first..last, col, val));
    }
    let start = &out.start;
    let reach = cells.grid.corner_offset(7) as u32;
    jobs.into_par_iter().for_each(|(range, col, val)| {
        let [low, high] = [range.start, range.end - 1].map(|u| nodes.index[unknowns[u] as usize]);
        let begin = cells.index.partition_point(|&c| c + reach < low);
        let end = cells.index.partition_point(|&c| c <= high);
        for c in begin..end {
            let unknown = nodes.of(cells, c).map(|n| free[n]);
            if !unknown.iter().any(|&u| range.contains(&(u as usize))) {
                continue;
            }
            let k = stiffness.of(cells, c);
            for a in (0..8).filter(|&a| range.contains(&(unknown[a] as usize))) {
                let row = unknown[a] as usize;
                for b in (0..8).filter(|&b| unknown[b] != NONE) {
                    let slot = (near[row] & ((1 << rank[a][b]) - 1)).count_ones() as usize;
                    let at = start[row] - start[range.start] + slot;
                    col[at] = unknown[b];
                    for (i, line) in val[at].iter_mut().enumerate() {
                        for (j, v) in line.iter_mut().enumerate() {
                            *v += k[3 * a + i][3 * b + j];
                        }
                    }
                }
            }
        }
    });
    out
}

/// Les six mouvements de corps rigide au point `r` : trois translations, trois rotations `e × r`.
pub fn rigid_modes(r: DVec3) -> Block<3, 6> {
    [[1.0, 0.0, 0.0, 0.0, r.z, -r.y], [0.0, 1.0, 0.0, -r.z, 0.0, r.x], [0.0, 0.0, 1.0, r.y, -r.x, 0.0]]
}

/// Mouvements rigides orthonormés, retirés du problème singulier d'un objet libre.
pub struct RigidBasis(Vec<Vec<[f64; 3]>>);

impl RigidBasis {
    pub fn new(modes: &[Block<3, 6>]) -> Self {
        let mut basis = Self(Vec::with_capacity(6));
        for c in 0..6 {
            let mut v: Vec<[f64; 3]> = modes.iter().map(|m| from_fn(|r| m[r][c])).collect();
            basis.remove(&mut v);
            let norm = dot(&v, &v).sqrt();
            v.iter_mut().flatten().for_each(|x| *x /= norm);
            basis.0.push(v);
        }
        basis
    }

    pub fn remove(&self, v: &mut [[f64; 3]]) {
        for _ in 0..2 {
            for q in &self.0 {
                let along = dot(q, v);
                combine_into(v, 1.0, -along, q);
            }
        }
    }
}

pub struct Solution {
    pub u: Vec<[f64; 3]>,
    pub iterations: usize,
    pub relative_residual: f64,
}

/// Gradient conjugué préconditionné, jusqu'au résidu relatif `tolerance`.
pub fn conjugate_gradient(
    level: &Level<3>,
    mut load: Vec<[f64; 3]>,
    rigid: Option<&RigidBasis>,
    tolerance: f64,
    progress: &Progress,
    on_residual: impl Fn(f64),
) -> anyhow::Result<Solution> {
    let mut u = vec![[0.0; 3]; load.len()];
    if let Some(rigid) = rigid {
        rigid.remove(&mut load);
    }
    let norm = dot(&load, &load).sqrt();
    if norm == 0.0 {
        return Ok(Solution { u, iterations: 0, relative_residual: 0.0 });
    }
    let precondition = |r: &[[f64; 3]]| {
        let mut z = level.cycle(r);
        if let Some(rigid) = rigid {
            rigid.remove(&mut z);
        }
        z
    };
    let mut r = load;
    let mut z = precondition(&r);
    let mut direction = z.clone();
    let mut energy = dot(&r, &z);
    let mut product = vec![[0.0; 3]; r.len()];
    let mut relative = 1.0;
    let mut iterations = 0;
    while iterations < MAX_ITERATIONS {
        progress.check()?;
        level.matrix.apply(&direction, &mut product, |_, p| p);
        let curvature = dot(&direction, &product);
        if !(curvature > 0.0 && energy > 0.0) {
            break;
        }
        let step = energy / curvature;
        combine_into(&mut u, 1.0, step, &direction);
        combine_into(&mut r, 1.0, -step, &product);
        iterations += 1;
        relative = dot(&r, &r).sqrt() / norm;
        on_residual(relative);
        if relative <= tolerance {
            break;
        }
        // forme de Polak-Ribière : tolère le préconditionneur arrondi des corps très élancés
        let previous = std::mem::replace(&mut z, precondition(&r));
        let next = dot(&r, &z);
        let beta = (next - dot(&r, &previous)).max(0.0) / energy;
        energy = next;
        combine_into(&mut direction, beta, 1.0, &z);
    }
    Ok(Solution { u, iterations, relative_residual: relative })
}
