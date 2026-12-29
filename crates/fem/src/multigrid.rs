//! Préconditionneur multigrille algébrique par agrégation lissée (Vaněk, Mandel, Brezina) : chaque paquet de nœuds voisins
//! devient un nœud grossier à six mouvements de corps rigide. La flexion des corps élancés, que le lissage seul ne voit
//! presque pas, est ainsi traitée exactement au niveau le plus grossier.

use crate::sparse::{Block, Csr, add_product, combine_into, dot, invert, norm2, pivot, times_vector};
use rayon::prelude::*;
use std::array::from_fn;

const NONE: u32 = u32::MAX;
/// En dessous, le système grossier est factorisé directement (6 inconnues par nœud).
const DIRECT_NODES: usize = 220;
/// Un couplage plus faible que cela (relatif aux deux diagonales) ne réunit pas deux nœuds dans un paquet.
const STRENGTH: f64 = 0.02;
/// Le lissage de Tchebychev couvre les valeurs propres entre `max / SPREAD` et `max`.
const SPREAD: f64 = 12.0;

/// Un niveau, à `B` inconnues par nœud (3 sur la grille fine, 6 ensuite).
pub struct Level<const B: usize> {
    pub matrix: Csr<B, B>,
    /// Inverses des blocs diagonaux
    jacobi: Vec<Block<B, B>>,
    /// Plus grande valeur propre de `jacobi * matrix`
    largest: f64,
    next: Next<B>,
}

enum Next<const B: usize> {
    Direct(Cholesky),
    Coarse { prolong: Csr<B, 6>, restrict: Csr<6, B>, level: Box<Level<6>> },
}

impl<const B: usize> Level<B> {
    /// `modes[i]` : valeurs au nœud `i` des six mouvements de corps rigide. `free` : rien ne retient l'objet, ces mouvements
    /// n'ont donc aucune raideur.
    pub fn build(matrix: Csr<B, B>, modes: &[Block<B, 6>], free: bool) -> Self {
        let jacobi: Vec<_> = (0..matrix.rows()).into_par_iter().map(|i| invert(&diagonal(&matrix, i))).collect();
        let largest = largest_eigenvalue(&matrix, &jacobi);
        let next = if matrix.rows() <= DIRECT_NODES {
            Next::Direct(Cholesky::new(&matrix, free.then_some(modes)))
        } else {
            let mut packets = aggregate(&matrix, STRENGTH);
            if 2 * packets.1 > matrix.rows() {
                packets = aggregate(&matrix, 0.0);
            }
            let (packet, count) = packets;
            let (tentative, coarse_modes) = rigid_prolongator(&packet, count, modes);
            let prolong = smooth(&matrix, &jacobi, 4.0 / 3.0 / largest, &tentative);
            let restrict = prolong.transposed();
            let coarse = restrict.times(&matrix.times(&prolong));
            Next::Coarse { prolong, restrict, level: Box::new(Level::build(coarse, &coarse_modes, free)) }
        };
        Self { matrix, jacobi, largest, next }
    }

    /// Nombre de nœuds de chaque niveau, du plus fin au plus grossier.
    pub fn sizes(&self) -> Vec<usize> {
        let mut sizes = vec![self.matrix.rows()];
        if let Next::Coarse { level, .. } = &self.next {
            sizes.extend(level.sizes());
        }
        sizes
    }

    /// Cycle en V symétrique : approximation de `matrix⁻¹ b`.
    pub fn cycle(&self, b: &[[f64; B]]) -> Vec<[f64; B]> {
        match &self.next {
            Next::Direct(factor) => {
                let mut x = b.to_vec();
                factor.solve(x.as_flattened_mut());
                x
            }
            Next::Coarse { prolong, restrict, level } => {
                let mut x = vec![[0.0; B]; b.len()];
                self.smooth(b, &mut x, true);
                let mut residual = vec![[0.0; B]; b.len()];
                self.matrix.apply(&x, &mut residual, |i, ax| from_fn(|c| b[i][c] - ax[c]));
                let mut coarse = vec![[0.0; 6]; restrict.rows()];
                restrict.apply(&residual, &mut coarse, |_, r| r);
                let correction = level.cycle(&coarse);
                prolong.apply(&correction, &mut residual, |_, p| p);
                combine_into(&mut x, 1.0, 1.0, &residual);
                self.smooth(b, &mut x, false);
                x
            }
        }
    }

    /// Lissage de Tchebychev de degré 2, préconditionné par les blocs diagonaux.
    fn smooth(&self, b: &[[f64; B]], x: &mut [[f64; B]], from_zero: bool) {
        let (high, low) = (1.05 * self.largest, self.largest / SPREAD);
        let (center, radius) = (0.5 * (high + low), 0.5 * (high - low));
        let step = |i: usize, ax: [f64; B]| times_vector(&self.jacobi[i], &from_fn(|c| b[i][c] - ax[c]));
        let mut z = vec![[0.0; B]; b.len()];
        if from_zero {
            z.par_iter_mut().enumerate().for_each(|(i, z)| *z = step(i, [0.0; B]));
        } else {
            self.matrix.apply(x, &mut z, step);
        }
        combine_into(&mut z, 1.0 / center, 0.0, b);
        let mut direction = z;
        combine_into(x, 1.0, 1.0, &direction);
        let first = radius / center;
        let second = 1.0 / (2.0 / first - first);
        let mut z = vec![[0.0; B]; b.len()];
        self.matrix.apply(x, &mut z, step);
        combine_into(&mut direction, second * first, 2.0 * second / radius, &z);
        combine_into(x, 1.0, 1.0, &direction);
    }
}

fn diagonal<const B: usize>(m: &Csr<B, B>, i: usize) -> Block<B, B> {
    m.row(i).find(|(j, _)| *j == i).map_or([[0.0; B]; B], |(_, b)| *b)
}

/// Méthode de la puissance, à partir d'un vecteur pseudo-aléatoire fixe ; majorée de 10 % car elle converge par en dessous.
fn largest_eigenvalue<const B: usize>(m: &Csr<B, B>, jacobi: &[Block<B, B>]) -> f64 {
    let mut seed = 1u64;
    let mut x: Vec<[f64; B]> = (0..m.rows())
        .map(|_| {
            from_fn(|_| {
                seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
                (seed >> 33) as f64 / f64::from(1u32 << 31) - 0.5
            })
        })
        .collect();
    let mut y = x.clone();
    let mut value = 1.0;
    for _ in 0..15 {
        let norm = dot(&x, &x).sqrt();
        if norm == 0.0 {
            return 1.0;
        }
        combine_into(&mut x, 1.0 / norm, 0.0, &y);
        m.apply(&x, &mut y, |i, ax| times_vector(&jacobi[i], &ax));
        value = dot(&y, &y).sqrt();
        std::mem::swap(&mut x, &mut y);
    }
    1.1 * value.max(1e-3)
}

/// Paquets de nœuds voisins : un nœud et tous ses voisins quand ils sont libres, puis rattachement des restes.
fn aggregate<const B: usize>(m: &Csr<B, B>, strength: f64) -> (Vec<u32>, usize) {
    let size: Vec<f64> = (0..m.rows()).into_par_iter().map(|i| norm2(&diagonal(m, i)).sqrt()).collect();
    // poids du couplage le long d'une ligne ; nul s'il est trop faible
    let strong = |i: usize| {
        let size = &size;
        m.row(i).filter_map(move |(j, b)| {
            let coupling = norm2(b);
            (j != i && coupling > strength * strength * size[i] * size[j]).then_some((j, coupling))
        })
    };
    let mut packet = vec![NONE; m.rows()];
    let mut count = 0;
    for i in 0..m.rows() {
        if packet[i] == NONE && strong(i).next().is_some() && strong(i).all(|(j, _)| packet[j] == NONE) {
            packet[i] = count;
            strong(i).for_each(|(j, _)| packet[j] = count);
            count += 1;
        }
    }
    let first = packet.clone();
    for i in 0..m.rows() {
        if packet[i] == NONE
            && let Some((j, _)) = strong(i).filter(|(j, _)| first[*j] != NONE).max_by(|a, b| a.1.total_cmp(&b.1))
        {
            packet[i] = first[j];
        }
    }
    for i in 0..m.rows() {
        if packet[i] == NONE {
            packet[i] = count;
            for (j, _) in strong(i) {
                if packet[j] == NONE {
                    packet[j] = count;
                }
            }
            count += 1;
        }
    }
    (packet, count as usize)
}

/// Restriction des mouvements rigides à chaque paquet, orthonormée (Gram-Schmidt) ; un mouvement invisible sur le paquet
/// (rotation d'un nœud isolé) est annulé. Renvoie aussi les mouvements rigides exprimés sur les nœuds grossiers.
fn rigid_prolongator<const B: usize>(packet: &[u32], count: usize, modes: &[Block<B, 6>]) -> (Csr<B, 6>, Vec<Block<6, 6>>) {
    let mut members = vec![Vec::new(); count];
    packet.iter().enumerate().for_each(|(i, &p)| members[p as usize].push(i));
    let parts: Vec<(Vec<Block<B, 6>>, Block<6, 6>)> = members
        .par_iter()
        .map(|members| {
            let mut q: Vec<Block<B, 6>> = members.iter().map(|&i| modes[i]).collect();
            let mut r = [[0.0; 6]; 6];
            let product = |q: &[Block<B, 6>], a: usize, b: usize| -> f64 { q.iter().flatten().map(|l| l[a] * l[b]).sum() };
            for c in 0..6 {
                let before = product(&q, c, c).sqrt();
                // deux passes : l'orthogonalité résiste à l'arrondi
                for _ in 0..2 {
                    for p in 0..c {
                        let along = product(&q, p, c);
                        r[p][c] += along;
                        q.iter_mut().flatten().for_each(|l| l[c] -= along * l[p]);
                    }
                }
                let norm = product(&q, c, c).sqrt();
                let kept = norm > 1e-9 * before;
                r[c][c] = if kept { norm } else { 0.0 };
                q.iter_mut().flatten().for_each(|l| l[c] = if kept { l[c] / norm } else { 0.0 });
            }
            (q, r)
        })
        .collect();
    let mut val = vec![[[0.0; 6]; B]; packet.len()];
    let mut coarse = Vec::with_capacity(count);
    for (members, (q, r)) in members.iter().zip(parts) {
        members.iter().zip(q).for_each(|(&i, q)| val[i] = q);
        coarse.push(r);
    }
    (Csr { start: (0..=packet.len()).collect(), col: packet.to_vec(), val, cols: count }, coarse)
}

/// `(I - ω D⁻¹ A) P` : les paquets voisins se recouvrent, les fonctions grossières deviennent continues.
fn smooth<const B: usize>(m: &Csr<B, B>, jacobi: &[Block<B, B>], omega: f64, p: &Csr<B, 6>) -> Csr<B, 6> {
    let mut out = m.times(p);
    let mut rows: Vec<(&[u32], &mut [Block<B, 6>])> = Vec::with_capacity(m.rows());
    let mut rest = &mut out.val[..];
    for i in 0..m.rows() {
        let range = out.start[i]..out.start[i + 1];
        let (row, tail) = rest.split_at_mut(range.len());
        rows.push((&out.col[range], row));
        rest = tail;
    }
    rows.par_iter_mut().enumerate().for_each(|(i, (cols, row))| {
        for (&c, block) in cols.iter().zip(row.iter_mut()) {
            let mut new = if c == p.col[i] { p.val[i] } else { [[0.0; 6]; B] };
            add_product(&mut new, &jacobi[i].map(|l| l.map(|v| -omega * v)), block);
            *block = new;
        }
    });
    out
}

const BAND: usize = 64;

/// Produit scalaire sur la longueur commune, déroulé par 8 pour être vectorisé.
fn inner(a: &[f64], b: &[f64]) -> f64 {
    let (a8, a_rest) = a.as_chunks::<8>();
    let (b8, _) = b.as_chunks::<8>();
    let mut sums = [0.0; 8];
    for (a, b) in a8.iter().zip(b8) {
        (0..8).for_each(|i| sums[i] += a[i] * b[i]);
    }
    let tail: f64 = a_rest.iter().zip(&b[8 * a8.len()..]).map(|(a, b)| a * b).sum();
    sums.iter().sum::<f64>() + tail
}

/// Factorisation dense du niveau le plus grossier.
struct Cholesky {
    n: usize,
    /// Triangle inférieur, par lignes
    l: Vec<f64>,
}

impl Cholesky {
    /// `stiffen` : mouvements sans raideur, auxquels on en donne une (sans effet sur le reste, qui leur est orthogonal).
    fn new<const B: usize>(m: &Csr<B, B>, stiffen: Option<&[Block<B, 6>]>) -> Self {
        let n = m.rows() * B;
        let mut l = vec![0.0; n * n];
        for i in 0..m.rows() {
            for (j, block) in m.row(i) {
                for (r, line) in block.iter().enumerate() {
                    l[(i * B + r) * n + j * B..][..B].copy_from_slice(line);
                }
            }
        }
        if let Some(modes) = stiffen {
            let gram: Block<6, 6> = from_fn(|a| from_fn(|b| modes.iter().flatten().map(|row| row[a] * row[b]).sum()));
            let inverse = invert(&gram);
            let scale = (0..n).map(|i| l[i * n + i]).fold(0.0, f64::max);
            let rows = modes.as_flattened();
            l.par_chunks_mut(n).zip(rows).for_each(|(line, row)| {
                let row = times_vector(&inverse, row);
                line.iter_mut()
                    .zip(rows)
                    .for_each(|(l, other)| *l += scale * row.iter().zip(other).map(|(a, b)| a * b).sum::<f64>());
            });
        }
        let original: Vec<f64> = (0..n).map(|i| l[i * n + i]).collect();
        // par bandes : un seul rendez-vous des fils par bande de colonnes
        for first in (0..n).step_by(BAND) {
            let last = (first + BAND).min(n);
            let (top, below) = l.split_at_mut(last * n);
            let eliminate = |row: &mut [f64], done: &[f64], k: usize| {
                let pivot_row = &done[k * n..][..=k];
                row[k] = (row[k] - inner(&row[..k], pivot_row)) / pivot_row[k];
            };
            for i in first..last {
                let (done, row) = top.split_at_mut(i * n);
                (first..i).for_each(|k| eliminate(row, done, k));
                row[i] = pivot(row[i] - inner(&row[..i], &row[..i]), original[i]);
            }
            below.par_chunks_mut(n).for_each(|row| (first..last).for_each(|k| eliminate(row, top, k)));
        }
        Self { n, l }
    }

    fn solve(&self, x: &mut [f64]) {
        let n = self.n;
        for i in 0..n {
            let row = &self.l[i * n..][..=i];
            x[i] = (x[i] - row[..i].iter().zip(&*x).map(|(l, x)| l * x).sum::<f64>()) / row[i];
        }
        for i in (0..n).rev() {
            let row = &self.l[i * n..][..=i];
            x[i] /= row[i];
            let xi = x[i];
            x[..i].iter_mut().zip(row).for_each(|(x, l)| *x -= l * xi);
        }
    }
}
