//! Matrices creuses par blocs et vecteurs, en parallèle et de façon déterministe (résultat indépendant du nombre de fils).

use rayon::prelude::*;

pub type Block<const R: usize, const C: usize> = [[f64; C]; R];

/// Taille fixe des paquets : les sommes partielles ne dépendent pas du découpage choisi par rayon.
const CHUNK: usize = 2048;

/// Matrice creuse rangée par lignes, blocs de `R` x `C`.
pub struct Csr<const R: usize, const C: usize> {
    pub start: Vec<usize>,
    pub col: Vec<u32>,
    pub val: Vec<Block<R, C>>,
    /// Nombre de colonnes (en blocs)
    pub cols: usize,
}

impl<const R: usize, const C: usize> Csr<R, C> {
    pub fn rows(&self) -> usize {
        self.start.len() - 1
    }

    pub fn row(&self, i: usize) -> impl Iterator<Item = (usize, &Block<R, C>)> {
        let range = self.start[i]..self.start[i + 1];
        self.col[range.clone()].iter().map(|&c| c as usize).zip(&self.val[range])
    }

    /// `f(ligne, produit de la ligne par x)` pour chaque ligne, écrit dans `out`.
    pub fn apply(&self, x: &[[f64; C]], out: &mut [[f64; R]], f: impl Fn(usize, [f64; R]) -> [f64; R] + Sync) {
        out.par_chunks_mut(CHUNK).enumerate().for_each(|(chunk, out)| {
            for (i, out) in out.iter_mut().enumerate() {
                let i = chunk * CHUNK + i;
                let mut sum = [0.0; R];
                for (j, block) in self.row(i) {
                    let x = &x[j];
                    // le produit du bloc d'abord : une seule addition par bloc dans la chaîne de dépendance
                    for (s, line) in sum.iter_mut().zip(block) {
                        *s += (1..C).fold(line[0] * x[0], |t, c| line[c].mul_add(x[c], t));
                    }
                }
                *out = f(i, sum);
            }
        });
    }

    pub fn transposed(&self) -> Csr<C, R> {
        let mut start = vec![0usize; self.cols + 1];
        for &c in &self.col {
            start[c as usize + 1] += 1;
        }
        for i in 0..self.cols {
            start[i + 1] += start[i];
        }
        let mut next = start.clone();
        let mut col = vec![0; self.col.len()];
        let mut val = vec![[[0.0; R]; C]; self.val.len()];
        for i in 0..self.rows() {
            for (j, block) in self.row(i) {
                let at = next[j];
                next[j] += 1;
                col[at] = i as u32;
                val[at] = std::array::from_fn(|c| std::array::from_fn(|r| block[r][c]));
            }
        }
        Csr { start, col, val, cols: self.rows() }
    }

    /// Produit `self * other` (algorithme de Gustavson, ligne par ligne).
    pub fn times<const D: usize>(&self, other: &Csr<C, D>) -> Csr<R, D> {
        type Part<const R: usize, const D: usize> = (Vec<usize>, Vec<u32>, Vec<Block<R, D>>);
        let rows: Vec<usize> = (0..self.rows()).collect();
        let parts: Vec<Part<R, D>> = rows
            .par_chunks(CHUNK)
            .map_init(
                || vec![usize::MAX; other.cols],
                |place, rows| {
                    let (mut lengths, mut col, mut val) = (Vec::with_capacity(rows.len()), Vec::new(), Vec::new());
                    for &i in rows {
                        let first = col.len();
                        for (k, a) in self.row(i) {
                            for (j, b) in other.row(k) {
                                if place[j] == usize::MAX {
                                    place[j] = col.len();
                                    col.push(j as u32);
                                    val.push([[0.0; D]; R]);
                                }
                                add_product(&mut val[place[j]], a, b);
                            }
                        }
                        col[first..].iter().for_each(|&j| place[j as usize] = usize::MAX);
                        lengths.push(col.len() - first);
                    }
                    (lengths, col, val)
                },
            )
            .collect();
        let entries = parts.iter().map(|p| p.1.len()).sum();
        let mut out =
            Csr { start: vec![0], col: Vec::with_capacity(entries), val: Vec::with_capacity(entries), cols: other.cols };
        for (lengths, col, val) in parts {
            for n in lengths {
                out.start.push(out.start[out.start.len() - 1] + n);
            }
            out.col.extend(col);
            out.val.extend(val);
        }
        out
    }
}

pub fn add_product<const R: usize, const K: usize, const C: usize>(out: &mut Block<R, C>, a: &Block<R, K>, b: &Block<K, C>) {
    for (out, a) in out.iter_mut().zip(a) {
        for (a, b) in a.iter().zip(b) {
            for (o, b) in out.iter_mut().zip(b) {
                *o += a * b;
            }
        }
    }
}

pub fn times_vector<const R: usize, const C: usize>(m: &Block<R, C>, x: &[f64; C]) -> [f64; R] {
    std::array::from_fn(|r| m[r].iter().zip(x).map(|(m, x)| m * x).sum())
}

pub fn norm2<const R: usize, const C: usize>(m: &Block<R, C>) -> f64 {
    m.iter().flatten().map(|x| x * x).sum()
}

/// Inverse d'un bloc symétrique positif ; une direction sans raideur est ignorée (ligne et colonne nulles).
pub fn invert<const B: usize>(m: &Block<B, B>) -> Block<B, B> {
    let mut l = *m;
    for i in 0..B {
        for j in 0..=i {
            let s = l[i][j] - (0..j).map(|k| l[i][k] * l[j][k]).sum::<f64>();
            l[i][j] = if i == j { pivot(s, m[i][i]) } else { s / l[j][j] };
        }
    }
    let mut inverse = [[0.0; B]; B];
    for c in 0..B {
        let mut x = [0.0; B];
        for i in c..B {
            let unit = if i == c { 1.0 } else { 0.0 };
            x[i] = (unit - (c..i).map(|k| l[i][k] * x[k]).sum::<f64>()) / l[i][i];
        }
        for i in (0..B).rev() {
            x[i] = (x[i] - (i + 1..B).map(|k| l[k][i] * x[k]).sum::<f64>()) / l[i][i];
        }
        (0..B).for_each(|r| inverse[r][c] = x[r]);
    }
    inverse
}

/// Racine du pivot de Cholesky ; infinie si le pivot n'est que de l'arrondi, ce qui retire l'inconnue du système.
pub fn pivot(s: f64, diagonal: f64) -> f64 {
    if s > 1e-12 * diagonal && s > 0.0 { s.sqrt() } else { f64::INFINITY }
}

pub fn dot<const B: usize>(a: &[[f64; B]], b: &[[f64; B]]) -> f64 {
    let part =
        |(a, b): (&[[f64; B]], &[[f64; B]])| -> f64 { a.as_flattened().iter().zip(b.as_flattened()).map(|(a, b)| a * b).sum() };
    a.par_chunks(CHUNK).zip(b.par_chunks(CHUNK)).map(part).collect::<Vec<f64>>().iter().sum()
}

/// `y = b y + a x`
pub fn combine_into<const B: usize>(y: &mut [[f64; B]], b: f64, a: f64, x: &[[f64; B]]) {
    y.par_chunks_mut(CHUNK).zip(x.par_chunks(CHUNK)).for_each(|(y, x)| {
        y.as_flattened_mut().iter_mut().zip(x.as_flattened()).for_each(|(y, x)| *y = b * *y + a * x);
    });
}
