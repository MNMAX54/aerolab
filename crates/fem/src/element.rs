//! Hexaèdre trilinéaire à modes incompatibles (Wilson-Taylor), intégré sur la seule matière présente dans la cellule.
//!
//! Sans dimension : cellule de côté 1, module d'Young 1. La raideur réelle vaut `E * h` fois celle-ci.
//! Nœud local `a` : bit 0 = côté +x, bit 1 = côté +y, bit 2 = côté +z.

use std::array::from_fn;

/// Moments de la matière d'une cellule : moyenne sur la cellule de `w x^i y^j z^k` (coordonnées locales de -1 à 1),
/// rangée à l'index `i + 3 j + 9 k` ; `w` est la raideur ou la masse volumique relative.
pub type Moments = [f64; 27];
pub type Matrix24 = [[f64; 24]; 24];

/// Index des moments d'ordre 1.
pub const FIRST: [usize; 3] = [1, 3, 9];

/// Cellule entièrement pleine.
pub const FULL: Moments = {
    let line = [1.0, 0.0, 1.0 / 3.0];
    let mut m = [0.0; 27];
    let mut i = 0;
    while i < 27 {
        m[i] = line[i % 3] * line[i / 3 % 3] * line[i / 9];
        i += 1;
    }
    m
};

/// Les 27 points d'intégration sont ceux de {-1, 0, 1}³.
const fn abscissa(q: usize, axis: usize) -> f64 {
    ([q % 3, q / 3 % 3, q / 9][axis]) as f64 - 1.0
}

const fn side(node: usize, axis: usize) -> f64 {
    if node >> axis & 1 == 1 { 1.0 } else { -1.0 }
}

/// `GRADIENTS[q][3 a + p]` = dérivée de la fonction de forme `a` selon l'axe `p` au point `q` (cellule de côté 1).
const GRADIENTS: [[f64; 24]; 27] = {
    let mut g = [[0.0; 24]; 27];
    let mut q = 0;
    while q < 27 {
        let mut i = 0;
        while i < 24 {
            let (a, p) = (i / 3, i % 3);
            let (r, s) = ((p + 1) % 3, (p + 2) % 3);
            g[q][i] = side(a, p) * (1.0 + side(a, r) * abscissa(q, r)) * (1.0 + side(a, s) * abscissa(q, s)) / 4.0;
            i += 1;
        }
        q += 1;
    }
    g
};

/// Poids aux 27 points qui redonnent exactement les 27 moments : toute intégrale de degré <= 2 par axe est exacte,
/// quelle que soit la forme de la matière dans la cellule.
fn fitted_weights(m: &Moments) -> [f64; 27] {
    let mut w = *m;
    for stride in FIRST {
        for i in (0..27).filter(|i| i / stride % 3 == 0) {
            let [m0, m1, m2] = [w[i], w[i + stride], w[i + 2 * stride]];
            w[i] = 0.5 * (m2 - m1);
            w[i + stride] = m0 - m2;
            w[i + 2 * stride] = 0.5 * (m2 + m1);
        }
    }
    w
}

/// Valeurs des 8 fonctions de forme en un point (coordonnées de cellule, 0 à 1 ; extrapolées au-delà).
pub fn shape_functions(t: [f64; 3]) -> [f64; 8] {
    from_fn(|a| (0..3).map(|p| if a >> p & 1 == 1 { t[p] } else { 1.0 - t[p] }).product())
}

/// Moyennes sur la cellule de `w N_a` et de `w N_a ξ_p` : `[a][0]` puis `[a][1 + p]` (coordonnées locales de -1 à 1).
pub fn shape_moments(m: &Moments) -> [[f64; 4]; 8] {
    let node = |a: usize, shift: usize| -> f64 {
        (0..8)
            .map(|term: usize| {
                let sign: f64 = (0..3).filter(|&p| term >> p & 1 == 1).map(|p| side(a, p)).product();
                let index: usize = (0..3).filter(|&p| term >> p & 1 == 1).map(|p| FIRST[p]).sum();
                sign * m[index + shift]
            })
            .sum::<f64>()
            / 8.0
    };
    from_fn(|a| [node(a, 0), node(a, FIRST[0]), node(a, FIRST[1]), node(a, FIRST[2])])
}

/// Vrai si une matière réelle peut avoir ces moments : l'énergie de tout déplacement de la cellule est alors positive.
/// Vérifié sur les produits deux à deux des fonctions que contiennent les gradients (1, ξ, η, ζ, ξη, ηζ, ζξ).
pub fn is_physical(m: &Moments) -> bool {
    const SPAN: [usize; 7] = [0, 1, 3, 9, 4, 12, 10];
    let mut l = [[0.0; 7]; 7];
    for i in 0..7 {
        for j in 0..=i {
            let s = m[SPAN[i] + SPAN[j]] - (0..j).map(|k| l[i][k] * l[j][k]).sum::<f64>();
            if i > j {
                l[i][j] = s / l[j][j];
            } else if s > 1e-9 * m[0] {
                l[i][i] = s.sqrt();
            } else {
                return false;
            }
        }
    }
    true
}

/// Contraintes dans la matière d'une cellule : moyenne et moments d'ordre 1 autour du centre de matière.
#[derive(Clone, Copy, Debug, Default)]
pub struct CellStress {
    pub mean: [f64; 6],
    /// `slope[p]` = moyenne de `(x_p - centre_p) σ`, en coordonnées locales de -1 à 1.
    pub slope: [[f64; 6]; 3],
}

/// Élasticité isotrope pour un module d'Young unité.
#[derive(Clone, Copy, Debug)]
pub struct Hexa {
    lambda: f64,
    mu: f64,
}

/// Modes incompatibles d'une cellule, factorisés pour la condensation statique.
pub struct Bubbles {
    /// Produits scalaires pondérés des 24 dérivées nodales et des 3 dérivées de bulles.
    gram: [[f64; 27]; 27],
    center: [f64; 3],
    weights: [f64; 27],
    /// Facteur de Cholesky de la raideur des bulles (9 x 9), et `L⁻¹ K_bulles,nœuds`.
    factor: [[f64; 9]; 9],
    coupling: [[f64; 24]; 9],
}

impl Hexa {
    pub fn new(poisson: f64) -> Self {
        Self { lambda: poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson)), mu: 0.5 / (1.0 + poisson) }
    }

    fn stress(&self, grad: &[[f64; 3]; 3]) -> [f64; 6] {
        let trace = self.lambda * (grad[0][0] + grad[1][1] + grad[2][2]);
        let shear = |i: usize, j: usize| self.mu * (grad[i][j] + grad[j][i]);
        [trace + shear(0, 0), trace + shear(1, 1), trace + shear(2, 2), shear(0, 1), shear(1, 2), shear(2, 0)]
    }

    /// Les dérivées de bulles sont recentrées sur la matière (moyenne nulle) : un état de contrainte uniforme ne les excite
    /// pas, le patch test passe donc aussi dans une cellule coupée.
    pub fn bubbles(&self, m: &Moments) -> Bubbles {
        let center = FIRST.map(|i| m[i] / m[0]);
        let weights = fitted_weights(m);
        let mut gram = [[0.0; 27]; 27];
        for (q, w) in weights.iter().enumerate() {
            let f: [f64; 27] = from_fn(|i| if i < 24 { GRADIENTS[q][i] } else { abscissa(q, i - 24) - center[i - 24] });
            for (row, fi) in gram.iter_mut().zip(f) {
                let wf = w * fi;
                if wf != 0.0 {
                    row.iter_mut().zip(f).for_each(|(g, fj)| *g += wf * fj);
                }
            }
        }
        let Self { lambda, mu } = *self;
        let is = |b: bool, v: f64| if b { v } else { 0.0 };
        // bulle `p`, composante `k` : ligne 3 p + k
        let mut factor: [[f64; 9]; 9] = from_fn(|i| {
            let (p, k) = (i / 3, i % 3);
            from_fn(|j| {
                let (q, l) = (j / 3, j % 3);
                let s = gram[24 + p][24 + q];
                s * (is(k == p && l == q, lambda) + is(l == p && k == q, mu) + is(k == l && p == q, mu))
            })
        });
        let mut coupling: [[f64; 24]; 9] = from_fn(|i| {
            let (p, l) = (i / 3, i % 3);
            let g = &gram[24 + p];
            from_fn(|j| {
                let (a, k) = (j / 3, j % 3);
                is(l == p, lambda * g[j]) + is(k == p, mu * g[3 * a + l]) + is(k == l, mu * g[3 * a + p])
            })
        });
        // Cholesky ; un mode sans énergie propre (matière réduite à un plan ou à un fil) est simplement retiré
        let scale: [f64; 9] = from_fn(|i| factor[i][i]);
        for i in 0..9 {
            for j in 0..=i {
                let s = factor[i][j] - (0..j).map(|k| factor[i][k] * factor[j][k]).sum::<f64>();
                factor[i][j] = if i == j {
                    if s > 1e-10 * scale[i].max(1e-30) { s.sqrt() } else { f64::INFINITY }
                } else {
                    s / factor[j][j]
                };
            }
            for c in 0..24 {
                let s = coupling[i][c] - (0..i).map(|k| factor[i][k] * coupling[k][c]).sum::<f64>();
                coupling[i][c] = s / factor[i][i];
            }
        }
        Bubbles { gram, center, weights, factor, coupling }
    }

    /// Raideur de la cellule, modes incompatibles condensés.
    pub fn stiffness(&self, m: &Moments) -> Matrix24 {
        let b = self.bubbles(m);
        let mut k = [[0.0; 24]; 24];
        for a in 0..8 {
            for c in 0..8 {
                let g: [[f64; 3]; 3] = from_fn(|i| from_fn(|j| b.gram[3 * a + i][3 * c + j]));
                let trace = self.mu * (g[0][0] + g[1][1] + g[2][2]);
                for i in 0..3 {
                    for j in 0..3 {
                        k[3 * a + i][3 * c + j] = self.lambda * g[i][j] + self.mu * g[j][i] + if i == j { trace } else { 0.0 };
                    }
                }
            }
        }
        for y in &b.coupling {
            for (row, yi) in k.iter_mut().zip(y) {
                row.iter_mut().zip(y).for_each(|(k, yj)| *k -= yi * yj);
            }
        }
        k
    }

    /// Contraintes de la cellule pour des déplacements nodaux donnés (en unités de cellule).
    pub fn cell_stress(&self, b: &Bubbles, u: &[[f64; 3]; 8]) -> CellStress {
        let total: f64 = b.weights.iter().sum();
        let mut alpha: [f64; 9] = from_fn(|i| -b.coupling[i].iter().zip(u.as_flattened()).map(|(y, u)| y * u).sum::<f64>());
        for i in (0..9).rev() {
            let s = alpha[i] - (i + 1..9).map(|k| b.factor[k][i] * alpha[k]).sum::<f64>();
            alpha[i] = s / b.factor[i][i];
        }
        let mut out = CellStress::default();
        for (q, w) in b.weights.iter().enumerate() {
            let x: [f64; 3] = from_fn(|p| abscissa(q, p) - b.center[p]);
            let grad: [[f64; 3]; 3] = from_fn(|k| {
                from_fn(|p| (0..8).map(|a| u[a][k] * GRADIENTS[q][3 * a + p]).sum::<f64>() + alpha[3 * p + k] * x[p])
            });
            for (c, s) in self.stress(&grad).into_iter().enumerate() {
                out.mean[c] += w / total * s;
                (0..3).for_each(|p| out.slope[p][c] += w / total * x[p] * s);
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Moments d'un nuage de points pesants : une matière quelconque, y compris très partielle.
    fn cloud(points: &[[f64; 3]]) -> Moments {
        from_fn(|m| {
            let e = [m % 3, m / 3 % 3, m / 9];
            points.iter().map(|x| (0..3).map(|p| x[p].powi(e[p] as i32)).product::<f64>()).sum::<f64>() / 1000.0
        })
    }

    fn wedge() -> Moments {
        let mut points = Vec::new();
        for i in 0..1000 {
            let x: [f64; 3] = from_fn(|p| 2.0 * ([i % 10, i / 10 % 10, i / 100][p] as f64 + 0.5) / 10.0 - 1.0);
            if x[0] + 0.7 * x[1] - 0.4 * x[2] < -0.3 {
                points.push(x);
            }
        }
        cloud(&points)
    }

    fn nodal(f: impl Fn([f64; 3]) -> [f64; 3]) -> [[f64; 3]; 8] {
        from_fn(|a| f(from_fn(|p| 0.5 * side(a, p))))
    }

    #[test]
    fn full_moments_are_those_of_the_cube() {
        let n = 200;
        let line: Vec<f64> = (0..n).map(|i| 2.0 * (i as f64 + 0.5) / n as f64 - 1.0).collect();
        let mean = |e: i32| line.iter().map(|x| x.powi(e)).sum::<f64>() / n as f64;
        for (i, m) in FULL.iter().enumerate() {
            let expected = mean((i % 3) as i32) * mean((i / 3 % 3) as i32) * mean((i / 9) as i32);
            assert!((m - expected).abs() < 1e-4);
        }
    }

    #[test]
    fn stiffness_is_symmetric_and_ignores_rigid_motion() {
        let hexa = Hexa::new(0.3);
        for m in [FULL, wedge()] {
            let k = hexa.stiffness(&m);
            let motions =
                [nodal(|_| [1.0, -2.0, 0.5]), nodal(|x| [x[1] - 2.0 * x[2], -x[0] + 3.0 * x[2], 2.0 * x[0] - 3.0 * x[1]])];
            for u in &motions {
                for row in &k {
                    let f: f64 = row.iter().zip(u.as_flattened()).map(|(k, u)| k * u).sum();
                    assert!(f.abs() < 1e-13, "force parasite {f}");
                }
            }
            for i in 0..24 {
                for j in 0..24 {
                    assert!((k[i][j] - k[j][i]).abs() < 1e-14);
                }
            }
        }
    }

    /// Patch test élémentaire : un champ linéaire donne la contrainte exacte et uniforme, et l'énergie exacte.
    #[test]
    fn linear_field_is_exact_in_a_cut_cell() {
        let hexa = Hexa::new(0.3);
        let g = [[1.0, 0.4, -0.2], [0.1, -0.5, 0.3], [0.6, 0.2, 0.7]];
        let u = nodal(|x| from_fn(|k| (0..3).map(|p| g[k][p] * x[p]).sum()));
        let expected = hexa.stress(&g);
        for m in [FULL, wedge()] {
            let s = hexa.cell_stress(&hexa.bubbles(&m), &u);
            for c in 0..6 {
                assert!((s.mean[c] - expected[c]).abs() < 1e-12);
                assert!(s.slope.iter().all(|t| t[c].abs() < 1e-12));
            }
            let k = hexa.stiffness(&m);
            let flat = u.as_flattened();
            let energy: f64 = (0..24).map(|i| flat[i] * k[i].iter().zip(flat).map(|(k, u)| k * u).sum::<f64>()).sum();
            let density: f64 = expected[0] * g[0][0]
                + expected[1] * g[1][1]
                + expected[2] * g[2][2]
                + expected[3] * (g[0][1] + g[1][0])
                + expected[4] * (g[1][2] + g[2][1])
                + expected[5] * (g[2][0] + g[0][2]);
            assert!((energy - m[0] * density).abs() < 1e-12);
        }
    }

    /// Flexion pure : un seul élément dans l'épaisseur donne le moment exact `E I κ` (contrainte plane, I = 1/12).
    #[test]
    fn pure_bending_has_no_locking() {
        let hexa = Hexa::new(0.3);
        // flexion anticlastique exacte : u = -κ x z, v = ν κ y z, w = κ/2 (x² - ν y² + ν z²), constante aux nœuds
        let u = nodal(|x| [-x[0] * x[2], 0.3 * x[1] * x[2], 0.0]);
        let s = hexa.cell_stress(&hexa.bubbles(&FULL), &u);
        assert!((s.slope[2][0] + 0.5 / 3.0).abs() < 1e-12, "{:?}", s.slope);
        assert!(s.slope[2][1].abs() < 1e-12 && s.slope[2][2].abs() < 1e-12);
        let k = hexa.stiffness(&FULL);
        let flat = u.as_flattened();
        let energy: f64 = (0..24).map(|i| flat[i] * k[i].iter().zip(flat).map(|(k, u)| k * u).sum::<f64>()).sum();
        assert!((energy - 1.0 / 12.0).abs() < 1e-12, "{energy}");
    }
}
