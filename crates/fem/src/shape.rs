//! Ce que le calcul de structure demande à une géométrie : où est la matière le long d'une droite, où est la paroi la plus
//! proche. Implémenté pour un maillage (`Bvh`) ; les tests l'implémentent pour des formes analytiques.

use aero_geom::Bvh;
use glam::{DVec3, Vec3};
use rayon::prelude::*;

/// Réseau de droites parallèles à `axis`, passant par les points `(u[i], v[j])` des axes `axis + 1` et `axis + 2` (modulo 3).
/// `u` et `v` sont croissants.
pub struct Lattice {
    pub axis: usize,
    pub u: Vec<f64>,
    pub v: Vec<f64>,
}

/// Intervalles de matière (disjoints, croissants) de chaque droite d'un réseau.
pub struct Spans {
    rows: Vec<Row>,
}

#[derive(Default)]
struct Row {
    start: Vec<u32>,
    spans: Vec<[f64; 2]>,
}

impl Spans {
    /// `line(u, v, out)` ajoute à `out` les intervalles de matière de la droite `(u, v)`.
    pub fn from_lines(lattice: &Lattice, line: impl Fn(f64, f64, &mut Vec<[f64; 2]>) + Sync) -> Self {
        let row = |&v: &f64| {
            let mut row = Row { start: vec![0], spans: Vec::new() };
            for &u in &lattice.u {
                line(u, v, &mut row.spans);
                row.start.push(row.spans.len() as u32);
            }
            row
        };
        Self { rows: lattice.v.par_iter().map(row).collect() }
    }

    /// Change d'unité : `x` devient `(x - origin) / unit`.
    pub fn rescale(&mut self, origin: f64, unit: f64) {
        self.rows.par_iter_mut().for_each(|r| r.spans.iter_mut().flatten().for_each(|x| *x = (*x - origin) / unit));
    }

    pub fn line(&self, u: usize, v: usize) -> &[[f64; 2]] {
        let row = &self.rows[v];
        &row.spans[row.start[u] as usize..row.start[u + 1] as usize]
    }
}

/// Plan tangent à la paroi au point le plus proche.
#[derive(Clone, Copy, Debug)]
pub struct Wall {
    pub point: DVec3,
    /// Normale unitaire dirigée vers la matière.
    pub inward: DVec3,
}

impl Wall {
    /// Profondeur d'un point sous ce plan, positive dans la matière.
    pub fn depth(&self, p: DVec3) -> f64 {
        (p - self.point).dot(self.inward)
    }
}

pub trait Shape: Sync {
    /// Coins minimal et maximal de la boîte englobante.
    fn bounds(&self) -> [DVec3; 2];
    fn spans(&self, lattice: &Lattice) -> Spans;
    /// Paroi la plus proche de `p`, si elle est à moins de `reach`.
    fn wall(&self, p: DVec3, reach: f64) -> Option<Wall>;
}

/// Traversée de la surface par une droite.
#[derive(Clone, Copy)]
struct Crossing {
    line: u32,
    exit: bool,
    at: f64,
}

/// Coordonnées d'un sommet dans le repère du réseau : `[le long de la droite, u, v]`.
type Corner = [f64; 3];

/// Coupe d'une arête par `v` : position `[le long, u]`, calculée dans un ordre canonique pour que les deux triangles qui
/// partagent l'arête trouvent exactement le même point (aucune droite ne passe entre eux, aucune ne compte double).
fn cut_edge(p: Corner, q: Corner, v: f64) -> [f64; 2] {
    let (lo, hi) = if p[2] < q[2] { (p, q) } else { (q, p) };
    let t = (v - lo[2]) / (hi[2] - lo[2]);
    [lo[0] + t * (hi[0] - lo[0]), lo[1] + t * (hi[1] - lo[1])]
}

/// Traversées d'un triangle par les droites de la rangée `v`.
fn cross_triangle(corners: [Corner; 3], u: &[f64], v: f64, out: &mut Vec<Crossing>) {
    let (mut up, mut down) = (None, None);
    for i in 0..3 {
        let (p, q) = (corners[i], corners[(i + 1) % 3]);
        if p[2] <= v && v < q[2] {
            up = Some(cut_edge(p, q, v));
        } else if q[2] <= v && v < p[2] {
            down = Some(cut_edge(p, q, v));
        }
    }
    let (Some(up), Some(down)) = (up, down) else { return };
    // arête montante à droite : normale vers les abscisses croissantes, la droite sort de la matière
    let exit = down[1] < up[1];
    let (left, right) = if exit { (down, up) } else { (up, down) };
    let first = u.partition_point(|&x| x < left[1]);
    for (i, &x) in u[first..].iter().take_while(|&&x| x < right[1]).enumerate() {
        let t = (x - left[1]) / (right[1] - left[1]);
        out.push(Crossing { line: (first + i) as u32, exit, at: left[0] + t * (right[0] - left[0]) });
    }
}

/// Intervalles où l'enroulement est positif : des composants qui se recouvrent sont réunis. Renvoie faux si le bilan des
/// entrées et des sorties n'est pas nul (maillage troué).
fn sweep(crossings: &mut [Crossing], out: &mut Vec<[f64; 2]>) -> bool {
    crossings.sort_unstable_by(|a, b| a.at.total_cmp(&b.at).then(a.exit.cmp(&b.exit)));
    let (mut winding, mut start) = (0, 0.0);
    for c in crossings.iter() {
        if c.exit {
            winding -= 1;
            if winding == 0 && c.at > start {
                out.push([start, c.at]);
            }
        } else {
            if winding == 0 {
                start = c.at;
            }
            winding += 1;
        }
    }
    winding == 0
}

impl Shape for Bvh {
    fn bounds(&self) -> [DVec3; 2] {
        let b = self.mesh().aabb();
        [b.min.as_dvec3(), b.max.as_dvec3()]
    }

    /// Balayage exact des triangles, rangée par rangée : bien plus rapide qu'un lancer de rayon par droite.
    fn spans(&self, lattice: &Lattice) -> Spans {
        let mesh = self.mesh();
        let axes = [lattice.axis, (lattice.axis + 1) % 3, (lattice.axis + 2) % 3];
        let corner = |p: Vec3| axes.map(|a| f64::from(p[a]));
        let mut by_row: Vec<Vec<u32>> = vec![Vec::new(); lattice.v.len()];
        for t in 0..mesh.triangles.len() {
            let v = mesh.triangle(t).map(|p| f64::from(p[axes[2]]));
            let first = lattice.v.partition_point(|&x| x < v[0].min(v[1]).min(v[2]));
            let last = lattice.v.partition_point(|&x| x < v[0].max(v[1]).max(v[2]));
            by_row[first..last].iter_mut().for_each(|r| r.push(t as u32));
        }
        let row = |(j, triangles): (usize, &Vec<u32>)| {
            let v = lattice.v[j];
            let mut crossings = Vec::new();
            for &t in triangles {
                cross_triangle(mesh.triangle(t as usize).map(corner), &lattice.u, v, &mut crossings);
            }
            crossings.sort_unstable_by_key(|c| c.line);
            let mut row = Row { start: Vec::with_capacity(lattice.u.len() + 1), spans: Vec::with_capacity(crossings.len() / 2) };
            row.start.push(0);
            let mut rest = &mut crossings[..];
            for (i, &u) in lattice.u.iter().enumerate() {
                let count = rest.iter().take_while(|c| c.line == i as u32).count();
                let (line, tail) = rest.split_at_mut(count);
                rest = tail;
                let before = row.spans.len();
                if !sweep(line, &mut row.spans) {
                    row.spans.truncate(before);
                    self.spans_by_winding(
                        line,
                        |x| {
                            let mut p = Vec3::ZERO;
                            [p[axes[0]], p[axes[1]], p[axes[2]]] = [x as f32, u as f32, v as f32];
                            p
                        },
                        &mut row.spans,
                    );
                }
                row.start.push(row.spans.len() as u32);
            }
            row
        };
        Spans { rows: by_row.par_iter().enumerate().map(row).collect() }
    }

    fn wall(&self, p: DVec3, reach: f64) -> Option<Wall> {
        let near = self.closest_point(p.as_vec3(), reach as f32)?;
        let point = near.point.as_dvec3();
        let normal = self.mesh().area_vector(near.tri as usize).as_dvec3().normalize_or_zero();
        let away = p - point;
        // sur une arête ou un sommet, la direction du point vaut mieux que la normale d'un des triangles
        let inward = match away.try_normalize() {
            Some(d) if away.length() > 1e-6 * reach => d * -d.dot(normal).signum(),
            _ => -normal,
        };
        Some(Wall { point, inward })
    }
}

trait WindingSpans {
    fn spans_by_winding(&self, line: &[Crossing], point: impl Fn(f64) -> Vec3, out: &mut Vec<[f64; 2]>);
}

impl WindingSpans for Bvh {
    /// Maillage troué : le nombre d'enroulement tranche entre deux traversées successives.
    fn spans_by_winding(&self, line: &[Crossing], point: impl Fn(f64) -> Vec3, out: &mut Vec<[f64; 2]>) {
        for pair in line.windows(2) {
            let [a, b] = [pair[0].at, pair[1].at];
            if b > a && self.is_inside(point(0.5 * (a + b))) {
                match out.last_mut() {
                    Some(last) if last[1] == a => last[1] = b,
                    _ => out.push([a, b]),
                }
            }
        }
    }
}
