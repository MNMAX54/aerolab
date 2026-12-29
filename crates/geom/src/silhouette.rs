//! Aire projetée (maître-couple, surface alaire vue de dessus...).

use crate::TriMesh;
use glam::{DVec2, Vec3};
use rayon::prelude::*;

/// Aire de l'ombre portée par l'objet le long de `dir` (union des triangles, sans double compte), en m².
/// `resolution` = nombre de pixels le long du plus grand côté de la projection (1024 est un bon défaut).
///
/// Un pixel est couvert si son centre l'est : l'aire est nulle si `dir` est nul ou si l'objet est vu par la tranche.
pub fn projected_area(mesh: &TriMesh, dir: Vec3, resolution: usize) -> f64 {
    let Some(dir) = dir.as_dvec3().try_normalize() else { return 0.0 };
    let (u, v) = dir.any_orthonormal_pair();
    let project = |p: &Vec3| DVec2::new(p.as_dvec3().dot(u), p.as_dvec3().dot(v));
    let used = mesh.triangles.iter().flatten().map(|&i| project(&mesh.positions[i as usize]));
    let (lo, hi) = used.fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(lo, hi), p| (lo.min(p), hi.max(p)));
    let size = hi - lo;
    if mesh.is_empty() || size.min_element() <= 0.0 {
        return 0.0;
    }
    let pixel = size.max_element() / resolution.clamp(16, 16_384) as f64;
    let mask = Mask { width: (size.x / pixel).ceil() as usize, height: (size.y / pixel).ceil() as usize };
    let points: Vec<DVec2> = mesh.positions.par_iter().map(|p| (project(p) - lo) / pixel).collect();
    let chunk = mesh.triangles.len().div_ceil(rayon::current_num_threads()).max(1024);
    let covered = mesh
        .triangles
        .par_chunks(chunk)
        .map(|triangles| {
            let mut bits = vec![0_u64; mask.words()];
            triangles.iter().for_each(|t| mask.fill(&mut bits, t.map(|i| points[i as usize])));
            bits
        })
        .reduce_with(|mut a, b| {
            a.iter_mut().zip(b).for_each(|(a, b)| *a |= b);
            a
        })
        .unwrap_or_default();
    let count: u64 = covered.par_iter().map(|w| u64::from(w.count_ones())).sum();
    count as f64 * pixel * pixel
}

/// Image d'un bit par pixel, rangée ligne par ligne.
#[derive(Clone, Copy)]
struct Mask {
    width: usize,
    height: usize,
}

impl Mask {
    fn stride(self) -> usize {
        self.width.div_ceil(64)
    }
    fn words(self) -> usize {
        self.stride() * self.height
    }
    /// Noircit les pixels dont le centre est dans le triangle, ligne par ligne.
    fn fill(self, bits: &mut [u64], corners: [DVec2; 3]) {
        // premier centre de pixel à droite de x
        let index = |x: f64, max: usize| (x - 0.5).ceil().clamp(0.0, max as f64) as usize;
        let ys = corners.map(|p| p.y);
        let rows = index(ys[0].min(ys[1]).min(ys[2]), self.height)..index(ys[0].max(ys[1]).max(ys[2]), self.height);
        for row in rows {
            let y = row as f64 + 0.5;
            let (mut from, mut to) = (f64::INFINITY, f64::NEG_INFINITY);
            for k in 0..3 {
                let (a, b) = (corners[k], corners[(k + 1) % 3]);
                if (a.y <= y) != (b.y <= y) {
                    let x = a.x + (b.x - a.x) * ((y - a.y) / (b.y - a.y));
                    (from, to) = (from.min(x), to.max(x));
                }
            }
            if from <= to {
                set_range(&mut bits[row * self.stride()..], index(from, self.width), index(to, self.width));
            }
        }
    }
}

/// Met à 1 les bits `from..to`.
fn set_range(bits: &mut [u64], from: usize, to: usize) {
    if from >= to {
        return;
    }
    let (first, last) = (from / 64, (to - 1) / 64);
    let head = u64::MAX << (from % 64);
    let tail = u64::MAX >> (63 - (to - 1) % 64);
    if first == last {
        bits[first] |= head & tail;
    } else {
        bits[first] |= head;
        bits[first + 1..last].fill(u64::MAX);
        bits[last] |= tail;
    }
}
