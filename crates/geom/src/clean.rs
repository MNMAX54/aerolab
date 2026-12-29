//! Nettoyage d'un maillage brut : soudure, triangles dégénérés, doublons, orientation cohérente.

use crate::topology::{Edges, Forest, ParityForest};
use crate::{Aabb, Bvh, TriMesh};
use glam::{DVec3, Vec3};
use rayon::prelude::*;
use std::sync::Arc;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshReport {
    pub triangles_in: usize,
    pub triangles_out: usize,
    pub vertices: usize,
    pub degenerate_removed: usize,
    pub duplicates_removed: usize,
    /// Arêtes portées par un seul triangle (trous).
    pub open_edges: usize,
    /// Arêtes portées par plus de deux triangles.
    pub non_manifold_edges: usize,
    pub components: usize,
    pub flipped_triangles: usize,
    /// Fermé et orienté de façon cohérente.
    pub watertight: bool,
}

/// Distance de soudure, rapportée à la diagonale de l'objet.
const WELD: f32 = 1e-6;
/// Au-delà de cette part de triangles opposés deux à deux, le fichier a été exporté en « double face ».
const DOUBLE_SIDED: f64 = 0.9;

/// Soude les sommets, retire les triangles inutilisables et oriente les normales vers l'extérieur.
///
/// Un composant fermé contenu dans un autre garde son sens *par rapport à celui-ci* : tourné vers l'intérieur c'est une cavité,
/// vers l'extérieur un solide noyé dans l'autre.
pub fn clean(raw: &TriMesh) -> (TriMesh, MeshReport) {
    let finite = |t: &[u32; 3]| t.iter().all(|&v| raw.positions[v as usize].is_finite());
    let corners = raw.triangles.iter().filter(|t| finite(t)).flatten().map(|&v| raw.positions[v as usize]);
    let tolerance = Aabb::from_points(corners).diagonal() * WELD;
    let (label, count) = weld(&raw.positions, tolerance);
    let mut positions = vec![Vec3::ZERO; count];
    for (p, &l) in raw.positions.iter().zip(&label).rev() {
        positions[l as usize] = *p;
    }
    let mut triangles: Vec<[u32; 3]> =
        raw.triangles.par_iter().filter(|t| finite(t)).map(|t| t.map(|v| label[v as usize])).filter(is_proper).collect();
    unfold_flat(&positions, &mut triangles, tolerance);
    let degenerate_removed = raw.triangles.len() - triangles.len();
    let duplicates_removed = remove_duplicates(&mut triangles);

    let edges = Edges::new(&triangles);
    let flipped_triangles = orient(&positions, &mut triangles, &edges);
    // les demi-arêtes changent de numéro quand on retourne un triangle
    let edges = if flipped_triangles > 0 { Edges::new(&triangles) } else { edges };
    let mut pieces = Forest::new(triangles.len());
    let (mut open_edges, mut non_manifold_edges, mut balanced) = (0, 0, true);
    for edge in edges.iter() {
        open_edges += usize::from(edge.len() == 1);
        non_manifold_edges += usize::from(edge.len() > 2);
        balanced &= 2 * edge.iter().filter(|h| h.forward(&triangles)).count() == edge.len();
        for pair in edge.windows(2) {
            pieces.union(pair[0].triangle() as u32, pair[1].triangle() as u32);
        }
    }
    let mesh = compact(&positions, triangles);
    let report = MeshReport {
        triangles_in: raw.triangles.len(),
        triangles_out: mesh.triangles.len(),
        vertices: mesh.positions.len(),
        degenerate_removed,
        duplicates_removed,
        open_edges,
        non_manifold_edges,
        components: pieces.labels().1,
        flipped_triangles,
        watertight: balanced && !mesh.is_empty(),
    };
    (mesh, report)
}

fn is_proper(&[a, b, c]: &[u32; 3]) -> bool {
    a != b && b != c && c != a
}

/// Confond les points distants de `tolerance` au plus : (numéro de chaque point, nombre de points distincts), numérotés dans
/// l'ordre d'apparition. Un point se rattache au premier représentant assez proche, donc sans réaction en chaîne.
pub(crate) fn weld(points: &[Vec3], tolerance: f32) -> (Vec<u32>, usize) {
    const NONE: u32 = u32::MAX;
    let origin = Aabb::from_points(points.iter().copied().filter(|p| p.is_finite())).min.as_dvec3();
    let tol = f64::from(tolerance.max(f32::MIN_POSITIVE)) * 1.0001;
    // case large devant la tolérance : la plupart des points n'ont qu'une case à visiter
    let per_cell = 1.0 / (8.0 * tol);
    let buckets = points.len().max(8).next_power_of_two();
    let shift = 64 - buckets.trailing_zeros();
    let bucket = |x: i64, y: i64, z: i64| {
        let mixed = (x as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
            ^ (y as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F).rotate_left(21)
            ^ (z as u64).wrapping_mul(0x1656_67B1_9E37_79F9).rotate_left(42);
        (mixed.wrapping_mul(0xFF51_AFD7_ED55_8CCD) >> shift) as usize
    };
    // listes chaînées de représentants ; deux cases qui partagent une liste ne coûtent que des comparaisons en trop
    let mut head = vec![NONE; buckets];
    let mut kept: Vec<(Vec3, u32)> = Vec::with_capacity(points.len() / 4);
    let mut label = Vec::with_capacity(points.len());
    // un point non fini (NaN) reste à part
    let is_apart = |a: Vec3, b: Vec3| {
        let d2 = a.distance_squared(b);
        d2.is_nan() || d2 > tolerance * tolerance
    };
    for &p in points {
        let q = p.as_dvec3() - origin;
        let cell = |v: DVec3| (v * per_cell).floor().as_i64vec3();
        let (home, lo, hi) = (cell(q), cell(q - tol), cell(q + tol));
        let find = |x, y, z| {
            let mut i = head[bucket(x, y, z)];
            while i != NONE && is_apart(kept[i as usize].0, p) {
                i = kept[i as usize].1;
            }
            (i != NONE).then_some(i)
        };
        let known = find(home.x, home.y, home.z)
            .or_else(|| (lo.z..=hi.z).find_map(|z| (lo.y..=hi.y).find_map(|y| (lo.x..=hi.x).find_map(|x| find(x, y, z)))));
        label.push(known.unwrap_or_else(|| {
            let slot = &mut head[bucket(home.x, home.y, home.z)];
            kept.push((p, *slot));
            *slot = kept.len() as u32 - 1;
            *slot
        }));
    }
    (label, kept.len())
}

/// Supprime les triangles aplatis (trois sommets alignés) sans ouvrir la surface : le sommet du milieu est inséré dans le
/// triangle voisin de la grande arête, qui est coupé en deux.
fn unfold_flat(positions: &[Vec3], triangles: &mut Vec<[u32; 3]>, tolerance: f32) {
    const PASSES: usize = 8;
    let longest = |t: &[u32; 3]| {
        let p = t.map(|v| positions[v as usize].as_dvec3());
        let length = [0, 1, 2].map(|k| p[k].distance(p[(k + 1) % 3]));
        let k = (0..3).max_by(|&i, &j| length[i].total_cmp(&length[j])).unwrap_or(0);
        (k, (p[1] - p[0]).cross(p[2] - p[0]).length() / length[k])
    };
    let is_flat = |t: &[u32; 3]| longest(t).1 <= f64::from(tolerance);
    for _ in 0..PASSES {
        let flat: Vec<usize> = (0..triangles.len()).into_par_iter().filter(|&i| is_flat(&triangles[i])).collect();
        if flat.is_empty() {
            return;
        }
        let edges = Edges::new(triangles);
        let mut touched = vec![false; triangles.len()];
        for t in flat {
            let k = longest(&triangles[t]).0;
            let neighbour = edges.twin(triangles, t, k).filter(|&n| !touched[t] && !touched[n]);
            let Some(n) = neighbour else { continue };
            let [a, b, middle] = [0, 1, 2].map(|i| triangles[t][(k + i) % 3]);
            let half = |end: u32| triangles[n].map(|v| if v == end { middle } else { v });
            (triangles[t], triangles[n]) = (half(a), half(b));
            (touched[t], touched[n]) = (true, true);
        }
        triangles.retain(is_proper);
    }
    triangles.retain(|t| !is_flat(t));
}

/// Retire les triangles répétés dans le même sens. Deux triangles confondus et opposés sont gardés (face commune à deux
/// solides), sauf si tout le fichier est ainsi doublé.
fn remove_duplicates(triangles: &mut Vec<[u32; 3]>) -> usize {
    let sorted = |t: [u32; 3]| {
        let mut s = t;
        s.sort_unstable();
        s
    };
    let is_even = |t: [u32; 3]| {
        let s = sorted(t);
        t == s || t == [s[1], s[2], s[0]] || t == [s[2], s[0], s[1]]
    };
    let mut order: Vec<([u32; 3], bool, u32)> =
        triangles.par_iter().enumerate().map(|(i, &t)| (sorted(t), is_even(t), i as u32)).collect();
    order.par_sort_unstable();
    let twins = |keep_opposite: bool| {
        let same = move |a: &([u32; 3], bool, u32), b: &([u32; 3], bool, u32)| a.0 == b.0 && !(keep_opposite && a.1 != b.1);
        order.windows(2).filter(move |w| same(&w[0], &w[1])).map(|w| w[1].2 as usize)
    };
    let repeated = twins(true).count();
    let opposite = twins(false).count() - repeated;
    let double_sided = (2 * opposite) as f64 >= DOUBLE_SIDED * (triangles.len() - repeated) as f64;
    let mut drop = vec![false; triangles.len()];
    twins(!double_sided).for_each(|i| drop[i] = true);
    let before = triangles.len();
    let mut dropped = drop.into_iter();
    triangles.retain(|_| !dropped.next().unwrap_or(false));
    before - triangles.len()
}

/// Nappe : triangles reliés par des arêtes ordinaires (deux triangles), orientés ensemble.
#[derive(Clone)]
struct Patch {
    bounds: Aabb,
    closed: bool,
    area: f64,
    centroid: DVec3,
    volume: f64,
}

/// Oriente chaque nappe de façon cohérente puis vers l'extérieur ; renvoie le nombre de triangles retournés.
fn orient(positions: &[Vec3], triangles: &mut [[u32; 3]], edges: &Edges) -> usize {
    let mut forest = ParityForest::new(triangles.len());
    let mut twisted = Vec::new();
    for edge in edges.iter() {
        if let &[a, b] = edge {
            let odd = a.forward(triangles) == b.forward(triangles);
            if !forest.union(a.triangle() as u32, b.triangle() as u32, odd) {
                twisted.push(a.triangle());
            }
        }
    }
    let (patch_of, odd, count) = forest.labels();
    // chaque nappe garde le sens de la majorité de ses triangles
    let mut votes = vec![0_i64; count];
    for (&p, &o) in patch_of.iter().zip(&odd) {
        votes[p as usize] += if o { -1 } else { 1 };
    }
    let mut flip: Vec<bool> = patch_of.iter().zip(&odd).map(|(&p, &o)| o != (votes[p as usize] < 0)).collect();
    let mut patches = measure(positions, triangles, &patch_of, &flip, count);
    for t in twisted {
        patches[patch_of[t] as usize].closed = false;
    }
    for edge in edges.iter() {
        let direction = |i: usize| if edge[i].forward(triangles) == flip[edge[i].triangle()] { -1 } else { 1 };
        for i in 0..edge.len() {
            let p = patch_of[edge[i].triangle()];
            let net: i32 = (0..edge.len()).filter(|&j| patch_of[edge[j].triangle()] == p).map(direction).sum();
            patches[p as usize].closed &= net == 0;
        }
    }
    let inward = inward_patches(positions, triangles, &patch_of, &patches);
    for (f, &p) in flip.iter_mut().zip(&patch_of) {
        *f ^= inward[p as usize];
    }
    for (t, _) in triangles.iter_mut().zip(&flip).filter(|(_, f)| **f) {
        t.swap(1, 2);
    }
    flip.iter().filter(|&&f| f).count()
}

fn measure(positions: &[Vec3], triangles: &[[u32; 3]], patch_of: &[u32], flip: &[bool], count: usize) -> Vec<Patch> {
    let empty = Patch { bounds: Aabb::EMPTY, closed: true, area: 0.0, centroid: DVec3::ZERO, volume: 0.0 };
    let mut patches = vec![empty; count];
    let corners = |t: &[u32; 3]| t.map(|v| positions[v as usize].as_dvec3());
    for (t, &p) in triangles.iter().zip(patch_of) {
        let [a, b, c] = corners(t);
        let patch = &mut patches[p as usize];
        let area = (b - a).cross(c - a).length() * 0.5;
        patch.area += area;
        patch.centroid += (a + b + c) * (area / 3.0);
        patch.bounds = t.iter().fold(patch.bounds, |bounds, &v| bounds.including(positions[v as usize]));
    }
    for p in &mut patches {
        p.centroid /= p.area.max(f64::MIN_POSITIVE);
    }
    for ((t, &p), &f) in triangles.iter().zip(patch_of).zip(flip) {
        let patch = &mut patches[p as usize];
        let [a, b, c] = corners(t).map(|v| v - patch.centroid);
        patch.volume += a.dot(b.cross(c)) / if f { -6.0 } else { 6.0 };
    }
    patches
}

/// Nappes à retourner. Une nappe fermée suit la plus grosse nappe fermée qui la contient, ou à défaut son propre volume signé.
/// Une nappe ouverte n'est retournée que si elle enveloppe nettement un volume (solide troué).
fn inward_patches(positions: &[Vec3], triangles: &[[u32; 3]], patch_of: &[u32], patches: &[Patch]) -> Vec<bool> {
    let own: Vec<bool> = patches.iter().map(|p| p.volume < if p.closed { 0.0 } else { -1e-2 * p.area.powf(1.5) }).collect();
    let mut outer: Vec<usize> = (0..patches.len()).filter(|&p| patches[p].closed && own[p]).collect();
    if outer.is_empty() || patches.len() == 1 {
        return own;
    }
    // du plus gros au plus petit : seules les nappes à l'envers peuvent changer le sort de ce qu'elles contiennent,
    // mais une nappe à l'envers peut elle-même être la cavité d'une nappe à l'endroit
    outer.extend((0..patches.len()).filter(|&p| patches[p].closed && !own[p]));
    outer.sort_unstable_by(|&a, &b| patches[b].volume.abs().total_cmp(&patches[a].volume.abs()));
    let mut members = vec![Vec::new(); patches.len()];
    for (t, &p) in patch_of.iter().enumerate() {
        members[p as usize].push(t);
    }
    let mut result = own.clone();
    let mut settled = vec![false; patches.len()];
    for (rank, &q) in outer.iter().enumerate() {
        if settled[q] {
            continue;
        }
        let inside_box =
            |p: usize| patches[q].bounds.contains(patches[p].bounds.min) && patches[q].bounds.contains(patches[p].bounds.max);
        let candidates: Vec<usize> = outer[rank + 1..].iter().copied().filter(|&p| !settled[p] && inside_box(p)).collect();
        if candidates.is_empty() {
            continue;
        }
        let shell = TriMesh { positions: positions.to_vec(), triangles: members[q].iter().map(|&t| triangles[t]).collect() };
        let bvh = Bvh::build(Arc::new(shell));
        // quelques sommets répartis suffisent : deux nappes qui se croisent ne sont pas emboîtées
        let nested = |p: &usize| {
            let step = members[*p].len().div_ceil(8);
            members[*p].iter().step_by(step).all(|&t| bvh.winding_number(positions[triangles[t][0] as usize]).abs() > 0.5)
        };
        for p in candidates.into_par_iter().filter(nested).collect::<Vec<_>>() {
            settled[p] = true;
            result[p] = own[q];
        }
    }
    result
}

/// Oublie les sommets inutilisés, en gardant l'ordre d'apparition.
fn compact(positions: &[Vec3], mut triangles: Vec<[u32; 3]>) -> TriMesh {
    let mut new_index = vec![u32::MAX; positions.len()];
    let mut kept = Vec::with_capacity(positions.len());
    for v in triangles.iter_mut().flatten() {
        let slot = &mut new_index[*v as usize];
        if *slot == u32::MAX {
            *slot = kept.len() as u32;
            kept.push(positions[*v as usize]);
        }
        *v = *slot;
    }
    TriMesh { positions: kept, triangles }
}
