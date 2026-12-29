//! Subdivision conforme pour l'affichage : assez de sommets pour porter un champ de pression ou de contrainte.

use crate::TriMesh;
use crate::topology::Edges;
use glam::Vec3;
use rayon::prelude::*;

#[derive(Clone, Debug, Default)]
pub struct RefinedMesh {
    pub mesh: TriMesh,
    /// Triangle d'origine de chaque triangle raffiné.
    pub source_tri: Vec<u32>,
}

/// Coupe les arêtes plus longues que `max_edge` sans créer de jonction en T, en restant sous `max_triangles`.
///
/// Si la limite de triangles l'emporte, c'est la longueur visée qui augmente, partout pareil. Les sommets d'origine restent en
/// tête et dans l'ordre. Un maillage qui dépasse déjà `max_triangles` est rendu tel quel.
pub fn refine_for_display(mesh: &TriMesh, max_edge: f32, max_triangles: usize) -> RefinedMesh {
    // un triangle d'arêtes <= e couvre au plus √3/4 e² : en dessous de cette longueur, la limite est forcément dépassée
    let floor = (mesh.surface_area() / (0.433 * max_triangles.max(1) as f64)).sqrt() as f32;
    let mut target = max_edge.max(floor);
    let longest = (0..mesh.triangles.len()).map(|i| longest_edge(&mesh.triangle(i))).fold(0.0, f32::max);
    while target > 0.0 && target < longest {
        if let Some(refined) = subdivide(mesh, target, max_triangles) {
            return refined;
        }
        target *= 1.08;
    }
    RefinedMesh { mesh: mesh.clone(), source_tri: (0..mesh.triangles.len() as u32).collect() }
}

fn longest_edge(&[a, b, c]: &[Vec3; 3]) -> f32 {
    a.distance_squared(b).max(b.distance_squared(c)).max(c.distance_squared(a)).sqrt()
}

/// Coupe en deux, par passes, toutes les arêtes trop longues ; `None` dès que `max_triangles` est dépassé.
fn subdivide(mesh: &TriMesh, max_edge: f32, max_triangles: usize) -> Option<RefinedMesh> {
    const WHOLE: u32 = u32::MAX;
    let mut out = RefinedMesh { mesh: mesh.clone(), source_tri: (0..mesh.triangles.len() as u32).collect() };
    loop {
        let TriMesh { positions, triangles } = &mut out.mesh;
        // milieu de chaque demi-arête coupée, le même pour les deux triangles voisins
        let mut middle = vec![WHOLE; 3 * triangles.len()];
        let mut cuts = 0;
        for edge in Edges::new(triangles).iter() {
            let (t, k) = (edge[0].triangle(), edge[0].id as usize % 3);
            let (a, b) = (positions[triangles[t][k] as usize], positions[triangles[t][(k + 1) % 3] as usize]);
            if a.distance(b) > max_edge {
                edge.iter().for_each(|h| middle[h.id as usize] = positions.len() as u32);
                positions.push(a.midpoint(b));
                cuts += edge.len();
            }
        }
        if cuts == 0 {
            return Some(out);
        }
        // chaque demi-arête coupée ajoute un triangle
        if triangles.len() + cuts > max_triangles {
            return None;
        }
        let split = |(i, t): (usize, &[u32; 3])| {
            let m = [middle[3 * i], middle[3 * i + 1], middle[3 * i + 2]];
            let source = out.source_tri[i];
            pieces(t, m, positions).into_iter().flatten().map(move |t| (t, source))
        };
        let next: (Vec<_>, Vec<_>) = triangles.par_iter().enumerate().flat_map_iter(split).unzip();
        (*triangles, out.source_tri) = next;
    }
}

/// Un à quatre morceaux selon le nombre d'arêtes coupées ; `m[k]` est le milieu de l'arête `k -> k + 1`.
fn pieces(t: &[u32; 3], m: [u32; 3], positions: &[Vec3]) -> [Option<[u32; 3]>; 4] {
    let cut = m.map(|v| v != u32::MAX);
    match cut.iter().filter(|&&c| c).count() {
        0 => [Some(*t), None, None, None],
        3 => [Some([t[0], m[0], m[2]]), Some([m[0], t[1], m[1]]), Some([m[2], m[1], t[2]]), Some(m)],
        1 => {
            let k = cut.iter().position(|&c| c).unwrap_or(0);
            let [a, b, c] = [0, 1, 2].map(|i| t[(k + i) % 3]);
            [Some([a, m[k], c]), Some([m[k], b, c]), None, None]
        }
        _ => {
            // l'arête a-b est entière : un triangle à la pointe c, et le quadrilatère a b p q coupé par sa petite diagonale
            let k = cut.iter().position(|&c| !c).unwrap_or(0);
            let [a, b, c] = [0, 1, 2].map(|i| t[(k + i) % 3]);
            let (p, q) = (m[(k + 1) % 3], m[(k + 2) % 3]);
            let length = |i: u32, j: u32| positions[i as usize].distance_squared(positions[j as usize]);
            let [first, second] = if length(a, p) <= length(b, q) { [[a, b, p], [a, p, q]] } else { [[a, b, q], [b, p, q]] };
            [Some([q, p, c]), Some(first), Some(second), None]
        }
    }
}
