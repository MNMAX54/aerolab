//! Préparation du maillage pour l'affichage : normales lissées par groupe de facettes, arêtes vives.

use aero_geom::TriMesh;
use glam::Vec3;
use rayon::prelude::*;

/// Angle dièdre (degrés) au-delà duquel une arête reste vive.
const CREASE_DEG: f32 = 35.0;

/// Géométrie prête pour le GPU. Les sommets gardent la numérotation de l'appelant ; seules les normales sont dédoublées.
#[derive(Default)]
pub struct DisplayMesh {
    pub positions: Vec<[f32; 3]>,
    /// Sommets affichés : (sommet d'origine, normale octaédrique).
    pub shaded: Vec<[u32; 2]>,
    /// Trois indices dans `shaded` par triangle.
    pub indices: Vec<u32>,
    /// Arêtes vives ou libres : (sommet, sommet, 1 si l'arête borde un trou).
    pub edges: Vec<[u32; 3]>,
    pub center: Vec3,
    pub radius: f32,
}

/// Côté d'un triangle vu depuis un de ses sommets.
#[derive(Clone, Copy)]
struct Spoke {
    /// Autre extrémité de l'arête
    other: u32,
    /// Rang local du triangle autour du sommet
    face: u32,
    /// L'arête quitte le sommet dans le sens de parcours du triangle.
    outgoing: bool,
}

/// Résultat pour un sommet : normales de ses groupes, groupe de chaque coin, arêtes dont il est la plus petite extrémité.
#[derive(Default)]
struct Fan {
    normals: Vec<u32>,
    corners: Vec<(u32, u32)>,
    edges: Vec<[u32; 3]>,
}

impl DisplayMesh {
    pub fn build(mesh: &TriMesh) -> Self {
        let count = mesh.positions.len();
        let usable = |t: &[u32; 3]| t.iter().all(|&i| mesh.positions.get(i as usize).is_some_and(|p| p.is_finite()));
        let triangles: Vec<[u32; 3]> = mesh.triangles.iter().copied().filter(usable).collect();
        if triangles.len() < mesh.triangles.len() {
            log::warn!("{} triangles inexploitables ignorés à l'affichage", mesh.triangles.len() - triangles.len());
        }
        if triangles.is_empty() {
            return Self::default();
        }
        let corner = |c: u32| mesh.positions[triangles[c as usize / 3][c as usize % 3] as usize];
        let (first, incident) = incident_corners(count, &triangles);
        let areas: Vec<Vec3> = (0..triangles.len() as u32)
            .into_par_iter()
            .map(|t| (corner(3 * t + 1) - corner(3 * t)).cross(corner(3 * t + 2) - corner(3 * t)))
            .collect();
        let fans: Vec<Fan> = (0..count)
            .into_par_iter()
            .map(|v| Fan::around(v as u32, &incident[first[v] as usize..first[v + 1] as usize], &triangles, &areas))
            .collect();

        let mut shaded = Vec::with_capacity(count + count / 4);
        let mut indices = vec![0; triangles.len() * 3];
        let mut edges = Vec::new();
        for (v, fan) in fans.iter().enumerate() {
            let base = shaded.len() as u32;
            shaded.extend(fan.normals.iter().map(|&normal| [v as u32, normal]));
            for &(corner, group) in &fan.corners {
                indices[corner as usize] = base + group;
            }
            edges.extend_from_slice(&fan.edges);
        }
        let used = || triangles.iter().flatten().map(|&i| mesh.positions[i as usize]);
        let (min, max) = used().fold((Vec3::INFINITY, Vec3::NEG_INFINITY), |(lo, hi), p| (lo.min(p), hi.max(p)));
        let center = (min + max) * 0.5;
        let radius = used().map(|p| p.distance_squared(center)).fold(0.0, f32::max).sqrt();
        let positions = mesh.positions.iter().map(|p| if p.is_finite() { p.to_array() } else { [0.0; 3] }).collect();
        Self { positions, shaded, indices, edges, center, radius }
    }
}

/// Coins (3 x triangle + rang) incidents à chaque sommet, rangés par sommet.
fn incident_corners(vertices: usize, triangles: &[[u32; 3]]) -> (Vec<u32>, Vec<u32>) {
    let mut first = vec![0_u32; vertices + 1];
    for &v in triangles.iter().flatten() {
        first[v as usize + 1] += 1;
    }
    for i in 0..vertices {
        first[i + 1] += first[i];
    }
    let mut next = first.clone();
    let mut incident = vec![0; triangles.len() * 3];
    for (c, &v) in triangles.iter().flatten().enumerate() {
        incident[next[v as usize] as usize] = c as u32;
        next[v as usize] += 1;
    }
    (first, incident)
}

impl Fan {
    /// Regroupe les facettes autour de `v` : deux voisines par une arête non vive partagent la même normale.
    fn around(v: u32, corners: &[u32], triangles: &[[u32; 3]], areas: &[Vec3]) -> Self {
        let mut spokes = Vec::with_capacity(corners.len() * 2);
        for (face, &c) in corners.iter().enumerate() {
            let (t, k) = (triangles[c as usize / 3], c as usize % 3);
            spokes.push(Spoke { other: t[(k + 1) % 3], face: face as u32, outgoing: true });
            spokes.push(Spoke { other: t[(k + 2) % 3], face: face as u32, outgoing: false });
        }
        spokes.sort_unstable_by_key(|s| s.other);
        let normal = |s: &Spoke| areas[corners[s.face as usize] as usize / 3].normalize_or_zero();
        let mut parent: Vec<u32> = (0..corners.len() as u32).collect();
        let mut fan = Fan::default();
        for edge in spokes.chunk_by(|a, b| a.other == b.other) {
            let sharp = match edge {
                [a, b] => {
                    let oriented = if a.outgoing == b.outgoing { -1.0 } else { 1.0 };
                    let (na, nb) = (normal(a), normal(b));
                    // Une facette d'aire nulle n'a pas de normale : elle ne crée pas d'arête vive.
                    let smooth = na == Vec3::ZERO || nb == Vec3::ZERO || oriented * na.dot(nb) >= CREASE_DEG.to_radians().cos();
                    if smooth && oriented > 0.0 {
                        let (ra, rb) = (root(&mut parent, a.face), root(&mut parent, b.face));
                        parent[ra as usize] = rb;
                    }
                    !smooth
                }
                _ => true,
            };
            if sharp && edge[0].other > v {
                fan.edges.push([v, edge[0].other, u32::from(edge.len() == 1)]);
            }
        }
        fan.collect_normals(corners, &mut parent, areas);
        fan
    }

    /// Normale de chaque groupe : somme des facettes pondérées par leur aire, ce qui garde plats les grands pans.
    fn collect_normals(&mut self, corners: &[u32], parent: &mut [u32], areas: &[Vec3]) {
        let mut groups: Vec<(u32, Vec3)> = Vec::new();
        for (face, &corner) in corners.iter().enumerate() {
            let root = root(parent, face as u32);
            let area = areas[corner as usize / 3];
            let group = match groups.iter().position(|g| g.0 == root) {
                Some(group) => group,
                None => {
                    groups.push((root, Vec3::ZERO));
                    groups.len() - 1
                }
            };
            groups[group].1 += area;
            self.corners.push((corner, group as u32));
        }
        self.normals = groups.iter().map(|g| pack_octahedral(g.1.normalize_or(Vec3::Z))).collect();
    }
}

fn root(parent: &mut [u32], mut i: u32) -> u32 {
    while parent[i as usize] != i {
        parent[i as usize] = parent[parent[i as usize] as usize];
        i = parent[i as usize];
    }
    i
}

/// Normale unitaire sur 2 x 16 bits signés (projection octaédrique), lue par `unpack2x16snorm`.
fn pack_octahedral(n: Vec3) -> u32 {
    let p = n / (n.x.abs() + n.y.abs() + n.z.abs());
    let fold = |a: f32, b: f32| (1.0 - b.abs()) * if a >= 0.0 { 1.0 } else { -1.0 };
    let (x, y) = if p.z >= 0.0 { (p.x, p.y) } else { (fold(p.x, p.y), fold(p.y, p.x)) };
    let quantize = |c: f32| u32::from((c.clamp(-1.0, 1.0) * 32767.0).round() as i16 as u16);
    quantize(x) | quantize(y) << 16
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unpack(n: u32) -> Vec3 {
        let part = |bits: u32| f32::from(bits as u16 as i16) / 32767.0;
        let (x, y) = (part(n), part(n >> 16));
        let z = 1.0 - x.abs() - y.abs();
        let t = (-z).max(0.0);
        Vec3::new(x - t.copysign(x), y - t.copysign(y), z).normalize()
    }

    fn cube() -> TriMesh {
        let positions = (0..8).map(|i| Vec3::new((i & 1) as f32, (i >> 1 & 1) as f32, (i >> 2) as f32)).collect();
        let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
        TriMesh { positions, triangles: quads.iter().flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]).collect() }
    }

    /// Cylindre ouvert d'axe Z à `n` facettes.
    fn tube(n: u32) -> TriMesh {
        let point = |i: u32, z: f32| {
            let a = i as f32 / n as f32 * std::f32::consts::TAU;
            Vec3::new(a.cos(), a.sin(), z)
        };
        let positions = (0..n).flat_map(|i| [point(i, 0.0), point(i, 1.0)]).collect();
        let triangles = (0..n).flat_map(|i| {
            let (a, b) = (2 * i, 2 * ((i + 1) % n));
            [[a, b, b + 1], [a, b + 1, a + 1]]
        });
        TriMesh { positions, triangles: triangles.collect() }
    }

    #[test]
    fn octahedral_round_trip() {
        for i in 0..2000 {
            let (a, z) = (i as f32 * 2.4, (i as f32 / 999.5) - 1.0);
            let n = Vec3::new(a.cos() * (1.0 - z * z).max(0.0).sqrt(), a.sin() * (1.0 - z * z).max(0.0).sqrt(), z).normalize();
            assert!(unpack(pack_octahedral(n)).dot(n) > 0.999_999, "{n}");
        }
    }

    #[test]
    fn a_cube_keeps_flat_faces_and_twelve_edges() {
        let mesh = cube();
        let display = DisplayMesh::build(&mesh);
        assert_eq!(display.shaded.len(), 24);
        assert_eq!(display.edges.len(), 12);
        for (t, corners) in display.indices.chunks(3).enumerate() {
            for (k, &c) in corners.iter().enumerate() {
                let [source, normal] = display.shaded[c as usize];
                assert_eq!(source, mesh.triangles[t][k]);
                assert!(unpack(normal).dot(mesh.area_vector(t).normalize()) > 0.999_99);
            }
        }
    }

    #[test]
    fn a_cylinder_is_smooth_and_its_rims_are_open_edges() {
        let display = DisplayMesh::build(&tube(48));
        assert_eq!(display.shaded.len(), 96, "une seule normale par sommet");
        for &[source, normal] in &display.shaded {
            let [x, y, _] = display.positions[source as usize];
            assert!(unpack(normal).dot(Vec3::new(x, y, 0.0)) > 0.998, "normale radiale à moins de 4 degrés");
        }
        assert_eq!(display.edges.len(), 96);
        assert!(display.edges.iter().all(|e| e[2] == 1));
        // À 8 facettes (45 degrés entre voisines) toutes les arêtes sont vives.
        assert_eq!(DisplayMesh::build(&tube(8)).shaded.len(), 32);
    }

    #[test]
    fn broken_input_is_ignored() {
        let mut mesh = cube();
        mesh.positions.push(Vec3::NAN);
        mesh.triangles.extend([[0, 1, 8], [0, 1, 99], [3, 3, 3]]);
        let display = DisplayMesh::build(&mesh);
        assert_eq!(display.indices.len(), 13 * 3);
        assert!(display.radius.is_finite() && (display.radius - 0.75_f32.sqrt()).abs() < 1e-5);
        assert!(DisplayMesh::build(&TriMesh::default()).indices.is_empty());
    }
}
