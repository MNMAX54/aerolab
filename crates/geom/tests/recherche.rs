//! Arbre de recherche comparé à la force brute sur des maillages difficiles.

use aero_geom::samples::{Sample, cuboid, icosphere};
use aero_geom::{Bvh, TriMesh};
use glam::{DVec3, Vec3};
use std::sync::Arc;
use std::time::Instant;

/// Générateur pseudo-aléatoire (xorshift), pour des tests reproductibles.
struct Random(u64);

impl Random {
    fn unit(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 40) as f32 / (1 << 24) as f32
    }
    fn point(&mut self, size: f32) -> Vec3 {
        (Vec3::new(self.unit(), self.unit(), self.unit()) - 0.5) * size
    }
}

/// Triangles jetés au hasard, dont des aiguilles et des aplatis, plus deux solides imbriqués.
fn messy(random: &mut Random) -> TriMesh {
    let mut mesh = icosphere(0.4, 2);
    mesh.append(&cuboid(Vec3::new(0.3, 0.9, 0.2)));
    for i in 0..600 {
        let first = mesh.positions.len() as u32;
        let a = random.point(1.5);
        let size = if i % 3 == 0 { 1e-3 } else { 0.4 };
        mesh.positions.extend([a, a + random.point(0.5), a + random.point(size)]);
        mesh.triangles.push([first, first + 1, first + 2]);
    }
    mesh
}

/// Möller-Trumbore en double précision.
fn hit_one(o: DVec3, d: DVec3, [a, b, c]: [DVec3; 3]) -> Option<(f64, f64)> {
    let (e1, e2) = (b - a, c - a);
    let det = d.dot(e1.cross(e2));
    let s = o - a;
    let u = d.dot(s.cross(e2)) / det;
    let v = d.dot(e1.cross(s)) / det;
    (u >= 0.0 && v >= 0.0 && u + v <= 1.0).then(|| (-s.dot(e1.cross(e2)) / det, det.signum()))
}

fn solid_angle(p: DVec3, [a, b, c]: [DVec3; 3]) -> f64 {
    let (a, b, c) = (a - p, b - p, c - p);
    let (la, lb, lc) = (a.length(), b.length(), c.length());
    2.0 * a.dot(b.cross(c)).atan2(la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb)
}

/// Distance au triangle : projection sur le plan si elle tombe dedans, sinon la plus proche des trois arêtes.
fn distance(p: DVec3, [a, b, c]: [DVec3; 3]) -> f64 {
    let n = (b - a).cross(c - a);
    let inside = [(a, b), (b, c), (c, a)].iter().all(|&(s, e)| (e - s).cross(p - s).dot(n) >= 0.0);
    if inside && n.length() > 0.0 {
        return ((p - a).dot(n) / n.length()).abs();
    }
    let to_edge = |s: DVec3, e: DVec3| {
        let t = ((p - s).dot(e - s) / (e - s).length_squared()).clamp(0.0, 1.0);
        p.distance(s + (e - s) * t)
    };
    to_edge(a, b).min(to_edge(b, c)).min(to_edge(c, a))
}

#[test]
fn matches_brute_force() {
    let mut random = Random(0x1234_5678_9ABC_DEF1);
    let mesh = Arc::new(messy(&mut random));
    let bvh = Bvh::build(mesh.clone());
    let triangles: Vec<[DVec3; 3]> = (0..mesh.triangles.len()).map(|i| mesh.triangle(i).map(|p| p.as_dvec3())).collect();
    let (mut worst_t, mut worst_d, mut worst_w) = (0.0_f64, 0.0_f64, 0.0_f64);
    let mut miscounted = 0;
    for _ in 0..2000 {
        let (o, d) = (random.point(2.0), random.point(2.0));
        let mut expected: Vec<(f64, f64)> = triangles
            .iter()
            .filter_map(|&t| hit_one(o.as_dvec3(), d.as_dvec3(), t))
            .filter(|h| h.0 > 0.0 && h.0 <= 3.0)
            .collect();
        expected.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut found = Vec::new();
        bvh.raycast_all(o, d, 3.0, &mut found);
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        if found.len() != expected.len() {
            miscounted += 1;
        } else {
            for (f, e) in found.iter().zip(&expected) {
                worst_t = worst_t.max((f64::from(f.0) - e.0).abs());
            }
        }
        assert_eq!(bvh.raycast(o, d, 3.0).map(|h| h.t), found.first().map(|h| h.0));

        let p = o.as_dvec3();
        let near = triangles.iter().map(|&t| distance(p, t)).fold(f64::INFINITY, f64::min);
        let closest = bvh.closest_point(o, f32::INFINITY).expect("maillage non vide");
        worst_d = worst_d.max((f64::from(closest.dist) - near).abs());
        assert!(bvh.closest_point(o, 0.99 * near as f32).is_none());

        let exact = triangles.iter().map(|&t| solid_angle(p, t)).sum::<f64>() / (4.0 * std::f64::consts::PI);
        worst_w = worst_w.max((f64::from(bvh.winding_number(o)) - exact).abs());
    }
    println!("rayons mal comptés {miscounted}/2000, écart t {worst_t:.1e}, distance {worst_d:.1e}, enroulement {worst_w:.1e}");
    assert!(miscounted <= 1 && worst_t < 1e-4 && worst_d < 1e-6 && worst_w < 0.03);
}

/// Rayons visant exactement des sommets, des milieux d'arête et des centres : sur un maillage fermé, la somme des signes doit
/// donner 1 depuis l'intérieur et 0 depuis l'extérieur.
#[test]
fn rays_through_edges_and_vertices_are_balanced() {
    let mut random = Random(77);
    let mut broken = 0;
    let mut total = 0;
    for mesh in [cuboid(Vec3::ONE), icosphere(0.5, 3), aero_geom::refine_for_display(&cuboid(Vec3::ONE), 0.13, 100_000).mesh] {
        let bvh = Bvh::build(Arc::new(mesh.clone()));
        for t in 0..mesh.triangles.len() {
            let [a, b, c] = mesh.triangle(t);
            for target in [a, a.midpoint(b), (a + b + c) / 3.0] {
                for (origin, inside) in
                    [(Vec3::ZERO, 1.0), (Vec3::new(0.1, -0.2, 0.05), 1.0), (random.point(1.0) + 2.0 * target, 0.0)]
                {
                    if inside == 0.0 && origin.length() < 1.0 {
                        continue;
                    }
                    let mut hits = Vec::new();
                    bvh.raycast_all(origin, target - origin, 1e6, &mut hits);
                    total += 1;
                    broken += usize::from(hits.iter().map(|h| h.1).sum::<f32>() != inside);
                }
            }
        }
    }
    println!("{broken} rayon(s) déséquilibré(s) sur {total}");
    assert_eq!(broken, 0);
}

#[test]
fn signed_distance_of_a_sphere() {
    let bvh = Bvh::build(Arc::new(icosphere(1.0, 6)));
    let mut random = Random(5);
    for _ in 0..5000 {
        let p = random.point(3.0);
        assert!((bvh.signed_distance(p) - (p.length() - 1.0)).abs() < 5e-4);
    }
}

#[test]
fn empty_mesh_answers_nothing() {
    let bvh = Bvh::build(Arc::new(TriMesh::default()));
    assert!(bvh.raycast(Vec3::ZERO, Vec3::X, 1.0).is_none() && bvh.closest_point(Vec3::ZERO, 1.0).is_none());
    assert!(bvh.winding_number(Vec3::ZERO) == 0.0 && bvh.signed_distance(Vec3::ZERO) == f32::INFINITY);
}

/// Mesure, sans seuil strict : `cargo test --release -- --ignored --nocapture`.
#[test]
#[ignore = "mesure de vitesse"]
fn speed() {
    let mesh = aero_geom::refine_for_display(&Sample::Airplane.build(), 0.0043, 130_000).mesh;
    let mesh = Arc::new(mesh);
    let start = Instant::now();
    let bvh = Bvh::build(mesh.clone());
    println!("{} triangles, construction {:.0} ms", mesh.triangles.len(), start.elapsed().as_secs_f64() * 1e3);
    let mut random = Random(9);
    let (center, size) = (mesh.aabb().center(), mesh.aabb().size() * 1.2);
    let points: Vec<(Vec3, Vec3)> = (0..200_000).map(|_| (center + random.point(1.0) * size, random.point(1.0))).collect();
    let time = |name: &str, f: &dyn Fn(Vec3, Vec3) -> f32| {
        let start = Instant::now();
        let sum: f32 = points.iter().map(|&(p, d)| f(p, d)).sum();
        println!("{name} : {:.2} µs ({sum:.1})", start.elapsed().as_secs_f64() * 1e6 / points.len() as f64);
    };
    time("premier impact", &|p, d| bvh.raycast(p, d, 1e3).map_or(0.0, |h| h.t.min(1.0)));
    time("point le plus proche", &|p, _| bvh.closest_point(p, 1e3).map_or(0.0, |c| c.dist));
    // cellules proches de la surface, comme dans la voxelisation
    let near: Vec<Vec3> = (0..200_000).map(|i| mesh.positions[i * 7 % mesh.positions.len()] + random.point(0.02)).collect();
    let start = Instant::now();
    let sum: f32 = near.iter().map(|&p| bvh.closest_point(p, 1e3).map_or(0.0, |c| c.dist)).sum();
    println!("point le plus proche, à moins de 1 cm : {:.2} µs ({sum:.1})", start.elapsed().as_secs_f64() * 5.0);
    time("nombre d'enroulement", &|p, _| bvh.winding_number(p));
}
