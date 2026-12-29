//! Voxelisation : étanchéité, fractions de lien, cavités, trous.

use aero_geom::samples::{Sample, cuboid, icosphere};
use aero_geom::{Bvh, CfdVoxels, DIRS, GridSpec, Progress, TriMesh, refine_for_display, voxelize_cfd};
use glam::{Affine3A, DVec3, Mat3, Quat, Vec3};
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::Arc;
use std::time::Instant;

fn grid(half: f64, n: u32) -> GridSpec {
    // décalage irrationnel : les centres ne tombent pas par hasard sur les faces
    GridSpec { origin: DVec3::new(-half + 0.0013, -half + 0.0007, -half + 0.0021), h: 2.0 * half / f64::from(n), dims: [n; 3] }
}

fn voxelize(mesh: &TriMesh, spec: &GridSpec) -> CfdVoxels {
    let v = voxelize_cfd(&Bvh::build(Arc::new(mesh.clone())), spec, &Progress::new()).expect("voxelisation");
    check(&v);
    v
}

fn neighbour(spec: &GridSpec, cell: usize, dir: usize) -> Option<usize> {
    let mut to = spec.coords(cell);
    for a in 0..3 {
        to[a] = to[a].checked_add_signed(DIRS[dir][a]).filter(|&x| x < spec.dims[a])?;
    }
    Some(spec.index(to[0], to[1], to[2]))
}

/// Règles valables pour tout objet : ordre, bornes, symétrie, étanchéité entre fluide et solide.
fn check(v: &CfdVoxels) {
    let walls: HashMap<u32, &[f32; 27]> = v.walls.iter().map(|w| (w.cell, &w.q)).collect();
    assert!(v.walls.windows(2).all(|w| w[0].cell < w[1].cell) && walls.len() == v.walls.len());
    for w in &v.walls {
        assert!(v.solid[w.cell as usize] == 0 && w.q[13] == -1.0 && w.q.iter().any(|&q| q > 0.0));
        assert!((Vec3::from_array(w.normal).length() - 1.0).abs() < 1e-4 && w.dist >= 0.0);
    }
    for cell in (0..v.solid.len()).filter(|&c| v.solid[c] == 0) {
        for dir in (0..27).filter(|&d| d != 13) {
            let q = walls.get(&(cell as u32)).map_or(-1.0, |q| q[dir]);
            assert!(q == -1.0 || (1e-3..=1.0).contains(&q));
            match neighbour(&v.spec, cell, dir) {
                None => assert!(q == -1.0, "lien coupé hors de la grille"),
                Some(n) if v.solid[n] == 1 => assert!(q > 0.0, "lien libre vers un solide"),
                Some(n) => {
                    let back = walls.get(&(n as u32)).map_or(-1.0, |q| q[26 - dir]);
                    assert_eq!(q > 0.0, back > 0.0, "lien coupé d'un seul côté");
                }
            }
        }
    }
}

/// Cellules atteintes depuis `start` par des liens libres.
fn flood(v: &CfdVoxels, start: usize) -> Vec<bool> {
    let walls: HashMap<u32, &[f32; 27]> = v.walls.iter().map(|w| (w.cell, &w.q)).collect();
    let mut seen = vec![false; v.solid.len()];
    let mut todo = vec![start];
    seen[start] = true;
    while let Some(c) = todo.pop() {
        for dir in 0..27 {
            if walls.get(&(c as u32)).is_some_and(|q| q[dir] > 0.0) {
                continue;
            }
            if let Some(n) = neighbour(&v.spec, c, dir).filter(|&n| !seen[n]) {
                seen[n] = true;
                todo.push(n);
            }
        }
    }
    seen
}

/// Somme sur les liens coupés de 6 w_i c_i, divisée par la somme des normes : nulle pour un corps fermé.
fn closure(v: &CfdVoxels) -> f64 {
    const W: [f64; 4] = [8.0 / 27.0, 2.0 / 27.0, 1.0 / 54.0, 1.0 / 216.0];
    let (mut sum, mut size) = (DVec3::ZERO, 0.0);
    for w in &v.walls {
        for (c, _) in DIRS.iter().zip(&w.q).filter(|(_, q)| **q > 0.0) {
            let c = DVec3::from_array(c.map(f64::from));
            let term = c * (6.0 * W[c.length_squared() as usize]);
            sum += term;
            size += term.length();
        }
    }
    sum.length() / size
}

fn solid_volume(v: &CfdVoxels) -> f64 {
    v.solid.iter().filter(|&&s| s == 1).count() as f64 * v.spec.h.powi(3)
}

fn at(v: &CfdVoxels, p: DVec3) -> usize {
    let c = ((p - v.spec.origin) / v.spec.h).floor();
    v.spec.index(c.x as u32, c.y as u32, c.z as u32)
}

#[test]
fn sphere_links_match_the_quadratic() {
    let v = voxelize(&icosphere(1.0, 7), &grid(1.5, 60));
    let mut worst = 0.0_f64;
    for cell in 0..v.solid.len() {
        let [i, j, k] = v.spec.coords(cell);
        let r = v.spec.center(i, j, k).length();
        assert!((r - 1.0).abs() < 1e-3 || (v.solid[cell] == 1) == (r < 1.0));
    }
    for w in &v.walls {
        let [i, j, k] = v.spec.coords(w.cell as usize);
        let p = v.spec.center(i, j, k);
        assert!((Vec3::from_array(w.normal).as_dvec3() - p.normalize()).length() < 0.02);
        assert!((f64::from(w.dist) - (p.length() - 1.0) / v.spec.h).abs() < 5e-3);
        for (c, &q) in DIRS.iter().zip(&w.q).filter(|(_, q)| **q > 0.0) {
            let d = DVec3::from_array(c.map(f64::from)) * v.spec.h;
            let (a, b, c) = (d.length_squared(), p.dot(d), p.length_squared() - 1.0);
            let delta = b * b - a * c;
            // rayon rasant : la sphère à facettes et la sphère exacte diffèrent
            if delta > 0.05 * a {
                worst = worst.max((f64::from(q) - ((-b - delta.sqrt()) / a).clamp(1e-3, 1.0)).abs());
            }
        }
    }
    println!("écart maximal sur q {worst:.1e}, volume {:.4}, fermeture {:.1e}", solid_volume(&v) / (4.0 / 3.0 * PI), closure(&v));
    assert!(worst < 5e-3 && closure(&v) < 1e-12 && (solid_volume(&v) / (4.0 / 3.0 * PI) - 1.0).abs() < 0.01);
}

/// Plaque oblique qui traverse toute la grille : aucun chemin d'un côté à l'autre.
#[test]
fn thin_plates_are_watertight() {
    let v0 = grid(1.0, 48);
    let sheet = |thickness: f64| {
        let mut mesh = cuboid(Vec3::new(5.0, 5.0, thickness as f32));
        if thickness == 0.0 {
            mesh.triangles.truncate(2);
        }
        mesh
    };
    for (tilt, thickness) in [(0.0, 0.0), (0.0, 0.2), (0.6, 0.0), (0.6, 0.2), (0.6154797, 0.0)] {
        let turn = Quat::from_rotation_y(tilt) * Quat::from_rotation_x(0.7 * tilt);
        let mesh = sheet(thickness * v0.h).transformed(&Affine3A::from_quat(turn));
        // un cas où la feuille passe exactement par les centres
        let spec = if tilt == 0.0 { GridSpec { origin: DVec3::splat(-1.0 - 0.5 * v0.h), ..v0 } } else { v0 };
        let v = voxelize(&mesh, &spec);
        let normal = (turn * Vec3::Z).as_dvec3();
        let reached = flood(&v, at(&v, normal * -0.8));
        for (c, _) in reached.iter().enumerate().filter(|(_, r)| **r) {
            let [i, j, k] = v.spec.coords(c);
            assert!(v.spec.center(i, j, k).dot(normal) < 0.51 * thickness * v0.h + 1e-6, "fuite, inclinaison {tilt}");
        }
        assert!(reached.iter().filter(|r| **r).count() > v.solid.len() / 3);
    }
    // voile de dimensions finies : l'air en fait le tour, aucune cellule n'est remplie
    let sail = cuboid(Vec3::new(1.0, 1.0, 0.0)).transformed(&Affine3A::from_rotation_y(0.4));
    let mut open = sail.clone();
    open.triangles.truncate(2);
    let v = voxelize(&open, &v0);
    assert!(v.solid.iter().all(|&s| s == 0) && !v.walls.is_empty());
    assert!(flood(&v, 0).iter().all(|&r| r));
}

fn shell(size: f32, wall: f32) -> TriMesh {
    let mut mesh = cuboid(Vec3::splat(size));
    let inner = cuboid(Vec3::splat(size - 2.0 * wall));
    mesh.append(&TriMesh { triangles: inner.triangles.iter().map(|&[a, b, c]| [a, c, b]).collect(), ..inner });
    mesh
}

#[test]
fn cavities_and_openings() {
    let spec = grid(1.0, 50);
    let closed = voxelize(&shell(1.2, 0.1), &spec);
    assert!((solid_volume(&closed) / 1.728 - 1.0).abs() < 0.03 && closed.solid[at(&closed, DVec3::ZERO)] == 1);
    assert!(closure(&closed) < 1e-12);
    // cinq faces sans épaisseur, le dessus est ouvert : l'intérieur reste fluide
    let mut cup = refine_for_display(&cuboid(Vec3::splat(1.2)), 0.3, 10_000).mesh;
    let middle = |t: &[u32; 3]| t.iter().map(|&v| cup.positions[v as usize].z).sum::<f32>() / 3.0;
    let kept: Vec<_> = cup.triangles.iter().copied().filter(|t| middle(t) < 0.599).collect();
    cup.triangles = kept;
    let open = voxelize(&cup, &spec);
    assert!(open.solid.iter().all(|&s| s == 0) && flood(&open, 0)[at(&open, DVec3::ZERO)]);
    // boîte épaisse percée d'une cheminée : réunion d'un fond et de quatre murs
    let slab = |size: [f32; 3], at: [f32; 3]| {
        cuboid(Vec3::from_array(size)).transformed(&Affine3A::from_translation(Vec3::from_array(at)))
    };
    let mut pot = slab([1.2, 1.2, 0.1], [0.0, 0.0, -0.55]);
    for s in [-0.55, 0.55] {
        pot.append(&slab([0.1, 1.2, 1.2], [s, 0.0, 0.0]));
        pot.append(&slab([1.2, 0.1, 1.2], [0.0, s, 0.0]));
    }
    let v = voxelize(&pot, &spec);
    let expected = 1.728 - 1.0 * 1.0 * 1.1;
    assert!(v.solid[at(&v, DVec3::ZERO)] == 0 && (solid_volume(&v) / expected - 1.0).abs() < 0.05);
}

#[test]
fn a_hole_does_not_empty_a_solid() {
    let mut mesh = icosphere(0.7, 3);
    let whole = voxelize(&mesh, &grid(1.0, 60));
    mesh.triangles.swap_remove(100);
    let holed = voxelize(&mesh, &grid(1.0, 60));
    let differing = whole.solid.iter().zip(&holed.solid).filter(|(a, b)| a != b).count();
    println!("{differing} cellules changées par le trou sur {}", whole.solid.iter().filter(|&&s| s == 1).count());
    assert!(differing < 60 && closure(&holed) < 1e-2);
}

/// L'objet dépasse de la grille : la partie visible est la même que dans une grille plus grande.
#[test]
fn body_crossing_the_border() {
    let turn = Mat3::from_rotation_x(0.3) * Mat3::from_rotation_y(0.4);
    let mesh = cuboid(Vec3::new(1.4, 1.0, 1.2)).transformed(&Affine3A::from_mat3(turn));
    let large = voxelize(&mesh, &grid(1.2, 48));
    let h = large.spec.h;
    let small = GridSpec { origin: large.spec.origin + DVec3::new(6.0, 14.0, 20.0) * h, h, dims: [20, 30, 28] };
    let cut = voxelize(&mesh, &small);
    for (c, &solid) in cut.solid.iter().enumerate() {
        let [i, j, k] = small.coords(c);
        assert_eq!(solid, large.solid[large.spec.index(i + 6, j + 14, k + 20)]);
    }
    let away = GridSpec { origin: DVec3::splat(50.0), h, dims: [8; 3] };
    assert!(voxelize(&mesh, &away).walls.is_empty());
}

#[test]
fn bad_settings_and_cancellation_are_errors() {
    let bvh = Bvh::build(Arc::new(icosphere(1.0, 2)));
    let spec = grid(1.5, 20);
    for bad in [GridSpec { h: 0.0, ..spec }, GridSpec { dims: [0, 5, 5], ..spec }, GridSpec { h: f64::NAN, ..spec }] {
        assert!(voxelize_cfd(&bvh, &bad, &Progress::new()).is_err());
    }
    let progress = Progress::new();
    progress.cancel();
    assert!(voxelize_cfd(&bvh, &spec, &progress).is_err());
}

/// Les modèles d'exemple, avec leurs corps qui se recouvrent, à une finesse courante.
#[test]
fn samples_are_watertight() {
    for sample in Sample::ALL {
        let mesh = sample.build();
        let b = mesh.aabb();
        let h = f64::from(b.size().max_element()) / 90.0;
        let origin = b.min.as_dvec3() - DVec3::new(4.3, 4.3, 0.0) * h;
        let dims = ((b.size().as_dvec3() / h).ceil() + 9.0).to_array().map(|x| x as u32);
        let v = voxelize(&mesh, &GridSpec { origin, h, dims });
        println!("{sample:?} : {} cellules solides, {} de paroi", v.solid.iter().filter(|&&s| s == 1).count(), v.walls.len());
        // la voiture et les autres modèles posés sur z = 0 touchent le bas de la grille
        assert!(!v.walls.is_empty());
    }
}

#[test]
#[ignore = "mesure de vitesse"]
fn speed() {
    let mesh = refine_for_display(&Sample::Airplane.build(), 0.0043, 130_000).mesh;
    let bvh = Bvh::build(Arc::new(mesh.clone()));
    let mut holed = mesh.clone();
    holed.triangles.pop();
    let holed = Bvh::build(Arc::new(holed));
    let b = mesh.aabb();
    let h = (b.size().as_dvec3().element_product() / 6.0e6).cbrt();
    let dims = (b.size().as_dvec3() / h).ceil().to_array().map(|x| x as u32 + 12);
    let spec = GridSpec { origin: b.min.as_dvec3() - 6.0 * h, h, dims };
    for (name, bvh) in [("fermé", &bvh), ("troué", &holed)] {
        let start = Instant::now();
        let v = voxelize_cfd(bvh, &spec, &Progress::new()).expect("voxelisation");
        println!(
            "{name} : {} triangles, {} cellules, {} parois, {:.2} s",
            bvh.mesh().triangles.len(),
            v.solid.len(),
            v.walls.len(),
            start.elapsed().as_secs_f64()
        );
    }
}
