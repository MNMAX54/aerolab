//! Lecture, nettoyage, masse, silhouette et raffinement.

use aero_geom::samples::{Sample, WingSpec, ahmed_body, cuboid, cylinder, icosphere, wing};
use aero_geom::{
    LoadedMesh, TriMesh, clean, load_mesh_bytes, mass_properties, projected_area, refine_for_display, write_stl_binary,
};
use glam::{Affine3A, DVec3, Quat, Vec3};
use std::f64::consts::PI;
use std::time::Instant;

fn binary(mesh: &TriMesh) -> Vec<u8> {
    let mut bytes = Vec::new();
    write_stl_binary(mesh, &mut bytes).expect("écriture en mémoire");
    bytes
}

fn moved(mesh: &TriMesh, by: Vec3) -> TriMesh {
    mesh.transformed(&Affine3A::from_translation(by))
}

fn flipped(mesh: &TriMesh) -> TriMesh {
    TriMesh { positions: mesh.positions.clone(), triangles: mesh.triangles.iter().map(|&[a, b, c]| [a, c, b]).collect() }
}

fn joined(parts: &[TriMesh]) -> TriMesh {
    let mut all = TriMesh::default();
    parts.iter().for_each(|p| all.append(p));
    all
}

/// Triangles séparés, comme dans un STL.
fn soup(mesh: &TriMesh) -> TriMesh {
    let positions: Vec<Vec3> = (0..mesh.triangles.len()).flat_map(|i| mesh.triangle(i)).collect();
    TriMesh { triangles: (0..positions.len() as u32 / 3).map(|i| [3 * i, 3 * i + 1, 3 * i + 2]).collect(), positions }
}

fn signed_volume(mesh: &TriMesh) -> f64 {
    (0..mesh.triangles.len()).map(|i| mesh.triangle(i).map(|p| p.as_dvec3())).map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum()
}

fn load(name: &str, bytes: &[u8]) -> LoadedMesh {
    load_mesh_bytes(name, bytes).expect("fichier lisible")
}

fn error(name: &str, bytes: &[u8]) -> String {
    load_mesh_bytes(name, bytes).expect_err("fichier illisible").to_string()
}

const ASCII: &str =
    "facet normal 0 0 1\r\n\touter loop\r\n vertex 0 0 0\r\n vertex 1 0 0\r\n vertex 0 1 0\r\n endloop\r\n endfacet\r\n";

#[test]
fn binary_variants() {
    let cube = cuboid(Vec3::ONE);
    let mut bytes = binary(&cube);
    assert_eq!(load("cube.stl", &bytes).report.triangles_out, 12);
    bytes[..11].copy_from_slice(b"solid facet");
    let loaded = load("pièce.v2.stl", &bytes);
    assert!(loaded.report.watertight && loaded.warnings.is_empty() && loaded.name == "pièce.v2");
    let trailing = [bytes.clone(), vec![7; 33]].concat();
    assert_eq!(load("a.stl", &trailing).report.triangles_out, 12);
    // coupé au milieu du 11e triangle
    let cut = load("a.stl", &bytes[..84 + 50 * 10 + 20]);
    assert!(cut.report.triangles_in == 10 && cut.report.open_edges > 0 && cut.warnings.len() >= 2);
    let mut unknown_count = bytes.clone();
    unknown_count[80..84].copy_from_slice(&u32::MAX.to_le_bytes());
    assert_eq!(load("a.stl", &unknown_count).report.triangles_out, 12);
    let mut invalid = bytes.clone();
    invalid[84 + 12..84 + 16].copy_from_slice(&f32::NAN.to_le_bytes());
    invalid[84 + 50 + 12..84 + 50 + 16].copy_from_slice(&f32::INFINITY.to_le_bytes());
    let loaded = load("a.stl", &invalid);
    assert!(loaded.report.triangles_in == 10 && loaded.warnings[0].starts_with("2 triangle"));
}

#[test]
fn ascii_variants() {
    let two =
        format!("solid été\n{ASCII}endsolid\nSOLID facet vertex b\n{}", ASCII.to_uppercase().replace("1 0 0", "+1.5E0 -0.0 0,0"));
    assert_eq!(load("a.stl", two.as_bytes()).report.triangles_in, 2);
    let latin1 = [b"  solid \xE9t\xE9\r".as_slice(), ASCII.replace("\r\n", "\r").as_bytes()].concat();
    assert_eq!(load("a.STL", &latin1).report.triangles_out, 1);
    let one_line = format!("solid x {}", ASCII.replace("\r\n", " "));
    assert_eq!(load("a.stl", one_line.as_bytes()).report.triangles_out, 1);
    let truncated = format!("solid x\n{ASCII}facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1");
    assert_eq!(load("a.stl", truncated.as_bytes()).report.triangles_out, 1);
}

#[test]
fn obj_variants() {
    let cube = "o c\nv 0 0 0 1\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 0 0 1\nv 1 0 1\nv 1 1 1\nv 0 1 1\n\
        f 4 3 2 1\nf 5/1 6/2 7/3 8/4\nf 1/1/1 2/2/2 6//3 5\nf -6 -5 -1 -2 # commentaire\nf 1 5 8 4\r\nf 2 3 7 6\nf 1 2 99\n";
    let loaded = load("a.obj", cube.as_bytes());
    assert!(loaded.report.watertight, "{:?}", loaded.report);
    assert!((signed_volume(&loaded.mesh) - 1.0).abs() < 1e-6 && loaded.warnings.iter().any(|w| w.starts_with("1 face")));
}

#[test]
fn hopeless_files_are_explained() {
    let noise: Vec<u8> = (0..5000_u32).map(|i| (i.wrapping_mul(2_654_435_761) >> 13) as u8).collect();
    for (bytes, word) in [
        (b"".as_slice(), "vide"),
        (b"%PDF-1.7 ...", "PDF"),
        (b"PK\x03\x04....", "3MF"),
        (b"ISO-10303-21;\nHEADER;", "STEP"),
        (b"solid rien\nendsolid rien\n", "aucun triangle"),
        (b"bonjour", "STL"),
        (&noise, "STL"),
        (&[0; 700], "STL"),
        (&[0; 84], "STL"),
    ] {
        let message = error("x.stl", bytes);
        assert!(message.contains(word) && message.contains("STL"), "{message}");
    }
    assert!(error("x.obj", b"v 0 0 0\nf 1 1 1").contains("aucun triangle"));
}

#[test]
fn welding_crosses_cell_borders() {
    // chaque coin est bruité de 0,3 millionième de diagonale : la soudure doit retrouver les 10 242 sommets
    let mut noisy = soup(&moved(&icosphere(1.0, 5), Vec3::new(0.1, 0.2, 0.3)));
    for (i, p) in noisy.positions.iter_mut().enumerate() {
        *p += Vec3::new(((i * 7) % 5) as f32 - 2.0, ((i * 3) % 5) as f32 - 2.0, ((i * 11) % 5) as f32 - 2.0) * 1.5e-7;
    }
    let (_, report) = clean(&noisy);
    assert!(report.watertight && report.vertices == 10_242, "{report:?}");
}

#[test]
fn defects_are_repaired_and_counted() {
    let cube = refine_for_display(&cuboid(Vec3::ONE), 0.2, 10_000).mesh;
    let mut bad = soup(&cube);
    let n = bad.triangles.len();
    for t in bad.triangles.iter_mut().step_by(5) {
        t.swap(0, 1);
    }
    bad.triangles.extend([[3, 4, 5], [6, 6, 7]]);
    let (mesh, report) = clean(&bad);
    assert!(report.watertight && report.triangles_out == n && report.duplicates_removed == 1 && report.degenerate_removed == 1);
    assert!(report.flipped_triangles == n.div_ceil(5) && (signed_volume(&mesh) - 1.0).abs() < 1e-5, "{report:?}");
    // un triangle aplati qui comble une jonction en T : la face voisine doit être recoupée
    let mut sliver = cuboid(Vec3::ONE);
    let [a, b, c] = sliver.triangles[0];
    let middle = sliver.positions.len() as u32;
    sliver.positions.push(sliver.positions[a as usize].midpoint(sliver.positions[b as usize]));
    sliver.triangles[0] = [a, middle, c];
    sliver.triangles.extend([[middle, b, c], [a, b, middle]]);
    let (mesh, report) = clean(&sliver);
    assert!(report.watertight && (0..mesh.triangles.len()).all(|i| mesh.area_vector(i).length() > 0.01), "{report:?}");
    // un triangle manquant
    let mut holed = cuboid(Vec3::ONE);
    holed.triangles.pop();
    let (_, report) = clean(&holed);
    assert!(report.open_edges == 3 && !report.watertight && report.components == 1);
    // ruban de Möbius : aucune orientation possible, et pas de panique
    let ribbon = TriMesh {
        positions: (0..10)
            .map(|i| {
                let a = i as f32 * 0.628;
                Vec3::new(a.cos(), a.sin(), if i % 2 == 0 { 0.2 } else { -0.2 })
            })
            .collect(),
        triangles: (0..9).map(|i| [i, i + 1, (i + 2) % 10]).chain([[9, 0, 1]]).collect(),
    };
    assert!(!clean(&ribbon).1.watertight);
}

#[test]
fn global_orientation() {
    let (big, small) = (cuboid(Vec3::splat(2.0)), cuboid(Vec3::ONE));
    let aside = moved(&small, Vec3::X * 5.0);
    let volume = |parts: &[TriMesh]| signed_volume(&clean(&joined(parts)).0);
    let close = |a: f64, b: f64| (a - b).abs() < 1e-5;
    assert!(close(volume(&[flipped(&big)]), 8.0));
    assert!(close(volume(&[big.clone(), flipped(&small)]), 7.0), "cavité");
    assert!(close(volume(&[big.clone(), small.clone()]), 9.0), "solide noyé");
    assert!(close(volume(&[flipped(&big), small.clone()]), 7.0), "fichier entièrement à l'envers, avec cavité");
    assert!(close(volume(&[big.clone(), flipped(&aside)]), 9.0), "pièce voisine à l'envers");
    // deux solides qui partagent une face : les deux triangles opposés restent
    let (mesh, report) = clean(&joined(&[small.clone(), moved(&small, Vec3::X)]));
    assert!(report.watertight && report.duplicates_removed == 0 && close(signed_volume(&mesh), 2.0), "{report:?}");
    // export « double face »
    let (mesh, report) = clean(&joined(&[small.clone(), flipped(&small)]));
    assert!(report.watertight && report.duplicates_removed == 12 && close(signed_volume(&mesh), 1.0), "{report:?}");
}

#[test]
fn mass_against_closed_forms() {
    let turn = Affine3A::from_rotation_translation(Quat::from_rotation_z(0.5), Vec3::new(30.0, -20.0, 10.0));
    let m =
        mass_properties(&cuboid(Vec3::new(1.0, 2.0, 3.0)).transformed(&Affine3A::from_translation(Vec3::new(30.0, -20.0, 10.0))));
    // m/12 (b² + c²), m = 6
    assert!((m.volume - 6.0).abs() < 1e-5 && (m.area - 22.0).abs() < 1e-5);
    assert!((m.centroid - DVec3::new(30.0, -20.0, 10.0)).length() < 1e-5);
    assert!((m.inertia.diagonal() - DVec3::new(6.5, 5.0, 2.5)).length() < 1e-4);
    // l'inertie d'un pavé tourné suit R I Rᵀ
    let m = mass_properties(&cuboid(Vec3::new(1.0, 2.0, 3.0)).transformed(&turn));
    let (s, c) = 0.5_f64.sin_cos();
    assert!((m.inertia.x_axis.x - (6.5 * c * c + 5.0 * s * s)).abs() < 1e-3 && (m.inertia.x_axis.y - 1.5 * s * c).abs() < 1e-3);
    let sphere = mass_properties(&icosphere(1.0, 6));
    assert!(
        (sphere.volume / (4.0 / 3.0 * PI) - 1.0).abs() < 1e-3 && (sphere.inertia.x_axis.x / (8.0 / 15.0 * PI) - 1.0).abs() < 2e-3
    );
    // cube privé d'une face entière puis d'un seul triangle : le bouchon redonne le volume exact
    for missing in [2, 1] {
        let mut open = moved(&cuboid(Vec3::ONE), Vec3::splat(4.0));
        open.triangles.truncate(12 - missing);
        let m = mass_properties(&open);
        assert!((m.volume - 1.0).abs() < 1e-5 && (m.centroid - DVec3::splat(4.0)).length() < 1e-5);
    }
    let mut sheet = cuboid(Vec3::ONE);
    sheet.triangles.truncate(2);
    let m = mass_properties(&sheet);
    assert!(m.volume == 0.0 && (m.area - 1.0).abs() < 1e-6 && (m.centroid.z + 0.5).abs() < 1e-6);
}

#[test]
fn silhouettes() {
    let sphere = joined(&[icosphere(1.0, 6), icosphere(0.5, 3)]);
    let side = projected_area(&sphere, Vec3::new(1.0, 2.0, -0.5), 1024);
    println!("disque : {:.4} % d'écart", 100.0 * (side / PI - 1.0));
    assert!((side / PI - 1.0).abs() < 5e-3);
    let block = cuboid(Vec3::new(1.0, 2.0, 3.0));
    for (dir, area) in [(Vec3::X, 6.0), (Vec3::NEG_Y * 9.0, 3.0), (Vec3::Z, 2.0), (Vec3::ONE, 11.0 / 3.0_f64.sqrt())] {
        assert!((projected_area(&block, dir, 1024) / area - 1.0).abs() < 5e-3);
    }
    assert!(projected_area(&block, Vec3::ZERO, 1024) == 0.0 && projected_area(&TriMesh::default(), Vec3::X, 1024) == 0.0);
}

#[test]
fn refinement_is_conforming() {
    for (mesh, edge, limit) in [
        (cuboid(Vec3::new(1.0, 2.0, 0.05)), 0.03, 200_000),
        (cylinder(0.5, 4.0, 40), 0.05, 200_000),
        (Sample::Car.build(), 0.02, 400_000),
        (Sample::Car.build(), 1e-4, 150_000),
        (
            wing(&WingSpec {
                naca: 12,
                root_chord: 0.3,
                tip_chord: 0.1,
                span: 2.0,
                sweep_deg: 20.0,
                dihedral_deg: 5.0,
                chord_points: 10,
                span_sections: 1,
            }),
            0.01,
            60_000,
        ),
    ] {
        let fine = refine_for_display(&mesh, edge, limit);
        let count = fine.mesh.triangles.len();
        assert!(
            count <= limit && fine.source_tri.len() == count && fine.mesh.positions[..mesh.positions.len()] == mesh.positions
        );
        assert!((fine.mesh.surface_area() / mesh.surface_area() - 1.0).abs() < 1e-5);
        let watertight = |m: &TriMesh| {
            let mut edges = std::collections::HashMap::new();
            m.triangles.iter().flat_map(|&[a, b, c]| [(a, b), (b, c), (c, a)]).for_each(|(a, b)| {
                *edges.entry((a.min(b), a.max(b))).or_insert(0) += if a < b { 1 } else { -1 };
            });
            edges.values().all(|&n| n == 0)
        };
        assert!(watertight(&fine.mesh));
        let tolerance = 1e-5 * mesh.surface_area();
        let mut area = vec![0.0_f64; mesh.triangles.len()];
        fine.source_tri.iter().enumerate().for_each(|(i, &s)| area[s as usize] += f64::from(fine.mesh.area_vector(i).length()));
        assert!(area.iter().enumerate().all(|(i, a)| (a - f64::from(mesh.area_vector(i).length())).abs() < tolerance));
        let longest = (0..count)
            .map(|i| {
                let [a, b, c] = fine.mesh.triangle(i);
                a.distance(b).max(b.distance(c)).max(c.distance(a))
            })
            .fold(0.0, f32::max);
        println!("{} -> {count} triangles, arête max {longest:.4} (demandé {edge})", mesh.triangles.len());
        assert!(longest <= edge || count > limit / 3);
    }
}

#[test]
fn samples_are_closed_and_well_placed() {
    for sample in Sample::ALL {
        let mesh = sample.build();
        let (cleaned, report) = clean(&mesh);
        let b = mesh.aabb();
        assert!(
            report.watertight && report.flipped_triangles == 0 && cleaned.triangles.len() == mesh.triangles.len(),
            "{sample:?} {report:?}"
        );
        assert!((5_000..=60_000).contains(&mesh.triangles.len()));
        assert!(b.min.z.abs() < 1e-6 && b.center().x.abs() < 1e-5 && b.center().y.abs() < 1e-5);
        // rapport entre le plus grand côté et la hauteur correspondante
        let mut slender: Vec<f32> = (0..mesh.triangles.len())
            .map(|i| {
                let [p, q, r] = mesh.triangle(i);
                let l = p.distance(q).max(q.distance(r)).max(r.distance(p));
                l * l / (2.0 * mesh.area_vector(i).length())
            })
            .collect();
        slender.sort_by(f32::total_cmp);
        println!(
            "{sample:?} : allongement médian {:.1}, 95 % sous {:.1}",
            slender[slender.len() / 2],
            slender[slender.len() * 95 / 100]
        );
    }
}

#[test]
fn primitives_have_the_right_size() {
    let near = |mesh: &TriMesh, volume: f64, tolerance: f64| (signed_volume(mesh) / volume - 1.0).abs() < tolerance;
    assert!(icosphere(1.0, 0).triangles.len() == 20 && near(&icosphere(2.0, 5), 32.0 / 3.0 * PI, 2e-3));
    let tube = cylinder(0.5, 3.0, 128);
    assert!(near(&tube, 0.75 * PI, 1e-3) && (tube.aabb().size() - Vec3::new(1.0, 3.0, 1.0)).length() < 1e-3);
    // aire du profil NACA 4 chiffres à bord de fuite fermé : 0,6795 t c² (intégrale du polynôme d'épaisseur)
    let spec = WingSpec {
        naca: 12,
        root_chord: 0.5,
        tip_chord: 0.5,
        span: 4.0,
        sweep_deg: 0.0,
        dihedral_deg: 0.0,
        chord_points: 80,
        span_sections: 4,
    };
    let area = 10.0 * 0.12 * (0.2969 / 1.5 - 0.126 / 2.0 - 0.3516 / 3.0 + 0.2843 / 4.0 - 0.1036 / 5.0);
    assert!(near(&wing(&spec), area * 0.25 * 4.0, 1e-3));
    let b = wing(&WingSpec { naca: 2412, ..spec }).aabb();
    assert!((b.min.x + 0.125).abs() < 2e-3 && (b.max.x - 0.375).abs() < 1e-6 && b.max.z > -b.min.z);
    for slant in [0.0, 25.0, 35.0] {
        let body = ahmed_body(slant);
        assert!(clean(&body).1.watertight && signed_volume(&body) > 0.0);
        assert!((body.aabb().size() - Vec3::new(1.044, 0.389, 0.288)).length() < 1e-5 && (body.aabb().min.z - 0.05).abs() < 1e-6);
        let (sin, cos) = f64::from(slant).to_radians().sin_cos();
        // la lunette enlève un prisme au pavé dont le nez est arrondi
        let removed = signed_volume(&ahmed_body(0.0)) - signed_volume(&body);
        assert!((removed - 0.5 * 0.222 * 0.222 * sin * cos * 0.389).abs() < 1e-5);
    }
}

#[test]
fn a_million_triangles_load_quickly() {
    let bytes = binary(&icosphere(1.0, 8));
    let start = Instant::now();
    let loaded = load("grand.stl", &bytes);
    let elapsed = start.elapsed().as_secs_f64();
    println!("{} triangles lus et nettoyés en {elapsed:.2} s", loaded.report.triangles_out);
    assert!(loaded.report.watertight && elapsed < 6.0);
}
