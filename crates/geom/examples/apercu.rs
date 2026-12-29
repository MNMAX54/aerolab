//! Aperçu ombré d'un maillage, pour vérifier les modèles à l'œil :
//! `cargo run --release -p aero_geom --example apercu -- <dossier> [fichier.stl]` écrit une image PPM par vue
//! et un STL par modèle d'exemple.

use aero_geom::samples::Sample;
use aero_geom::{Bvh, TriMesh, load_mesh, write_stl_binary};
use glam::Vec3;
use rayon::prelude::*;
use std::path::Path;
use std::sync::Arc;

const SIZE: [usize; 2] = [1000, 640];

fn main() -> anyhow::Result<()> {
    let mut args = std::env::args().skip(1);
    let folder = args.next().unwrap_or_else(|| ".".into());
    let folder = Path::new(&folder);
    if let Some(file) = args.next() {
        let loaded = load_mesh(Path::new(&file))?;
        println!("{:?}\n{:?}", loaded.report, loaded.warnings);
        return views(folder, &loaded.name, loaded.mesh);
    }
    for sample in Sample::ALL {
        let (name, mesh) = (format!("{sample:?}").to_lowercase(), sample.build());
        println!("{name} : {} triangles, {}", mesh.triangles.len(), mesh.aabb().size());
        write_stl_binary(&mesh, &mut std::fs::File::create(folder.join(format!("{name}.stl")))?)?;
        views(folder, &name, mesh)?;
    }
    Ok(())
}

fn views(folder: &Path, name: &str, mesh: TriMesh) -> anyhow::Result<()> {
    let bvh = Bvh::build(Arc::new(mesh));
    for (view, eye) in [(1, Vec3::new(-1.0, -0.9, 0.55)), (2, Vec3::new(1.0, 0.75, 0.4)), (3, Vec3::new(-0.02, -1.0, 0.03))] {
        let mut image = format!("P6 {} {} 255\n", SIZE[0], SIZE[1]).into_bytes();
        image.extend(render(&bvh, eye.normalize()));
        std::fs::write(folder.join(format!("{name}{view}.ppm")), image)?;
    }
    Ok(())
}

/// Projection parallèle, un rayon par quart de pixel, éclairage à deux lampes.
fn render(bvh: &Bvh, eye: Vec3) -> Vec<u8> {
    let bounds = bvh.mesh().aabb();
    let right = Vec3::Z.cross(eye).normalize();
    let up = eye.cross(right);
    let extent = |axis: Vec3| (bounds.size() * axis.abs()).element_sum();
    let step = 1.06 * (extent(right) / SIZE[0] as f32).max(extent(up) / SIZE[1] as f32);
    let far = 2.0 * bounds.diagonal();
    let shade = |x: f32, y: f32| {
        let offset = right * (x - SIZE[0] as f32 * 0.5) * step + up * (SIZE[1] as f32 * 0.5 - y) * step;
        let Some(hit) = bvh.raycast(bounds.center() + offset + eye * far, -eye, 2.0 * far) else { return 0.93 };
        let normal = bvh.mesh().area_vector(hit.tri as usize).normalize_or_zero();
        let key = normal.dot((eye + up * 0.9 - right * 0.5).normalize()).max(0.0);
        let gloss = normal.dot((eye * 1.2 + up).normalize()).max(0.0).powi(40);
        (0.12 + 0.55 * key + 0.10 * (normal.z + 1.0) + 0.25 * gloss).min(1.0)
    };
    (0..SIZE[0] * SIZE[1])
        .into_par_iter()
        .flat_map_iter(|i| {
            let (x, y) = ((i % SIZE[0]) as f32, (i / SIZE[0]) as f32);
            let samples = [(0.25, 0.25), (0.75, 0.25), (0.25, 0.75), (0.75, 0.75)].map(|(dx, dy)| shade(x + dx, y + dy));
            [(samples.iter().sum::<f32>() * 63.75) as u8; 3]
        })
        .collect()
}
