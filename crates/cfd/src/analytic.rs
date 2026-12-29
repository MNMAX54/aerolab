//! Formes analytiques voxelisées exactement, pour tester le solveur indépendamment du code de géométrie.

use aero_geom::{CfdVoxels, DIRS, GridSpec, TriMesh, WallCell};
use glam::{DVec3, Vec3};
use rayon::prelude::*;

/// Voxelise une forme définie par sa distance signée (négative dedans), supposée exacte près de la surface.
pub fn voxelize(spec: &GridSpec, sdf: impl Fn(DVec3) -> f64 + Sync) -> CfdVoxels {
    let center = |id: usize| {
        let [i, j, k] = spec.coords(id);
        spec.center(i, j, k)
    };
    let solid: Vec<u8> = (0..spec.count()).into_par_iter().map(|id| u8::from(sdf(center(id)) < 0.0)).collect();
    let walls = (0..spec.count())
        .into_par_iter()
        .filter_map(|id| {
            let p = center(id);
            let d0 = sdf(p);
            if d0 < 0.0 || d0 > 1.8 * spec.h {
                return None;
            }
            let mut q = [-1.0f32; 27];
            for (i, c) in DIRS.iter().enumerate() {
                let step = DVec3::from_array(c.map(f64::from)) * spec.h;
                if sdf(p + step) < 0.0 {
                    let (mut lo, mut hi) = (0.0, 1.0);
                    for _ in 0..30 {
                        let mid = 0.5 * (lo + hi);
                        if sdf(p + step * mid) < 0.0 { hi = mid } else { lo = mid }
                    }
                    q[i] = hi.max(1e-3) as f32;
                }
            }
            if q.iter().all(|&v| v < 0.0) {
                return None;
            }
            let e = 1e-4 * spec.h;
            let g = DVec3::from_array(std::array::from_fn(|a| {
                let mut s = DVec3::ZERO;
                s[a] = e;
                sdf(p + s) - sdf(p - s)
            }));
            Some(WallCell { cell: id as u32, q, normal: g.normalize().as_vec3().to_array(), dist: (d0 / spec.h) as f32 })
        })
        .collect();
    CfdVoxels { spec: *spec, solid, walls }
}

/// Maillage qui n'a que la bonne boîte englobante (le solveur n'utilise rien d'autre quand les voxels sont fournis).
pub fn bounding_mesh(lo: Vec3, hi: Vec3) -> TriMesh {
    TriMesh { positions: vec![lo, hi, Vec3::new(lo.x, hi.y, lo.z)], triangles: vec![[0, 1, 2]] }
}
