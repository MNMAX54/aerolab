//! Géométrie d'AéroLab : lecture STL, nettoyage, BVH, voxelisation, modèles d'exemple.
//!
//! Toutes les longueurs sont en **mètres** une fois l'import terminé (le fichier STL, lui, n'a pas d'unité).
//! Repère monde : X = sens du vent, Z = vertical vers le haut, repère direct.

pub mod bvh;
pub mod clean;
pub mod mass;
pub mod mesh;
mod models;
pub mod progress;
pub mod refine;
pub mod samples;
mod shape;
pub mod silhouette;
pub mod stl;
mod topology;
pub mod voxel;

pub use bvh::{Bvh, Closest, RayHit};
pub use clean::{MeshReport, clean};
pub use mass::{MassProperties, mass_properties};
pub use mesh::{Aabb, TriMesh};
pub use progress::Progress;
pub use refine::{RefinedMesh, refine_for_display};
pub use silhouette::projected_area;
pub use stl::{LoadedMesh, load_mesh, load_mesh_bytes, write_stl_binary};
pub use voxel::{CfdVoxels, DIRS, GridSpec, WallCell, voxelize_cfd};
