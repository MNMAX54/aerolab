//! Calcul de structure d'AéroLab : éléments finis linéaires sur grille cartésienne, cellules coupées intégrées exactement, f64.
//!
//! Tout est en SI (m, N, Pa, kg) et dans le repère soufflerie (X = vent, Z = vertical).

#![allow(clippy::needless_range_loop)] // indices de matrices et de grilles : plus clairs que des itérateurs imbriqués

mod cells;
pub mod combine;
mod element;
mod loads;
pub mod material;
mod multigrid;
mod recover;
pub mod shape;
pub mod solve;
mod sparse;
mod system;

pub use combine::{Combined, combine};
pub use material::{Material, material_library};
pub use solve::{
    CaseResult, FemInput, FemResult, Fill, FixedRegion, Insert, LoadCase, PointForce, Supports, solve, solve_shape,
    solve_with_inserts,
};
