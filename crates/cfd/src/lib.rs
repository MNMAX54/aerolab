//! Soufflerie numérique d'AéroLab : Lattice Boltzmann D3Q27 sur GPU, grilles emboîtées, loi de paroi.
//!
//! Repère : le vent souffle vers +X, Z est vertical, le sol éventuel est le plan z = 0. Unités SI partout dans l'API.

#[doc(hidden)]
pub mod analytic;
pub mod flow;
pub mod gpu;
mod kernels;
mod lattice;
pub mod runner;
pub mod setup;
pub mod solver;
pub mod stats;
pub mod vis;

pub use flow::{Coefficients, FlowConditions, Fluid, Ground, Reference};
pub use gpu::Gpu;
pub use runner::{FieldSnapshot, Probe, ProbeSample, SimHandle, SimSnapshot, SimState, VisMode};
#[doc(hidden)]
pub use setup::prepare_with;
pub use setup::{BoundaryLayer, CaseSetup, GridPlan, LevelPlan, Prepared, Quality, plan, prepare};
pub use solver::{Numerics, Simulation};
pub use stats::{ForceSample, Loads, MeanLoads};
pub use vis::{VIS_WGSL, VisFields};
