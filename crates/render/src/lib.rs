//! Rendu 3D d'AéroLab (wgpu, hors écran) : objet, plateforme, fumée, lignes de courant, coupes, tourbillons.
//!
//! Le rendu produit une texture RGBA8 sRGB utilisable telle quelle par egui ou exportable en PNG.

pub mod camera;
pub mod colormap;
mod frame;
mod gfx;
mod lines;
mod mesh;
mod object;
mod overlays;
pub mod scene;
mod slice;
mod smoke;
mod streamlines;
mod vortices;

pub use camera::Camera;
pub use colormap::Colormap;
pub use scene::{
    Overlay, Quantity, Renderer, SliceAxis, SliceSettings, SmokeSettings, StreamlineSettings, SurfaceColor, ViewSettings,
    VortexSettings,
};
