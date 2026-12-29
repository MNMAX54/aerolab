//! Repères posés par l'application : flèches d'effort, sphères de fixation, marqueurs.

use crate::Overlay;
use crate::frame::{FrameResources, Stage};
use crate::gfx::{self, Bind, COMMON, Draw, PASS_GROUP};
use bytemuck::cast_slice;
use glam::{Vec3, Vec4};
use std::ops::Range;
use wgpu::*;

const ARROW_VERTICES: u32 = 24 * 18;
const SPHERE_VERTICES: u32 = 40 * 20 * 6;

/// Position et taille, direction et épaisseur, couleur.
type Item = [Vec4; 3];

pub struct OverlayLayer {
    layout: BindGroupLayout,
    arrow: RenderPipeline,
    hidden_arrow: RenderPipeline,
    sphere: RenderPipeline,
    marker: RenderPipeline,
    batch: Option<Batch>,
}

struct Batch {
    group: BindGroup,
    arrows: Range<u32>,
    spheres: Range<u32>,
    markers: Range<u32>,
}

/// Ignore les repères non finis ou de taille nulle.
fn item(overlay: &Overlay, stage: &Stage) -> Option<Item> {
    let (at, size, direction, thickness, color) = match *overlay {
        Overlay::Arrow { from, direction, length, color } => {
            let along = direction.try_normalize()? * if length < 0.0 { -1.0 } else { 1.0 };
            (from, length.abs(), along, (0.022 * length.abs()).min(0.012 * stage.radius), color)
        }
        Overlay::Sphere { center, radius, color } => (center, radius, Vec3::Z, 0.0, color),
        Overlay::Marker { at, color } => (at, 1.0, Vec3::Z, 0.0, color),
    };
    let item = [at.extend(size), direction.extend(thickness), Vec4::from(color)];
    (size > 0.0 && item.iter().all(|v| v.is_finite())).then_some(item)
}

impl OverlayLayer {
    pub fn new(device: &Device, frame: &FrameResources) -> Self {
        let layout = gfx::layout(device, "repères", ShaderStages::VERTEX, &[Bind::Read]);
        let module = gfx::shader(device, "repères", &[COMMON, include_str!("shaders/overlays.wgsl")]);
        let layouts = [Some(&frame.layout), None, Some(&layout)];
        let arrow = Draw { vertex: "vs_arrow", fragment: Some("fs_arrow"), ..Draw::new("flèches", &module, layouts) };
        let hidden = Draw {
            vertex: "vs_arrow",
            fragment: Some("fs_arrow_hidden"),
            depth: Some((false, CompareFunction::Greater)),
            cull: Some(Face::Back),
            ..Draw::translucent("flèches cachées", &module, layouts)
        };
        let sphere = Draw {
            vertex: "vs_sphere",
            fragment: Some("fs_sphere"),
            cull: Some(Face::Back),
            ..Draw::translucent("sphères", &module, layouts)
        };
        let marker = Draw {
            vertex: "vs_marker",
            fragment: Some("fs_marker"),
            depth: Some((false, CompareFunction::Always)),
            ..Draw::translucent("marqueurs", &module, layouts)
        };
        let [arrow, hidden_arrow, sphere, marker] = [arrow, hidden, sphere, marker].map(|d| d.build(device));
        Self { layout, arrow, hidden_arrow, sphere, marker, batch: None }
    }

    pub fn prepare(&mut self, device: &Device, overlays: &[Overlay], stage: &Stage) {
        let mut items: Vec<Item> = Vec::new();
        let mut collect = |keep: fn(&Overlay) -> bool| {
            let first = items.len() as u32;
            items.extend(overlays.iter().filter(|o| keep(o)).filter_map(|o| item(o, stage)));
            first..items.len() as u32
        };
        let arrows = collect(|o| matches!(o, Overlay::Arrow { .. }));
        let spheres = collect(|o| matches!(o, Overlay::Sphere { .. }));
        let markers = collect(|o| matches!(o, Overlay::Marker { .. }));
        self.batch = (!items.is_empty()).then(|| {
            let buffer = gfx::filled_buffer(device, "repères", cast_slice(items.as_flattened()), BufferUsages::STORAGE);
            Batch {
                group: gfx::bind(device, "repères", &self.layout, vec![buffer.as_entire_binding()]),
                arrows,
                spheres,
                markers,
            }
        });
    }

    /// Flèches pleines, avec les surfaces opaques.
    pub fn draw_solid(&self, pass: &mut RenderPass) {
        let Some(batch) = &self.batch else { return };
        pass.set_bind_group(PASS_GROUP, &batch.group, &[]);
        pass.set_pipeline(&self.arrow);
        pass.draw(0..ARROW_VERTICES, batch.arrows.clone());
    }

    /// Sphères, partie cachée des flèches et marqueurs, par-dessus le reste.
    pub fn draw_translucent(&self, pass: &mut RenderPass) {
        let Some(batch) = &self.batch else { return };
        pass.set_bind_group(PASS_GROUP, &batch.group, &[]);
        pass.set_pipeline(&self.sphere);
        pass.draw(0..SPHERE_VERTICES, batch.spheres.clone());
        pass.set_pipeline(&self.hidden_arrow);
        pass.draw(0..ARROW_VERTICES, batch.arrows.clone());
        pass.set_pipeline(&self.marker);
        pass.draw(0..6, batch.markers.clone());
    }
}
