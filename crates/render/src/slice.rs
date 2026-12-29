//! Coupe plane à travers la veine, avec son cadre.

use crate::frame::FrameResources;
use crate::gfx::{self, Bind, COMMON, Draw, FLOW, FLOW_EXTRA, PASS_GROUP};
use crate::lines::Segment;
use crate::{Quantity, SliceAxis, SliceSettings};
use aero_cfd::VisFields;
use bytemuck::cast_slice;
use glam::Vec3;
use wgpu::*;

const FRAME: [f32; 4] = [0.55, 0.60, 0.66, 0.70];

pub struct SliceLayer {
    layout: BindGroupLayout,
    /// Presque opaque : écrit la profondeur, pour cacher la fumée qui passe derrière.
    solid: RenderPipeline,
    translucent: RenderPipeline,
    group: Option<(BindGroup, bool)>,
}

/// Longueur caractéristique de l'objet face au vent, m.
pub fn frontal_length(field: &VisFields) -> f32 {
    let size = (field.body_max - field.body_min).max(Vec3::splat(1e-9));
    (size.y * size.z).sqrt()
}

impl SliceLayer {
    pub fn new(device: &Device, frame: &FrameResources, flow: &BindGroupLayout) -> Self {
        let layout = gfx::layout(device, "coupe", ShaderStages::VERTEX_FRAGMENT, &[Bind::Uniform]);
        let module = gfx::shader(device, "coupe", &[COMMON, FLOW, FLOW_EXTRA, include_str!("shaders/slice.wgsl")]);
        let layouts = [Some(&frame.layout), Some(flow), Some(&layout)];
        let solid = Draw { depth: Some((true, CompareFunction::Less)), ..Draw::translucent("coupe opaque", &module, layouts) }
            .build(device);
        let translucent = Draw::translucent("coupe", &module, layouts).build(device);
        Self { layout, solid, translucent, group: None }
    }

    /// Place la coupe et ajoute son cadre aux segments de l'image.
    pub fn prepare(&mut self, device: &Device, field: &VisFields, settings: &SliceSettings, lines: &mut Vec<Segment>) {
        let domain = &field.levels[0].spec;
        let (lo, hi) = (domain.origin.as_vec3(), domain.max_corner().as_vec3());
        let size = hi - lo;
        let at = gfx::unit(settings.position, 0.5);
        let [x, y, z] = [Vec3::X * size.x, Vec3::Y * size.y, Vec3::Z * size.z];
        let (corner, first, second) = match settings.axis {
            SliceAxis::X => (lo + x * at, y, z),
            SliceAxis::Y => (lo + y * at, x, z),
            SliceAxis::Z => (lo + z * at, x, y),
        };
        let quantity = match settings.quantity {
            Quantity::Speed => 0.0,
            Quantity::Pressure => 1.0,
            Quantity::Vorticity => 2.0,
        };
        let opacity = gfx::unit(settings.opacity, 1.0);
        let top = vorticity_range(field).1 / field.speed.max(1e-9);
        let row = settings.quantity.colormap().row() as f32;
        let data =
            [corner.extend(0.0), first.extend(quantity), second.extend(opacity), glam::Vec4::new(row, 1.0 / top, 0.0, 0.0)];
        let uniform = gfx::filled_buffer(device, "coupe", cast_slice(&data), BufferUsages::UNIFORM);
        let whole = settings.quantity != Quantity::Vorticity && opacity > 0.9;
        self.group = Some((gfx::bind(device, "coupe", &self.layout, vec![uniform.as_entire_binding()]), whole));
        let corners = [corner, corner + first, corner + first + second, corner + second];
        lines.extend((0..4).map(|i| Segment::new(corners[i], corners[(i + 1) % 4], 1.3, FRAME)));
    }

    pub fn draw(&self, pass: &mut RenderPass) {
        if let Some((group, solid)) = &self.group {
            pass.set_pipeline(if *solid { &self.solid } else { &self.translucent });
            pass.set_bind_group(PASS_GROUP, group, &[]);
            pass.draw(0..6, 0..1);
        }
    }
}

/// Plage de la coupe de vorticité, 1/s : de 0 à 10 V/D, D étant la racine de la surface frontale de la boîte de l'objet.
pub fn vorticity_range(field: &VisFields) -> (f32, f32) {
    (0.0, 10.0 * field.speed.abs().max(1e-9) / frontal_length(field))
}
