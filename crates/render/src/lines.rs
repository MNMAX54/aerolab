//! Segments fins : arêtes de la veine, flèches du vent, cadre des coupes.

use crate::frame::{FrameResources, Stage};
use crate::gfx::{self, Bind, COMMON, Draw, PASS_GROUP};
use bytemuck::{Pod, Zeroable, cast_slice};
use glam::Vec3;
use wgpu::*;

/// Segment d'épaisseur constante à l'écran.
#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Segment {
    a: Vec3,
    width: f32,
    b: Vec3,
    pad: f32,
    color: [f32; 4],
}

impl Segment {
    pub fn new(a: Vec3, b: Vec3, width: f32, color: [f32; 4]) -> Self {
        Self { a, width, b, pad: 0.0, color }
    }
}

const TUNNEL: [f32; 4] = [0.42, 0.47, 0.53, 0.34];
const WIND: [f32; 4] = [0.60, 0.72, 0.84, 0.85];

/// Arêtes de la veine et trois flèches posées au sol à l'entrée, dans le sens du vent.
pub fn tunnel(lines: &mut Vec<Segment>, stage: &Stage, domain: Option<(Vec3, Vec3)>) {
    let r = stage.platform_radius;
    let (from, length, spread, floor) = match domain {
        Some((min, max)) => {
            let corner = |i: u32| Vec3::select(glam::BVec3::new(i & 1 > 0, i & 2 > 0, i & 4 > 0), max, min);
            for i in 0..8_u32 {
                for axis in [1, 2, 4] {
                    if i & axis == 0 {
                        lines.push(Segment::new(corner(i), corner(i | axis), 1.0, TUNNEL));
                    }
                }
            }
            let size = max - min;
            let length = (0.09 * size.x).min(0.25 * size.y);
            (Vec3::new(min.x + 0.35 * length, 0.5 * (min.y + max.y), 0.0), length, 0.30 * size.y, min.z.max(0.0))
        }
        None => (Vec3::new(-2.1 * r, 0.0, 0.0), 0.55 * r, 0.62 * r, 0.0),
    };
    for side in [-1.0, 0.0, 1.0] {
        let tail = from + Vec3::new(0.0, side * spread, floor + 1e-3 * r);
        let tip = tail + Vec3::X * length;
        lines.push(Segment::new(tail, tip, 1.6, WIND));
        for barb in [-1.0, 1.0] {
            lines.push(Segment::new(tip, tip + Vec3::new(-0.20, 0.10 * barb, 0.0) * length, 1.6, WIND));
        }
    }
}

pub struct LineLayer {
    layout: BindGroupLayout,
    pipeline: RenderPipeline,
    batch: Option<(BindGroup, u32)>,
}

impl LineLayer {
    pub fn new(device: &Device, frame: &FrameResources) -> Self {
        let layout = gfx::layout(device, "segments", ShaderStages::VERTEX, &[Bind::Read]);
        let module = gfx::shader(device, "segments", &[COMMON, include_str!("shaders/lines.wgsl")]);
        let pipeline = Draw::translucent("segments", &module, [Some(&frame.layout), None, Some(&layout)]).build(device);
        Self { layout, pipeline, batch: None }
    }

    pub fn prepare(&mut self, device: &Device, lines: &[Segment]) {
        self.batch = (!lines.is_empty()).then(|| {
            let buffer = gfx::filled_buffer(device, "segments", cast_slice(lines), BufferUsages::STORAGE);
            (gfx::bind(device, "segments", &self.layout, vec![buffer.as_entire_binding()]), lines.len() as u32)
        });
    }

    pub fn draw(&self, pass: &mut RenderPass) {
        if let Some((group, count)) = &self.batch {
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(PASS_GROUP, group, &[]);
            pass.draw(0..6, 0..*count);
        }
    }
}
