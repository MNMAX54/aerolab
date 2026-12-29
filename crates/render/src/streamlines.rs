//! Lignes de courant instantanées, retracées à chaque image sur le GPU.

use crate::StreamlineSettings;
use crate::frame::FrameResources;
use crate::gfx::{self, Bind, COMMON, Draw, FLOW, FLOW_GROUP, PASS_GROUP};
use crate::smoke::upstream_window;
use aero_cfd::VisFields;
use bytemuck::{Pod, Zeroable, bytes_of, cast_slice};
use glam::Vec3;
use wgpu::*;

const POINTS: u32 = 640;
pub const MAX_LINES: u32 = 1500;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct LineUniform {
    step: f32,
    radius: f32,
    min_pixels: f32,
    lines: u32,
    points: u32,
    pad: [u32; 3],
}

pub struct StreamlineLayer {
    device: Device,
    uniform: Buffer,
    trace_layout: BindGroupLayout,
    draw_layout: BindGroupLayout,
    trace: ComputePipeline,
    draw: RenderPipeline,
    path: Option<(u32, Buffer)>,
    group: Option<BindGroup>,
    lines: u32,
}

/// Points de départ : une rangée à la hauteur demandée, ou une trame en quinconce couvrant l'objet.
fn seeds(field: &VisFields, settings: &StreamlineSettings, count: u32) -> Vec<[f32; 4]> {
    let (center, half) = upstream_window(field);
    let across = |i: u32, n: u32| if n < 2 { 0.0 } else { 2.0 * i as f32 / (n - 1) as f32 - 1.0 };
    if let Some(height) = settings.height {
        let z = field.body_min.z + gfx::unit(height, 0.5) * (field.body_max.z - field.body_min.z);
        return (0..count).map(|i| [center.x, center.y + across(i, count) * half.x, z, 0.0]).collect();
    }
    let rows = ((count as f32 * half.y / half.x.max(1e-9)).sqrt().round() as u32).clamp(1, count);
    let place = |i: u32| {
        // Rangées de longueurs égales à une ligne près.
        let row = i * rows / count;
        let first = (row * count).div_ceil(rows);
        let length = ((row + 1) * count).div_ceil(rows) - first;
        let shift = if row.is_multiple_of(2) { 0.0 } else { 1.0 / length as f32 };
        let u = (across(i - first, length) * (1.0 - 1.0 / length as f32) + shift).clamp(-1.0, 1.0);
        (center + Vec3::new(0.0, u * half.x, across(row, rows) * half.y)).extend(0.0).to_array()
    };
    (0..count).map(place).collect()
}

impl StreamlineLayer {
    pub fn new(device: &Device, frame: &FrameResources, flow: &BindGroupLayout) -> Self {
        let trace_layout =
            gfx::layout(device, "lignes (calcul)", ShaderStages::COMPUTE, &[Bind::Uniform, Bind::Read, Bind::Write]);
        let draw_layout = gfx::layout(device, "lignes", ShaderStages::VERTEX, &[Bind::Uniform, Bind::Read, Bind::Read]);
        let shared = include_str!("shaders/streamlines.wgsl");
        let trace =
            gfx::shader(device, "lignes (calcul)", &[COMMON, FLOW, shared, include_str!("shaders/streamlines_trace.wgsl")]);
        let look = gfx::shader(device, "lignes", &[COMMON, shared, include_str!("shaders/streamlines_draw.wgsl")]);
        Self {
            uniform: gfx::uniform_buffer::<LineUniform>(device, "lignes"),
            trace: gfx::compute(device, "lignes (calcul)", &trace, "main", [None, Some(flow), Some(&trace_layout)]),
            draw: Draw {
                topology: PrimitiveTopology::TriangleStrip,
                ..Draw::new("lignes", &look, [Some(&frame.layout), None, Some(&draw_layout)])
            }
            .build(device),
            device: device.clone(),
            trace_layout,
            draw_layout,
            path: None,
            group: None,
            lines: 0,
        }
    }

    pub fn prepare(&mut self, encoder: &mut CommandEncoder, field: &VisFields, settings: &StreamlineSettings) {
        self.lines = settings.count.min(MAX_LINES);
        if self.lines == 0 {
            return;
        }
        let device = &self.device;
        let path = match self.path.take() {
            Some((capacity, buffer)) if capacity >= self.lines => (capacity, buffer),
            _ => (self.lines, gfx::storage_buffer(device, "lignes", 16 * u64::from(self.lines * POINTS), BufferUsages::empty())),
        };
        let starts = seeds(field, settings, self.lines);
        let reach = field.levels[0].spec.max_corner().x as f32 - starts[0][0];
        let uniform = LineUniform {
            step: 1.3 * reach.max(1e-6) / POINTS as f32,
            radius: 0.0028 * (field.body_max - field.body_min).length(),
            min_pixels: 0.8,
            lines: self.lines,
            points: POINTS,
            pad: [0; 3],
        };
        gfx::upload(device, encoder, &self.uniform, bytes_of(&uniform));
        let starts = gfx::filled_buffer(device, "départs", cast_slice(&starts), BufferUsages::STORAGE);
        let group = |layout| {
            let buffers = [&self.uniform, &starts, &path.1];
            gfx::bind(device, "lignes", layout, buffers.map(|b| b.as_entire_binding()).to_vec())
        };
        {
            let mut pass =
                encoder.begin_compute_pass(&ComputePassDescriptor { label: Some("lignes de courant"), timestamp_writes: None });
            pass.set_pipeline(&self.trace);
            pass.set_bind_group(FLOW_GROUP, field.bind_group(), &[]);
            pass.set_bind_group(PASS_GROUP, &group(&self.trace_layout), &[]);
            pass.dispatch_workgroups(self.lines.div_ceil(16), 1, 1);
        }
        self.group = Some(group(&self.draw_layout));
        self.path = Some(path);
    }

    pub fn draw(&self, pass: &mut RenderPass) {
        if let Some(group) = &self.group {
            pass.set_pipeline(&self.draw);
            pass.set_bind_group(PASS_GROUP, group, &[]);
            pass.draw(0..2 * POINTS, 0..self.lines);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gfx::testing::{read, strict_gpu};

    #[test]
    fn lines_keep_their_stream_function_and_step() {
        let gpu = strict_gpu();
        let frame = FrameResources::new(&gpu.device, &gpu.queue);
        let field = VisFields::synthetic_sphere(&gpu, Vec3::ZERO, 1.0);
        let mut layer = StreamlineLayer::new(&gpu.device, &frame, &VisFields::bind_group_layout(&gpu.device));
        let mut encoder = gpu.device.create_command_encoder(&Default::default());
        layer.prepare(&mut encoder, &field, &StreamlineSettings { count: 60, height: None });
        let path: Vec<[f32; 4]> = read(&gpu, encoder, &layer.path.as_ref().unwrap().1);
        let psi = |p: Vec3| 0.5 * (p.y * p.y + p.z * p.z) * (1.0 - p.length().powi(-3));
        let (mut checked, mut worst) = (0, 0.0_f32);
        for line in path.chunks(POINTS as usize) {
            let points: Vec<Vec3> = line.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect();
            for p in points.iter().filter(|p| p.x < -0.1 && p.length() > 1.12) {
                worst = worst.max((psi(*p) - psi(points[0])).abs());
                checked += 1;
            }
        }
        println!("{checked} points, écart maximal {worst:.4}");
        assert!(checked > 1000 && worst < 0.002, "{checked} {worst}");
    }

    #[test]
    fn seeds_cover_the_window_for_any_count() {
        let gpu = strict_gpu();
        let field = VisFields::synthetic_sphere(&gpu, Vec3::ZERO, 1.0);
        let (center, half) = upstream_window(&field);
        for count in [1, 2, 3, 7, 60, MAX_LINES] {
            for height in [None, Some(0.0), Some(f32::NAN)] {
                let starts = seeds(&field, &StreamlineSettings { count, height }, count);
                assert_eq!(starts.len(), count as usize);
                assert!(starts.iter().all(|s| s[0] == center.x && (s[1] - center.y).abs() <= half.x * 1.001 && s[2].is_finite()));
            }
        }
    }
}
