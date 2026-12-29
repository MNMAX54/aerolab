//! Tourbillons : critère Q calculé dans un volume, puis isosurface par lancer de rayons, à résolution réduite.

use crate::VortexSettings;
use crate::frame::FrameResources;
use crate::gfx::{self, Bind, COMMON, Draw, FLOW, FLOW_EXTRA, FLOW_GROUP, FRAME_GROUP, PASS_GROUP};
use crate::object::ObjectLayer;
use crate::slice::frontal_length;
use aero_cfd::VisFields;
use bytemuck::cast_slice;
use glam::{Mat4, UVec3, Vec3, Vec4};
use wgpu::*;

/// Mailles du volume au plus.
const MAX_CELLS: f32 = 1.4e6;
/// Résolution du lancer de rayons rapportée à celle de l'image.
const RESOLUTION: f32 = 0.6;
/// log10 du seuil sur Q (V/D)^-2 aux deux bouts du réglage.
const THRESHOLD: (f32, f32) = (-0.7, 2.3);

struct Volume {
    dims: UVec3,
    view: TextureView,
}

struct Targets {
    size: (u32, u32),
    body: TextureView,
    color: TextureView,
    depth: TextureView,
    composite: BindGroup,
}

pub struct VortexLayer {
    device: Device,
    uniform: Buffer,
    fill_layout: BindGroupLayout,
    march_layout: BindGroupLayout,
    composite_layout: BindGroupLayout,
    fill: ComputePipeline,
    march: RenderPipeline,
    composite: RenderPipeline,
    volume: Option<Volume>,
    targets: Option<Targets>,
}

/// Zone examinée : autour de l'objet et tout son sillage. Renvoie (origine, maille, nombre de mailles).
fn region(field: &VisFields) -> (Vec3, f32, UVec3) {
    let domain = &field.levels[0].spec;
    let (lo, hi) = (domain.origin.as_vec3(), domain.max_corner().as_vec3());
    let size = field.body_max - field.body_min;
    let margin = Vec3::new(0.15 * size.x, 0.30 * size.y.max(size.z), 0.45 * size.z.max(0.4 * size.y));
    let a = (field.body_min - margin).max(lo).min(hi);
    let b = (field.body_max + margin).with_x(hi.x).min(hi).max(a + Vec3::splat(domain.h as f32));
    let extent = b - a;
    let finest = field.levels.last().map_or(domain.h, |l| l.spec.h) as f32;
    let cell = finest.max((extent.x * extent.y * extent.z / MAX_CELLS).cbrt()).max(extent.max_element() / 512.0);
    let dims = (extent / cell).ceil().as_uvec3().clamp(UVec3::splat(2), UVec3::splat(512));
    (a, cell, dims)
}

impl VortexLayer {
    pub fn new(device: &Device, frame: &FrameResources, flow: &BindGroupLayout) -> Self {
        let fill_layout = gfx::layout(device, "critère Q", ShaderStages::COMPUTE, &[Bind::Uniform, Bind::VolumeWrite]);
        let march_layout =
            gfx::layout(device, "tourbillons", ShaderStages::FRAGMENT, &[Bind::Uniform, Bind::Volume, Bind::Depth]);
        let composite_layout = gfx::layout(device, "tourbillons (report)", ShaderStages::FRAGMENT, &[Bind::Texture, Bind::Depth]);
        let shared = include_str!("shaders/vortices.wgsl");
        let fill = gfx::shader(device, "critère Q", &[COMMON, FLOW, FLOW_EXTRA, shared, include_str!("shaders/vortices_q.wgsl")]);
        let look = gfx::shader(device, "tourbillons", &[COMMON, shared, include_str!("shaders/vortices_march.wgsl")]);
        let march = Draw {
            samples: 1,
            depth: Some((true, CompareFunction::Always)),
            ..Draw::new("tourbillons", &look, [Some(&frame.layout), None, Some(&march_layout)])
        };
        let composite = Draw {
            fragment: Some("fs_composite"),
            ..Draw::translucent("tourbillons (report)", &look, [Some(&frame.layout), None, Some(&composite_layout)])
        };
        Self {
            uniform: gfx::uniform_buffer::<[Vec4; 3]>(device, "tourbillons"),
            fill: gfx::compute(device, "critère Q", &fill, "main", [None, Some(flow), Some(&fill_layout)]),
            march: march.build(device),
            composite: composite.build(device),
            device: device.clone(),
            fill_layout,
            march_layout,
            composite_layout,
            volume: None,
            targets: None,
        }
    }

    pub fn prepare(
        &mut self,
        encoder: &mut CommandEncoder,
        frame: &FrameResources,
        field: &VisFields,
        settings: &VortexSettings,
        object: &ObjectLayer,
        (view_proj, size): (Mat4, (u32, u32)),
    ) {
        let (origin, cell, dims) = region(field);
        let volume = match self.volume.take() {
            Some(volume) if volume.dims == dims => volume,
            _ => Volume { dims, view: volume(&self.device, dims) },
        };
        let threshold = 10_f32.powf(THRESHOLD.0 + gfx::unit(settings.threshold, 0.5) * (THRESHOLD.1 - THRESHOLD.0));
        let level = Vec4::new(threshold, gfx::unit(settings.opacity, 1.0), frontal_length(field), 0.0);
        let data = [origin.extend(0.0), (dims.as_vec3() * cell).extend(cell), level];
        gfx::upload(&self.device, encoder, &self.uniform, cast_slice(&data));
        {
            let resources = vec![self.uniform.as_entire_binding(), BindingResource::TextureView(&volume.view)];
            let group = gfx::bind(&self.device, "critère Q", &self.fill_layout, resources);
            let mut pass =
                encoder.begin_compute_pass(&ComputePassDescriptor { label: Some("critère Q"), timestamp_writes: None });
            pass.set_pipeline(&self.fill);
            pass.set_bind_group(FLOW_GROUP, field.bind_group(), &[]);
            pass.set_bind_group(PASS_GROUP, &group, &[]);
            pass.dispatch_workgroups(dims.x.div_ceil(4), dims.y.div_ceil(4), dims.z.div_ceil(4));
        }
        let reduced = |n: u32| ((n as f32 * RESOLUTION).ceil() as u32).max(1);
        let size = (reduced(size.0), reduced(size.1));
        let targets = match self.targets.take() {
            Some(targets) if targets.size == size => targets,
            _ => self.targets(size),
        };
        object.screen_depth(encoder, view_proj, &targets.body);
        let resources = vec![
            self.uniform.as_entire_binding(),
            BindingResource::TextureView(&volume.view),
            BindingResource::TextureView(&targets.body),
        ];
        let group = gfx::bind(&self.device, "tourbillons", &self.march_layout, resources);
        {
            let mut pass = gfx::pass(encoder, "tourbillons", Some(&targets.color), Some(&targets.depth));
            pass.set_pipeline(&self.march);
            pass.set_bind_group(FRAME_GROUP, &frame.group, &[]);
            pass.set_bind_group(PASS_GROUP, &group, &[]);
            pass.draw(0..3, 0..1);
        }
        self.volume = Some(volume);
        self.targets = Some(targets);
    }

    fn targets(&self, size: (u32, u32)) -> Targets {
        let make = |label, format| gfx::target(&self.device, label, size, format, 1, TextureUsages::TEXTURE_BINDING);
        let (body, color, depth) = (make("masque", gfx::DEPTH), make("tourbillons", gfx::HDR), make("tourbillons", gfx::DEPTH));
        let resources = vec![BindingResource::TextureView(&color), BindingResource::TextureView(&depth)];
        let composite = gfx::bind(&self.device, "tourbillons (report)", &self.composite_layout, resources);
        Targets { size, body, color, depth, composite }
    }

    pub fn draw(&self, pass: &mut RenderPass) {
        if let Some(targets) = &self.targets {
            pass.set_pipeline(&self.composite);
            pass.set_bind_group(PASS_GROUP, &targets.composite, &[]);
            pass.draw(0..3, 0..1);
        }
    }
}

fn volume(device: &Device, dims: UVec3) -> TextureView {
    device
        .create_texture(&TextureDescriptor {
            label: Some("critère Q"),
            size: Extent3d { width: dims.x, height: dims.y, depth_or_array_layers: dims.z },
            mip_level_count: 1,
            sample_count: 1,
            dimension: TextureDimension::D3,
            format: gfx::HDR,
            usage: TextureUsages::TEXTURE_BINDING | TextureUsages::STORAGE_BINDING | TextureUsages::COPY_SRC,
            view_formats: &[],
        })
        .create_view(&TextureViewDescriptor::default())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::FrameResources;
    use crate::gfx::testing::{read, strict_gpu};
    use crate::{Camera, ViewSettings};
    use aero_geom::GridSpec;
    use glam::DVec3;

    /// Rotation en bloc : Q = Ω² ; cisaillement pur : Q = 0.
    #[test]
    fn q_criterion_of_rotation_and_shear() {
        let gpu = strict_gpu();
        let frame = FrameResources::new(&gpu.device, &gpu.queue);
        let object = ObjectLayer::new(&gpu.device, &frame);
        let spec = GridSpec { origin: DVec3::splat(-1.0), h: 0.05, dims: [40; 3] };
        let field = VisFields::new(&gpu, &[spec], 10.0, 60.0, Vec3::splat(-0.25), Vec3::splat(0.25));
        let camera = Camera::default();
        let rate = 2.0;
        for (expected, turning) in [((rate * 0.5_f32).powi(2), true), (0.0, false)] {
            field.upload(&gpu, 0, |p| {
                if turning { [3.0 - rate * p.y, rate * p.x, 0.0, 0.0] } else { [3.0 + rate * p.z, 0.0, 0.0, 0.0] }
            });
            let mut layer = VortexLayer::new(&gpu.device, &frame, &VisFields::bind_group_layout(&gpu.device));
            let mut encoder = gpu.device.create_command_encoder(&Default::default());
            let settings = ViewSettings::default();
            let stage = crate::frame::Stage { center: Vec3::ZERO, radius: 1.0, platform_radius: 1.0, has_object: false };
            let uniform = crate::frame::FrameUniform::new(&camera, (64, 64), &stage, &settings, 0.0);
            gfx::upload(&gpu.device, &mut encoder, &frame.uniform, bytemuck::bytes_of(&uniform));
            layer.prepare(
                &mut encoder,
                &frame,
                &field,
                &VortexSettings { threshold: 0.5, opacity: 1.0 },
                &object,
                (camera.view_projection(1.0), (64, 64)),
            );
            let volume = layer.volume.as_ref().unwrap();
            let (dims, row) = (volume.dims, (8 * volume.dims.x).next_multiple_of(256));
            let buffer = gfx::storage_buffer(&gpu.device, "relecture", u64::from(row * dims.y * dims.z), BufferUsages::empty());
            let layout = TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(dims.y) };
            encoder.copy_texture_to_buffer(
                volume.view.texture().as_image_copy(),
                TexelCopyBufferInfo { buffer: &buffer, layout },
                volume.view.texture().size(),
            );
            let texels: Vec<half::f16> = read(&gpu, encoder, &buffer);
            let middle = (row / 2 * (dims.y * (dims.z / 2) + dims.y / 2) + 4 * (dims.x / 2)) as usize;
            let q = f32::from(texels[middle]).exp2() - 1.0;
            println!("Q = {q:.4}, attendu {expected}");
            assert!((q - expected).abs() < 0.01 * expected.max(1.0), "{q} au lieu de {expected}");
        }
    }
}
