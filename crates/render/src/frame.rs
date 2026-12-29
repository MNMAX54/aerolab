//! État commun à toutes les passes d'une image : caméra, lumière, plateau, échelles.

use crate::gfx::{self, Bind};
use crate::{Camera, Colormap, ViewSettings};
use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3, Vec4};
use wgpu::*;

/// Direction de la source principale (identique à `KEY_DIR` dans common.wgsl).
pub const KEY_DIR: Vec3 = Vec3::new(-0.4191, -0.4990, 0.7585);
pub const SHADOW_SIZE: u32 = 2048;
const PALETTE_WIDTH: u32 = 256;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct FrameUniform {
    view_proj: [f32; 16],
    inv_view_proj: [f32; 16],
    shadow: [f32; 16],
    eye: [f32; 4],
    forward: [f32; 4],
    right: [f32; 4],
    up: [f32; 4],
    viewport: [f32; 4],
    flow_scale: [f32; 4],
    platform: [f32; 4],
    ground: [f32; 4],
}

/// Encombrement de ce qui est posé sur le plateau.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stage {
    /// Sphère englobant l'objet déformé, repère monde
    pub center: Vec3,
    pub radius: f32,
    pub platform_radius: f32,
    pub has_object: bool,
}

impl Stage {
    /// Demi-côté de la carte d'occultation du sol.
    pub fn ground_half(&self) -> f32 {
        2.4 * self.radius
    }
}

/// Projection parallèle d'une sphère vue depuis `toward` ; profondeur 0 du côté de `toward`.
pub fn sphere_projection(toward: Vec3, center: Vec3, radius: f32) -> Mat4 {
    let (u, v) = toward.any_orthonormal_pair();
    let row = |axis: Vec3, scale: f32, offset: f32| (axis * scale).extend(offset - axis.dot(center) * scale);
    Mat4::from_cols(row(u, 1.0 / radius, 0.0), row(v, 1.0 / radius, 0.0), row(-toward, 0.5 / radius, 0.5), Vec4::W).transpose()
}

/// Passe des coordonnées de découpe aux coordonnées de texture, profondeur inchangée.
pub fn clip_to_texture(clip: Mat4) -> Mat4 {
    Mat4::from_translation(Vec3::new(0.5, 0.5, 0.0)) * Mat4::from_scale(Vec3::new(0.5, -0.5, 1.0)) * clip
}

/// (minimum, 1 / étendue), défini même pour une plage vide ou absurde.
pub fn scale((lo, hi): (f32, f32)) -> [f32; 2] {
    let span = hi - lo;
    if !span.is_finite() {
        [0.0, 1.0]
    } else if span.abs() < 1e-30 {
        // Plage nulle : la valeur commune tombe au bas de l'échelle.
        [lo, 0.0]
    } else {
        [lo, 1.0 / span]
    }
}

pub fn shadow_projection(stage: &Stage) -> Mat4 {
    sphere_projection(KEY_DIR, stage.center, stage.radius * 1.03)
}

impl FrameUniform {
    pub fn new(camera: &Camera, (width, height): (u32, u32), stage: &Stage, settings: &ViewSettings, seconds: f32) -> Self {
        let (width, height) = (width as f32, height as f32);
        let aspect = width / height;
        let (right, up, forward) = camera.axes();
        let eye = camera.eye();
        let view_proj = camera.view_projection(aspect);
        let pixel = 2.0 * camera.half_tangents(aspect).1 / height;
        let above = if camera.orthographic { forward.z < 0.0 } else { eye.z > 0.0 };
        let flag = |b: bool| f32::from(u8::from(b));
        let [speed_min, speed_scale] = scale(settings.speed_range);
        let [cp_min, cp_scale] = scale(settings.cp_range);
        Self {
            view_proj: view_proj.to_cols_array(),
            inv_view_proj: view_proj.inverse().to_cols_array(),
            shadow: clip_to_texture(shadow_projection(stage)).to_cols_array(),
            eye: eye.extend(flag(camera.orthographic)).to_array(),
            forward: forward.extend(pixel).to_array(),
            right: right.extend(pixel * camera.radius()).to_array(),
            up: up.extend(2.0 * 1.03 * stage.radius / SHADOW_SIZE as f32).to_array(),
            viewport: [width, height, 1.0 / width, 1.0 / height],
            flow_scale: [speed_min, speed_scale, cp_min, cp_scale],
            platform: [stage.platform_radius, flag(settings.show_platform), seconds, flag(above)],
            ground: [stage.center.x, stage.center.y, stage.ground_half(), flag(stage.has_object)],
        }
    }
}

impl FrameUniform {
    pub fn sees_platform_from_above(&self) -> bool {
        self.platform[3] > 0.5
    }
}

/// Groupe de liaison 0 : uniforme d'image, palettes, cartes d'ombre et d'occultation.
pub struct FrameResources {
    pub layout: BindGroupLayout,
    pub group: BindGroup,
    pub uniform: Buffer,
    pub shadow_map: TextureView,
    pub ground_occlusion: TextureView,
}

pub const GROUND_SIZE: u32 = 256;

impl FrameResources {
    pub fn new(device: &Device, queue: &Queue) -> Self {
        let layout = gfx::layout(
            device,
            "image",
            ShaderStages::VERTEX_FRAGMENT | ShaderStages::COMPUTE,
            &[Bind::Uniform, Bind::Texture, Bind::Sampler, Bind::Depth, Bind::ShadowSampler, Bind::Texture],
        );
        let uniform = gfx::uniform_buffer::<FrameUniform>(device, "image");
        let bindable = TextureUsages::TEXTURE_BINDING;
        let shadow_map = gfx::target(device, "carte d'ombre", (SHADOW_SIZE, SHADOW_SIZE), gfx::DEPTH, 1, bindable);
        let ground_occlusion =
            gfx::target(device, "occultation du sol", (GROUND_SIZE, GROUND_SIZE), TextureFormat::R16Float, 1, bindable);
        let linear = SamplerDescriptor { mag_filter: FilterMode::Linear, min_filter: FilterMode::Linear, ..Default::default() };
        let sampler = device.create_sampler(&linear);
        let compare = device.create_sampler(&SamplerDescriptor { compare: Some(CompareFunction::LessEqual), ..linear });
        let group = gfx::bind(
            device,
            "image",
            &layout,
            vec![
                uniform.as_entire_binding(),
                BindingResource::TextureView(&palette(device, queue)),
                BindingResource::Sampler(&sampler),
                BindingResource::TextureView(&shadow_map),
                BindingResource::Sampler(&compare),
                BindingResource::TextureView(&ground_occlusion),
            ],
        );
        Self { layout, group, uniform, shadow_map, ground_occlusion }
    }
}

fn palette(device: &Device, queue: &Queue) -> TextureView {
    let size = Extent3d { width: PALETTE_WIDTH, height: Colormap::ALL.len() as u32, depth_or_array_layers: 1 };
    let texture = device.create_texture(&TextureDescriptor {
        label: Some("palettes"),
        size,
        mip_level_count: 1,
        sample_count: 1,
        dimension: TextureDimension::D2,
        format: TextureFormat::Rgba8UnormSrgb,
        usage: TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST,
        view_formats: &[],
    });
    let rows = TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(4 * PALETTE_WIDTH), rows_per_image: None };
    queue.write_texture(texture.as_image_copy(), &Colormap::table(PALETTE_WIDTH), rows, size);
    texture.create_view(&TextureViewDescriptor::default())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_sphere_fills_its_projection() {
        let (center, radius) = (Vec3::new(3.0, -2.0, 1.0), 0.4);
        let toward = Vec3::new(0.3, 0.5, 0.8).normalize();
        let m = sphere_projection(toward, center, radius);
        assert!((m.project_point3(center) - Vec3::new(0.0, 0.0, 0.5)).length() < 1e-5);
        assert!(m.project_point3(center + toward * radius).z.abs() < 1e-5);
        assert!((m.project_point3(center - toward * radius).z - 1.0).abs() < 1e-5);
        let side = toward.any_orthonormal_vector();
        assert!((m.project_point3(center + side * radius).truncate().length() - 1.0).abs() < 1e-5);
    }

    #[test]
    fn colour_scales_survive_degenerate_ranges() {
        assert_eq!(scale((-1.0, 3.0)), [-1.0, 0.25]);
        assert_eq!(scale((2.0, 2.0)), [2.0, 0.0]);
        assert_eq!(scale((f32::NAN, 1.0)), [0.0, 1.0]);
    }
}
