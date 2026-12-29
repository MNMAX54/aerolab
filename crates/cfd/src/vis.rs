//! Champs 3D publiés pour l'affichage : une texture par niveau de grille.
//!
//! Chaque texel contient `(u/V, v/V, w/V, Cp)` au centre d'une cellule. Les niveaux vont du plus grossier au plus fin.

use crate::Gpu;
use aero_geom::GridSpec;
use glam::{DVec3, Vec3};

pub const MAX_LEVELS: usize = 4;
pub const VIS_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;

/// Fonctions WGSL d'échantillonnage. Remplacer `VIS_GROUP` par l'indice du groupe de liaison avant compilation.
///
/// Fournit `flow_level(p) -> i32` (niveau le plus fin contenant `p`, -1 hors domaine),
/// `flow_at(p) -> vec4<f32>` (vitesse / V et Cp, interpolés), `flow_cell(p) -> f32` (taille de cellule locale, m)
/// et l'uniforme `vis` (`vis.speed` en m/s, `vis.domain_min/max`, `vis.body_min/max`).
pub const VIS_WGSL: &str = r#"
struct VisLevel { origin: vec3<f32>, h: f32, dims: vec3<f32>, pad: f32 }
struct VisUniform {
    levels: array<VisLevel, 4>,
    count: u32, speed: f32, dynamic_pressure: f32, pad: f32,
    domain_min: vec4<f32>, domain_max: vec4<f32>,
    body_min: vec4<f32>, body_max: vec4<f32>,
}
@group(VIS_GROUP) @binding(0) var<uniform> vis: VisUniform;
@group(VIS_GROUP) @binding(1) var vis_sampler: sampler;
@group(VIS_GROUP) @binding(2) var vis_tex0: texture_3d<f32>;
@group(VIS_GROUP) @binding(3) var vis_tex1: texture_3d<f32>;
@group(VIS_GROUP) @binding(4) var vis_tex2: texture_3d<f32>;
@group(VIS_GROUP) @binding(5) var vis_tex3: texture_3d<f32>;

fn flow_level(p: vec3<f32>) -> i32 {
    for (var l = i32(vis.count) - 1; l >= 0; l--) {
        let v = vis.levels[l];
        let g = (p - v.origin) / v.h;
        // une cellule de marge : la couche externe d'un niveau fin est une couche d'interpolation
        let m = select(1.0, 0.0, l == 0);
        if (all(g >= vec3<f32>(m)) && all(g <= v.dims - vec3<f32>(m))) { return l; }
    }
    return -1;
}
fn flow_sample(l: i32, p: vec3<f32>) -> vec4<f32> {
    let v = vis.levels[l];
    let t = (p - v.origin) / (v.h * v.dims);
    switch l {
        case 0: { return textureSampleLevel(vis_tex0, vis_sampler, t, 0.0); }
        case 1: { return textureSampleLevel(vis_tex1, vis_sampler, t, 0.0); }
        case 2: { return textureSampleLevel(vis_tex2, vis_sampler, t, 0.0); }
        default: { return textureSampleLevel(vis_tex3, vis_sampler, t, 0.0); }
    }
}
fn flow_at(p: vec3<f32>) -> vec4<f32> {
    let l = flow_level(p);
    if (l < 0) { return vec4<f32>(1.0, 0.0, 0.0, 0.0); }
    return flow_sample(l, p);
}
fn flow_cell(p: vec3<f32>) -> f32 {
    return vis.levels[max(flow_level(p), 0)].h;
}
"#;

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct LevelUniform {
    origin: [f32; 3],
    h: f32,
    dims: [f32; 3],
    pad: f32,
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Uniform {
    levels: [LevelUniform; MAX_LEVELS],
    count: u32,
    speed: f32,
    dynamic_pressure: f32,
    pad: f32,
    domain_min: [f32; 4],
    domain_max: [f32; 4],
    body_min: [f32; 4],
    body_max: [f32; 4],
}

pub struct VisLevel {
    pub spec: GridSpec,
    pub texture: wgpu::Texture,
    pub view: wgpu::TextureView,
}

pub struct VisFields {
    /// Du plus grossier au plus fin (1 à `MAX_LEVELS`).
    pub levels: Vec<VisLevel>,
    /// Vitesse de référence, m/s
    pub speed: f32,
    /// ½ρV², Pa
    pub dynamic_pressure: f32,
    pub body_min: Vec3,
    pub body_max: Vec3,
    bind_group: wgpu::BindGroup,
}

impl VisFields {
    /// Disposition du groupe de liaison attendu par [`VIS_WGSL`] (visible en vertex, fragment et compute).
    pub fn bind_group_layout(device: &wgpu::Device) -> wgpu::BindGroupLayout {
        let visibility = wgpu::ShaderStages::VERTEX_FRAGMENT | wgpu::ShaderStages::COMPUTE;
        let mut entries = vec![
            wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 1,
                visibility,
                ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                count: None,
            },
        ];
        entries.extend((0..MAX_LEVELS as u32).map(|i| wgpu::BindGroupLayoutEntry {
            binding: 2 + i,
            visibility,
            ty: wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Float { filterable: true },
                view_dimension: wgpu::TextureViewDimension::D3,
                multisampled: false,
            },
            count: None,
        }));
        device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("vis"), entries: &entries })
    }

    pub fn bind_group(&self) -> &wgpu::BindGroup {
        &self.bind_group
    }

    /// Alloue des champs vides (vitesse nulle) pour les niveaux donnés.
    pub fn new(gpu: &Gpu, specs: &[GridSpec], speed: f32, dynamic_pressure: f32, body_min: Vec3, body_max: Vec3) -> Self {
        assert!(!specs.is_empty() && specs.len() <= MAX_LEVELS);
        let levels: Vec<VisLevel> = specs
            .iter()
            .map(|&spec| {
                let texture = gpu.device.create_texture(&wgpu::TextureDescriptor {
                    label: Some("vis level"),
                    size: wgpu::Extent3d { width: spec.dims[0], height: spec.dims[1], depth_or_array_layers: spec.dims[2] },
                    mip_level_count: 1,
                    sample_count: 1,
                    dimension: wgpu::TextureDimension::D3,
                    format: VIS_FORMAT,
                    usage: wgpu::TextureUsages::TEXTURE_BINDING
                        | wgpu::TextureUsages::STORAGE_BINDING
                        | wgpu::TextureUsages::COPY_DST
                        | wgpu::TextureUsages::COPY_SRC,
                    view_formats: &[],
                });
                let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
                VisLevel { spec, texture, view }
            })
            .collect();
        let v4 = |v: Vec3| [v.x, v.y, v.z, 0.0];
        let mut uniform = Uniform {
            levels: [LevelUniform { origin: [0.0; 3], h: 1.0, dims: [1.0; 3], pad: 0.0 }; MAX_LEVELS],
            count: specs.len() as u32,
            speed,
            dynamic_pressure,
            pad: 0.0,
            domain_min: v4(specs[0].origin.as_vec3()),
            domain_max: v4(specs[0].max_corner().as_vec3()),
            body_min: v4(body_min),
            body_max: v4(body_max),
        };
        for (u, s) in uniform.levels.iter_mut().zip(specs) {
            *u = LevelUniform { origin: s.origin.as_vec3().to_array(), h: s.h as f32, dims: s.dims.map(|d| d as f32), pad: 0.0 };
        }
        let buffer = gpu.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("vis uniform"),
            size: size_of::<Uniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        gpu.queue.write_buffer(&buffer, 0, bytemuck::bytes_of(&uniform));
        let sampler = gpu.device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("vis"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let mut entries = vec![
            wgpu::BindGroupEntry { binding: 0, resource: buffer.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(&sampler) },
        ];
        entries.extend((0..MAX_LEVELS).map(|i| wgpu::BindGroupEntry {
            binding: 2 + i as u32,
            resource: wgpu::BindingResource::TextureView(&levels[i.min(levels.len() - 1)].view),
        }));
        let bind_group = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("vis"),
            layout: &Self::bind_group_layout(&gpu.device),
            entries: &entries,
        });
        Self { levels, speed, dynamic_pressure, body_min, body_max, bind_group }
    }

    /// Remplit un niveau depuis le processeur (tests, champs synthétiques).
    pub fn upload(&self, gpu: &Gpu, level: usize, f: impl Fn(Vec3) -> [f32; 4]) {
        let l = &self.levels[level];
        let [nx, ny, nz] = l.spec.dims;
        let mut data = Vec::with_capacity(l.spec.count() * 4);
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    data.extend(f(l.spec.center(i, j, k).as_vec3()).map(half::f16::from_f32));
                }
            }
        }
        gpu.queue.write_texture(
            l.texture.as_image_copy(),
            bytemuck::cast_slice(&data),
            wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(nx * 8), rows_per_image: Some(ny) },
            wgpu::Extent3d { width: nx, height: ny, depth_or_array_layers: nz },
        );
    }

    /// Champ factice pour développer le rendu sans solveur : écoulement potentiel autour d'une sphère,
    /// avec un sillage tourbillonnaire inventé. **Ne représente pas un calcul.**
    pub fn synthetic_sphere(gpu: &Gpu, center: Vec3, radius: f32) -> Self {
        let r = f64::from(radius);
        let c = center.as_dvec3();
        let coarse = GridSpec { origin: c - DVec3::new(4.0, 3.0, 3.0) * r, h: r / 8.0, dims: [96, 48, 48] };
        let fine = GridSpec { origin: c - DVec3::new(1.5, 1.5, 1.5) * r, h: r / 20.0, dims: [100, 60, 60] };
        let fields = Self::new(gpu, &[coarse, fine], 30.0, 551.0, center - Vec3::splat(radius), center + Vec3::splat(radius));
        let flow = move |p: Vec3| {
            let d = (p - center) / radius;
            let r2 = d.length_squared();
            if r2 < 1.0 {
                return [0.0; 4];
            }
            let r3 = r2.powf(1.5);
            let mut u = Vec3::X * (1.0 + 0.5 / r3) - d * (1.5 * d.x / (r3 * r2));
            let radial = (d.y * d.y + d.z * d.z).sqrt();
            if d.x > 0.0 {
                let w = (-(radial / 0.9).powi(4)).exp() * (1.0 - (-d.x).exp());
                let phase = 3.0 * d.x;
                u = u.lerp(Vec3::new(0.35, 0.5 * phase.sin(), 0.5 * phase.cos()), w);
            }
            [u.x, u.y, u.z, 1.0 - u.length_squared()]
        };
        for level in 0..fields.levels.len() {
            fields.upload(gpu, level, flow);
        }
        fields
    }
}
