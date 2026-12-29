//! Raccourcis wgpu : tampons, groupes de liaison, pipelines.

use aero_cfd::VIS_WGSL;
use wgpu::*;

pub const HDR: TextureFormat = TextureFormat::Rgba16Float;
pub const DEPTH: TextureFormat = TextureFormat::Depth32Float;
pub const SAMPLES: u32 = 4;

/// Groupes de liaison, identiques dans tous les shaders : image courante, champs d'écoulement, ressources de la passe.
pub const FRAME_GROUP: u32 = 0;
pub const FLOW_GROUP: u32 = 1;
pub const PASS_GROUP: u32 = 2;

/// Nature d'une liaison.
#[derive(Clone, Copy)]
pub enum Bind {
    Uniform,
    /// Tampon lu par le shader
    Read,
    /// Tampon modifié par le shader (calcul seulement)
    Write,
    Texture,
    Volume,
    /// Volume écrit par un shader de calcul
    VolumeWrite,
    Depth,
    Sampler,
    ShadowSampler,
}

pub fn layout(device: &Device, label: &str, visibility: ShaderStages, kinds: &[Bind]) -> BindGroupLayout {
    let buffer = |ty| BindingType::Buffer { ty, has_dynamic_offset: false, min_binding_size: None };
    let texture = |sample_type, view_dimension| BindingType::Texture { sample_type, view_dimension, multisampled: false };
    let filterable = TextureSampleType::Float { filterable: true };
    let entries: Vec<_> = (0..)
        .zip(kinds)
        .map(|(binding, kind)| BindGroupLayoutEntry {
            binding,
            visibility,
            ty: match kind {
                Bind::Uniform => buffer(BufferBindingType::Uniform),
                Bind::Read => buffer(BufferBindingType::Storage { read_only: true }),
                Bind::Write => buffer(BufferBindingType::Storage { read_only: false }),
                Bind::Texture => texture(filterable, TextureViewDimension::D2),
                Bind::Volume => texture(filterable, TextureViewDimension::D3),
                Bind::Depth => texture(TextureSampleType::Depth, TextureViewDimension::D2),
                Bind::VolumeWrite => BindingType::StorageTexture {
                    access: StorageTextureAccess::WriteOnly,
                    format: HDR,
                    view_dimension: TextureViewDimension::D3,
                },
                Bind::Sampler => BindingType::Sampler(SamplerBindingType::Filtering),
                Bind::ShadowSampler => BindingType::Sampler(SamplerBindingType::Comparison),
            },
            count: None,
        })
        .collect();
    device.create_bind_group_layout(&BindGroupLayoutDescriptor { label: Some(label), entries: &entries })
}

/// Lie les ressources dans l'ordre, à partir de 0.
pub fn bind(device: &Device, label: &str, layout: &BindGroupLayout, resources: Vec<BindingResource>) -> BindGroup {
    let entries: Vec<_> = (0..).zip(resources).map(|(binding, resource)| BindGroupEntry { binding, resource }).collect();
    device.create_bind_group(&BindGroupDescriptor { label: Some(label), layout, entries: &entries })
}

/// Module WGSL : le tronc commun, les champs d'écoulement si la passe les lit, puis son propre code.
pub fn shader(device: &Device, label: &str, parts: &[&str]) -> ShaderModule {
    let source = parts.concat().replace("VIS_GROUP", &FLOW_GROUP.to_string());
    device.create_shader_module(ShaderModuleDescriptor { label: Some(label), source: ShaderSource::Wgsl(source.into()) })
}

pub const COMMON: &str = include_str!("shaders/common.wgsl");
pub const FLOW: &str = VIS_WGSL;
pub const FLOW_EXTRA: &str = include_str!("shaders/flow_extra.wgsl");
pub const OBJECT_DATA: &str = include_str!("shaders/object_data.wgsl");

/// Texture 2D à un seul niveau et sa vue.
pub fn target(
    device: &Device,
    label: &str,
    (width, height): (u32, u32),
    format: TextureFormat,
    samples: u32,
    usage: TextureUsages,
) -> TextureView {
    device
        .create_texture(&TextureDescriptor {
            label: Some(label),
            size: Extent3d { width, height, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: samples,
            dimension: TextureDimension::D2,
            format,
            usage: usage | TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        })
        .create_view(&TextureViewDescriptor::default())
}

/// Passe de dessin sur une seule cible, effacée au départ ; la profondeur, si elle existe, est effacée au plus loin et gardée.
pub fn pass<'e>(
    encoder: &'e mut CommandEncoder,
    label: &str,
    color: Option<&TextureView>,
    depth: Option<&TextureView>,
) -> RenderPass<'e> {
    let attachment = color.map(|view| RenderPassColorAttachment {
        view,
        depth_slice: None,
        resolve_target: None,
        ops: Operations { load: LoadOp::Clear(Color::TRANSPARENT), store: StoreOp::Store },
    });
    encoder.begin_render_pass(&RenderPassDescriptor {
        label: Some(label),
        color_attachments: if attachment.is_some() { std::slice::from_ref(&attachment) } else { &[] },
        depth_stencil_attachment: depth.map(|view| RenderPassDepthStencilAttachment {
            view,
            depth_ops: Some(Operations { load: LoadOp::Clear(1.0), store: StoreOp::Store }),
            stencil_ops: None,
        }),
        ..Default::default()
    })
}

/// Lance `invocations` éléments par groupes de 256, sur deux dimensions pour rester sous la limite de 65 535 groupes par axe.
pub fn dispatch_linear(pass: &mut ComputePass, invocations: u32) {
    let groups = invocations.div_ceil(256);
    let row = groups.clamp(1, 32_768);
    pass.dispatch_workgroups(row, groups.div_ceil(row), 1);
}

/// Réglage venu de l'interface, ramené dans 0..1.
pub fn unit(value: f32, fallback: f32) -> f32 {
    if value.is_finite() { value.clamp(0.0, 1.0) } else { fallback }
}

pub fn uniform_buffer<T>(device: &Device, label: &str) -> Buffer {
    device.create_buffer(&BufferDescriptor {
        label: Some(label),
        size: size_of::<T>() as u64,
        usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

/// Tampon de stockage vide, jamais de taille nulle (interdit par les liaisons).
pub fn storage_buffer(device: &Device, label: &str, size: u64, extra: BufferUsages) -> Buffer {
    device.create_buffer(&BufferDescriptor {
        label: Some(label),
        size: size.max(16).next_multiple_of(4),
        usage: BufferUsages::STORAGE | BufferUsages::COPY_DST | BufferUsages::COPY_SRC | extra,
        mapped_at_creation: false,
    })
}

pub fn filled_buffer(device: &Device, label: &str, data: &[u8], usage: BufferUsages) -> Buffer {
    let buffer = device.create_buffer(&BufferDescriptor {
        label: Some(label),
        size: (data.len() as u64).max(16).next_multiple_of(4),
        usage,
        mapped_at_creation: true,
    });
    if let Ok(mut mapped) = buffer.get_mapped_range_mut(..data.len() as u64) {
        mapped.copy_from_slice(data);
    }
    buffer.unmap();
    buffer
}

/// Écrit `data` au point courant de l'encodeur. À la différence de `Queue::write_buffer`, l'ordre reste juste si plusieurs
/// images sont encodées avant d'être soumises.
pub fn upload(device: &Device, encoder: &mut CommandEncoder, target: &Buffer, data: &[u8]) {
    if !data.is_empty() {
        let staging = filled_buffer(device, "transfert", data, BufferUsages::COPY_SRC);
        encoder.copy_buffer_to_buffer(&staging, 0, target, 0, data.len() as u64);
    }
}

/// Description compacte d'un pipeline de dessin ; les valeurs par défaut sont celles de la passe principale.
pub struct Draw<'a> {
    pub label: &'a str,
    pub module: &'a ShaderModule,
    pub vertex: &'a str,
    pub fragment: Option<&'a str>,
    pub layouts: [Option<&'a BindGroupLayout>; 3],
    pub topology: PrimitiveTopology,
    pub cull: Option<Face>,
    pub target: TextureFormat,
    /// Couleur prémultipliée superposée au fond ; sinon remplacement.
    pub blend: bool,
    /// (écriture, comparaison) ; `None` = passe sans profondeur.
    pub depth: Option<(bool, CompareFunction)>,
    pub bias: DepthBiasState,
    pub samples: u32,
}

impl<'a> Draw<'a> {
    pub fn new(label: &'a str, module: &'a ShaderModule, layouts: [Option<&'a BindGroupLayout>; 3]) -> Self {
        Self {
            label,
            module,
            vertex: "vs_main",
            fragment: Some("fs_main"),
            layouts,
            topology: PrimitiveTopology::TriangleList,
            cull: None,
            target: HDR,
            blend: false,
            depth: Some((true, CompareFunction::Less)),
            bias: DepthBiasState::default(),
            samples: SAMPLES,
        }
    }

    /// Couche translucide : testée en profondeur, sans l'écrire.
    pub fn translucent(label: &'a str, module: &'a ShaderModule, layouts: [Option<&'a BindGroupLayout>; 3]) -> Self {
        Self { blend: true, depth: Some((false, CompareFunction::Less)), ..Self::new(label, module, layouts) }
    }

    pub fn build(self, device: &Device) -> RenderPipeline {
        let layout = pipeline_layout(device, self.label, &self.layouts);
        let targets = [Some(ColorTargetState {
            format: self.target,
            blend: self.blend.then_some(BlendState::PREMULTIPLIED_ALPHA_BLENDING),
            write_mask: ColorWrites::ALL,
        })];
        device.create_render_pipeline(&RenderPipelineDescriptor {
            label: Some(self.label),
            layout: Some(&layout),
            vertex: VertexState {
                module: self.module,
                entry_point: Some(self.vertex),
                compilation_options: Default::default(),
                buffers: &[],
            },
            primitive: PrimitiveState { topology: self.topology, cull_mode: self.cull, ..Default::default() },
            depth_stencil: self.depth.map(|(write, compare)| DepthStencilState {
                format: DEPTH,
                depth_write_enabled: Some(write),
                depth_compare: Some(compare),
                stencil: StencilState::default(),
                bias: self.bias,
            }),
            multisample: MultisampleState { count: self.samples, ..Default::default() },
            fragment: self.fragment.map(|entry| FragmentState {
                module: self.module,
                entry_point: Some(entry),
                compilation_options: Default::default(),
                targets: &targets,
            }),
            multiview_mask: None,
            cache: None,
        })
    }
}

pub fn compute(
    device: &Device,
    label: &str,
    module: &ShaderModule,
    entry: &str,
    layouts: [Option<&BindGroupLayout>; 3],
) -> ComputePipeline {
    let layout = pipeline_layout(device, label, &layouts);
    device.create_compute_pipeline(&ComputePipelineDescriptor {
        label: Some(label),
        layout: Some(&layout),
        module,
        entry_point: Some(entry),
        compilation_options: Default::default(),
        cache: None,
    })
}

fn pipeline_layout(device: &Device, label: &str, layouts: &[Option<&BindGroupLayout>; 3]) -> PipelineLayout {
    device.create_pipeline_layout(&PipelineLayoutDescriptor {
        label: Some(label),
        bind_group_layouts: layouts,
        immediate_size: 0,
    })
}

#[cfg(test)]
pub mod testing {
    use super::*;
    use aero_cfd::Gpu;

    /// GPU dont toute erreur de validation fait échouer le test.
    pub fn strict_gpu() -> Gpu {
        let gpu = Gpu::headless().expect("GPU");
        gpu.device.on_uncaptured_error(std::sync::Arc::new(|e: Error| panic!("erreur wgpu : {e}")));
        gpu
    }

    pub fn read<T: bytemuck::Pod>(gpu: &Gpu, mut encoder: CommandEncoder, source: &Buffer) -> Vec<T> {
        let size = source.size();
        let usage = BufferUsages::COPY_DST | BufferUsages::MAP_READ;
        let copy = gpu.device.create_buffer(&BufferDescriptor { label: None, size, usage, mapped_at_creation: false });
        encoder.copy_buffer_to_buffer(source, 0, &copy, 0, size);
        gpu.queue.submit([encoder.finish()]);
        copy.map_async(MapMode::Read, .., |r| r.expect("lecture"));
        gpu.wait();
        bytemuck::pod_collect_to_vec(&copy.get_mapped_range(..).expect("lecture"))
    }
}
