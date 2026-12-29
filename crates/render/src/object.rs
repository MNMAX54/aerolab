//! Objet : maillage lu dans des tampons, ombre portée, occultation ambiante, occultation du sol.

use crate::frame::{self, FrameResources, Stage};
use crate::gfx::{self, Bind, COMMON, Draw, OBJECT_DATA, PASS_GROUP};
use crate::mesh::DisplayMesh;
use crate::{SurfaceColor, ViewSettings};
use aero_geom::TriMesh;
use bytemuck::{Pod, Zeroable, cast_slice};
use glam::{Affine3A, Mat4, Vec3};
use wgpu::*;

const SKY_SIZE: u32 = 512;
/// Directions du ciel cumulées pour l'occultation ambiante, réparties sur plusieurs images.
const SKY_DIRECTIONS: u32 = 96;
/// Triangles dessinés au plus par image pour cette tâche de fond.
const SKY_TRIANGLES_PER_FRAME: u32 = 3_000_000;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct ObjectUniform {
    model: [f32; 16],
    cofactor: [[f32; 4]; 3],
    scale: [f32; 4],
    amount: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct SkyUniform {
    projection: [f32; 16],
    toward: [f32; 4],
    count: [u32; 4],
}

/// Maillage chargé sur le GPU.
struct Model {
    vertices: usize,
    triangles: u32,
    corners: u32,
    edges: u32,
    positions: Buffer,
    shaded: Buffer,
    indices: Buffer,
    edge_list: Buffer,
    sky: Buffer,
    displacement: Buffer,
    largest_displacement: f32,
    scalars: Option<Buffer>,
    center: Vec3,
    radius: f32,
    sky_done: u32,
}

/// Ce dont dépendent l'ombre et l'occultation du sol : recalculées seulement si l'un change.
type ShadowKey = (Affine3A, f32, u64);

pub struct ObjectLayer {
    device: Device,
    layout: BindGroupLayout,
    uniform: Buffer,
    /// Valeur NaN lue par tous les sommets quand il n'y a pas de donnée.
    no_data: Buffer,
    projection_layout: BindGroupLayout,
    sky_layout: BindGroupLayout,
    ground_layout: BindGroupLayout,
    sky_depth: TextureView,
    lowest: TextureView,
    raw_occlusion: TextureView,
    linear: Sampler,
    surface: RenderPipeline,
    wire: RenderPipeline,
    ghost: RenderPipeline,
    edges: RenderPipeline,
    depth_world: RenderPipeline,
    depth_rest: RenderPipeline,
    depth_screen: RenderPipeline,
    sky: ComputePipeline,
    gather: RenderPipeline,
    blur: RenderPipeline,
    model: Option<Model>,
    transform: Affine3A,
    probes: Option<Buffer>,
    group: Option<BindGroup>,
    generation: u64,
    shadow_key: Option<ShadowKey>,
}

impl ObjectLayer {
    pub fn new(device: &Device, frame: &FrameResources) -> Self {
        use Bind::*;
        let layout =
            gfx::layout(device, "objet", ShaderStages::VERTEX_FRAGMENT, &[Uniform, Read, Read, Read, Read, Read, Read, Read]);
        let projection_layout = gfx::layout(device, "projection", ShaderStages::VERTEX, &[Uniform]);
        let sky_layout = gfx::layout(device, "ciel", ShaderStages::COMPUTE, &[Uniform, Read, Read, Write, Depth]);
        let ground_layout = gfx::layout(device, "sol", ShaderStages::FRAGMENT, &[Uniform, Texture, Depth, Sampler]);

        let look = gfx::shader(device, "objet", &[COMMON, OBJECT_DATA, include_str!("shaders/object.wgsl")]);
        let layouts = [Some(&frame.layout), None, Some(&layout)];
        let surface = Draw::new("objet", &look, layouts).build(device);
        let wire = Draw { vertex: "vs_wire", ..Draw::new("objet et maillage", &look, layouts) }.build(device);
        let ghost =
            Draw { vertex: "vs_ghost", fragment: Some("fs_ghost"), ..Draw::translucent("forme d'origine", &look, layouts) }
                .build(device);
        let edges =
            Draw { vertex: "vs_edge", fragment: Some("fs_edge"), ..Draw::translucent("arêtes", &look, layouts) }.build(device);

        let depth = gfx::shader(device, "profondeur", &[OBJECT_DATA, include_str!("shaders/depth.wgsl")]);
        let depth_only = |vertex, bias| {
            let layouts = [Some(&projection_layout), None, Some(&layout)];
            Draw { vertex, fragment: None, samples: 1, bias, ..Draw::new("profondeur", &depth, layouts) }.build(device)
        };
        let shadow_bias = DepthBiasState { constant: 0, slope_scale: 1.6, clamp: 0.01 };
        let sky_module = gfx::shader(device, "ciel", &[include_str!("shaders/occlusion.wgsl")]);
        let ground = gfx::shader(device, "sol", &[include_str!("shaders/ground.wgsl")]);
        let ground_pass = |entry| {
            let base = Draw::new("occultation du sol", &ground, [Some(&ground_layout), None, None]);
            Draw { fragment: Some(entry), samples: 1, depth: None, target: TextureFormat::R16Float, ..base }.build(device)
        };
        let readable = TextureUsages::TEXTURE_BINDING;
        let map = |label, size, format| gfx::target(device, label, (size, size), format, 1, readable);
        Self {
            uniform: gfx::uniform_buffer::<ObjectUniform>(device, "objet"),
            no_data: gfx::filled_buffer(device, "sans valeur", cast_slice(&[f32::NAN; 4]), BufferUsages::STORAGE),
            sky_depth: map("ciel", SKY_SIZE, gfx::DEPTH),
            lowest: map("dessous de l'objet", SKY_SIZE, gfx::DEPTH),
            raw_occlusion: map("occultation brute", frame::GROUND_SIZE, TextureFormat::R16Float),
            linear: device.create_sampler(&SamplerDescriptor {
                mag_filter: FilterMode::Linear,
                min_filter: FilterMode::Linear,
                ..Default::default()
            }),
            surface,
            wire,
            ghost,
            edges,
            depth_world: depth_only("vs_world", shadow_bias),
            depth_rest: depth_only("vs_rest", shadow_bias),
            depth_screen: depth_only("vs_screen", DepthBiasState::default()),
            sky: gfx::compute(device, "ciel", &sky_module, "main", [Some(&sky_layout), None, None]),
            gather: ground_pass("fs_gather"),
            blur: ground_pass("fs_blur"),
            layout,
            projection_layout,
            sky_layout,
            ground_layout,
            device: device.clone(),
            model: None,
            transform: Affine3A::IDENTITY,
            probes: None,
            group: None,
            generation: 0,
            shadow_key: None,
        }
    }

    pub fn set_mesh(&mut self, mesh: Option<&TriMesh>) {
        self.generation += 1;
        self.shadow_key = None;
        let Some(mesh) = mesh else {
            self.model = None;
            return;
        };
        let display = DisplayMesh::build(mesh);
        if display.indices.is_empty() {
            self.model = None;
            return;
        }
        let device = &self.device;
        let stored = |label, data: &[u8], extra| gfx::filled_buffer(device, label, data, BufferUsages::STORAGE | extra);
        let none = BufferUsages::empty();
        self.model = Some(Model {
            vertices: display.positions.len(),
            triangles: display.indices.len() as u32 / 3,
            corners: display.shaded.len() as u32,
            edges: display.edges.len() as u32,
            positions: stored("sommets", cast_slice(&display.positions), none),
            shaded: stored("coins", cast_slice(&display.shaded), none),
            indices: stored("indices", cast_slice(&display.indices), BufferUsages::INDEX),
            edge_list: stored("arêtes", cast_slice(&display.edges), none),
            sky: gfx::storage_buffer(device, "ciel", 16 * display.shaded.len() as u64, none),
            displacement: gfx::storage_buffer(device, "déplacement", 12 * display.positions.len() as u64, none),
            largest_displacement: 0.0,
            scalars: None,
            center: display.center,
            radius: display.radius.max(1e-6),
            sky_done: 0,
        });
    }

    pub fn set_transform(&mut self, transform: Affine3A) {
        if transform.is_finite() {
            self.transform = transform;
        }
    }

    pub fn set_probes(&mut self, buffer: Option<Buffer>) {
        self.probes = buffer.filter(|b| {
            let readable = b.usage().contains(BufferUsages::STORAGE);
            if !readable {
                log::warn!("tampon de sondes inutilisable à l'affichage : il lui manque l'usage STORAGE");
            }
            readable
        });
    }

    pub fn set_scalars(&mut self, values: &[f32]) {
        let Some(model) = &mut self.model else { return };
        model.scalars = (values.len() == model.vertices)
            .then(|| gfx::filled_buffer(&self.device, "valeurs", cast_slice(values), BufferUsages::STORAGE));
        if model.scalars.is_none() && !values.is_empty() {
            log::warn!("{} valeurs reçues pour {} sommets : surface affichée sans donnée", values.len(), model.vertices);
        }
    }

    pub fn set_displacement(&mut self, values: &[[f32; 3]]) {
        let Some(model) = &mut self.model else { return };
        let usable = values.len() == model.vertices;
        if !usable && !values.is_empty() {
            log::warn!("{} déplacements reçus pour {} sommets : ignorés", values.len(), model.vertices);
        }
        let clean = |i: usize| values.get(i).filter(|d| usable && d.iter().all(|c| c.is_finite())).copied().unwrap_or([0.0; 3]);
        let data: Vec<[f32; 3]> = (0..model.vertices).map(clean).collect();
        model.largest_displacement = data.iter().map(|&d| Vec3::from(d).length()).fold(0.0, f32::max);
        model.displacement = gfx::filled_buffer(&self.device, "déplacement", cast_slice(&data), BufferUsages::STORAGE);
        self.generation += 1;
    }

    /// Sphère englobante monde de l'objet déformé ; `None` sans objet.
    pub fn bounds(&self, amount: f32) -> Option<(Vec3, f32)> {
        let model = self.model.as_ref()?;
        // Pour une similitude, chaque colonne a la norme du facteur d'échelle ; sinon la norme de Frobenius reste une borne.
        let m = self.transform.matrix3;
        let columns = Vec3::new(m.x_axis.length(), m.y_axis.length(), m.z_axis.length());
        let similar = columns.max_element() - columns.min_element() < 1e-3 * columns.max_element();
        let factor = if similar { columns.max_element() } else { columns.length() };
        let radius = model.radius * factor + amount.abs() * model.largest_displacement;
        Some((self.transform.transform_point3(model.center), radius.max(1e-6)))
    }

    /// Prépare l'image : uniforme, ombre, occultations. À appeler avant la passe principale. `complete` finit l'occultation ambiante.
    pub fn prepare(
        &mut self,
        encoder: &mut CommandEncoder,
        frame: &FrameResources,
        stage: &Stage,
        settings: &ViewSettings,
        complete: bool,
    ) {
        self.group = None;
        let Some(model) = &self.model else { return };
        let amount = amount(settings);
        let values = match settings.surface {
            SurfaceColor::Plain => None,
            SurfaceColor::Pressure => self.probes.as_ref().filter(|b| b.size() >= 16 * model.vertices as u64).map(|b| (b, 4.0)),
            _ => model.scalars.as_ref().map(|b| (b, 1.0)),
        };
        let row = settings.surface.colormap().map_or(-1.0, |map| map.row() as f32);
        let [low, inverse] = frame::scale(settings.surface_range);
        let matrix = Mat4::from(self.transform);
        let [x, y, z] = [matrix.x_axis, matrix.y_axis, matrix.z_axis].map(|c| c.truncate());
        // La normale sortante reste sortante par un miroir : le cofacteur change de signe avec le déterminant.
        let mirror = if self.transform.matrix3.determinant() < 0.0 { -1.0 } else { 1.0 };
        let uniform = ObjectUniform {
            model: matrix.to_cols_array(),
            cofactor: [y.cross(z), z.cross(x), x.cross(y)].map(|c| (c.normalize_or_zero() * mirror).extend(0.0).to_array()),
            scale: [low, inverse, row, values.map_or(0.0, |v| v.1)],
            amount: [amount, 0.0, 0.0, 0.0],
        };
        gfx::upload(&self.device, encoder, &self.uniform, bytemuck::bytes_of(&uniform));
        let buffers = [
            &self.uniform,
            &model.positions,
            &model.shaded,
            &model.indices,
            &model.edge_list,
            &model.sky,
            values.map_or(&self.no_data, |v| v.0),
            &model.displacement,
        ];
        let group = gfx::bind(&self.device, "objet", &self.layout, buffers.map(|b| b.as_entire_binding()).to_vec());

        let key = (self.transform, amount, self.generation);
        if self.shadow_key != Some(key) {
            self.draw_depth(encoder, &self.depth_world, &group, frame::shadow_projection(stage), &frame.shadow_map);
            self.ground_occlusion(encoder, &group, stage, &frame.ground_occlusion);
            self.shadow_key = Some(key);
        }
        let batch = if complete { SKY_DIRECTIONS } else { (SKY_TRIANGLES_PER_FRAME / model.triangles.max(1)).clamp(1, 16) };
        let done = model.sky_done;
        let end = (done + batch).min(SKY_DIRECTIONS);
        for k in done..end {
            self.accumulate_sky(encoder, &group, model, k);
        }
        if let Some(model) = &mut self.model {
            model.sky_done = end;
        }
        self.group = Some(group);
    }

    fn draw_depth(
        &self,
        encoder: &mut CommandEncoder,
        pipeline: &RenderPipeline,
        group: &BindGroup,
        projection: Mat4,
        into: &TextureView,
    ) {
        let Some(model) = &self.model else { return };
        let uniform =
            gfx::filled_buffer(&self.device, "projection", cast_slice(&projection.to_cols_array()), BufferUsages::UNIFORM);
        let camera = gfx::bind(&self.device, "projection", &self.projection_layout, vec![uniform.as_entire_binding()]);
        let mut pass = gfx::pass(encoder, "profondeur", None, Some(into));
        pass.set_pipeline(pipeline);
        pass.set_bind_group(0, &camera, &[]);
        pass.set_bind_group(PASS_GROUP, group, &[]);
        pass.set_index_buffer(model.indices.slice(..), IndexFormat::Uint32);
        pass.draw_indexed(0..3 * model.triangles, 0, 0..1);
    }

    /// Profondeur de l'objet vu par la caméra (cache les tourbillons, calculés à part).
    pub fn screen_depth(&self, encoder: &mut CommandEncoder, view_proj: Mat4, into: &TextureView) {
        match &self.group {
            Some(group) => self.draw_depth(encoder, &self.depth_screen, group, view_proj, into),
            None => drop(gfx::pass(encoder, "profondeur", None, Some(into))),
        }
    }

    fn accumulate_sky(&self, encoder: &mut CommandEncoder, group: &BindGroup, model: &Model, step: u32) {
        // Sphère de Fibonacci, parcourue dans un ordre dispersé pour que l'estimation partielle soit déjà juste.
        let k = (step * 37 % SKY_DIRECTIONS) as f32 + 0.5;
        let z = 1.0 - 2.0 * k / SKY_DIRECTIONS as f32;
        let (sin, cos) = (k * 2.399_963_2).sin_cos();
        let toward = Vec3::new(cos * (1.0 - z * z).sqrt(), sin * (1.0 - z * z).sqrt(), z);
        let projection = frame::sphere_projection(toward, model.center, model.radius * 1.02);
        self.draw_depth(encoder, &self.depth_rest, group, projection, &self.sky_depth);
        let uniform = SkyUniform {
            projection: frame::clip_to_texture(projection).to_cols_array(),
            toward: toward.extend(0.009 * model.radius).to_array(),
            count: [model.corners, 0, 0, 0],
        };
        let uniform = gfx::filled_buffer(&self.device, "ciel", bytemuck::bytes_of(&uniform), BufferUsages::UNIFORM);
        let resources = vec![
            uniform.as_entire_binding(),
            model.positions.as_entire_binding(),
            model.shaded.as_entire_binding(),
            model.sky.as_entire_binding(),
            BindingResource::TextureView(&self.sky_depth),
        ];
        let bindings = gfx::bind(&self.device, "ciel", &self.sky_layout, resources);
        let mut pass = encoder.begin_compute_pass(&ComputePassDescriptor { label: Some("ciel"), timestamp_writes: None });
        pass.set_pipeline(&self.sky);
        pass.set_bind_group(0, &bindings, &[]);
        gfx::dispatch_linear(&mut pass, model.corners);
    }

    fn ground_occlusion(&self, encoder: &mut CommandEncoder, group: &BindGroup, stage: &Stage, into: &TextureView) {
        let (half, top) = (stage.ground_half(), (stage.center.z + stage.radius).max(0.05 * stage.radius));
        // Vue de dessous : la profondeur est la hauteur rapportée à `top`.
        let projection = Mat4::from_scale(Vec3::new(1.0 / half, 1.0 / half, 1.0 / top))
            * Mat4::from_translation(Vec3::new(-stage.center.x, -stage.center.y, 0.0));
        self.draw_depth(encoder, &self.depth_world, group, projection, &self.lowest);
        let size = [stage.radius, half, top, 0.0];
        let uniform = gfx::filled_buffer(&self.device, "sol", cast_slice(&size), BufferUsages::UNIFORM);
        let mut filter = |pipeline: &RenderPipeline, source: &TextureView, into: &TextureView| {
            let resources = vec![
                uniform.as_entire_binding(),
                BindingResource::TextureView(source),
                BindingResource::TextureView(&self.lowest),
                BindingResource::Sampler(&self.linear),
            ];
            let bindings = gfx::bind(&self.device, "sol", &self.ground_layout, resources);
            let mut pass = gfx::pass(encoder, "occultation du sol", Some(into), None);
            pass.set_pipeline(pipeline);
            pass.set_bind_group(0, &bindings, &[]);
            pass.draw(0..3, 0..1);
        };
        // La première passe ne lit pas `source` : on lui donne l'autre texture pour satisfaire la liaison.
        filter(&self.gather, into, &self.raw_occlusion);
        filter(&self.blur, &self.raw_occlusion, into);
    }

    pub fn draw(&self, pass: &mut RenderPass, show_edges: bool) {
        let (Some(model), Some(group)) = (&self.model, &self.group) else { return };
        pass.set_bind_group(PASS_GROUP, group, &[]);
        if show_edges {
            pass.set_pipeline(&self.wire);
            pass.draw(0..3 * model.triangles, 0..1);
            pass.set_pipeline(&self.edges);
            pass.draw(0..6, 0..model.edges);
        } else {
            pass.set_pipeline(&self.surface);
            pass.set_index_buffer(model.indices.slice(..), IndexFormat::Uint32);
            pass.draw_indexed(0..3 * model.triangles, 0, 0..1);
        }
    }

    pub fn draw_ghost(&self, pass: &mut RenderPass) {
        let (Some(model), Some(group)) = (&self.model, &self.group) else { return };
        pass.set_bind_group(PASS_GROUP, group, &[]);
        pass.set_pipeline(&self.ghost);
        pass.set_index_buffer(model.indices.slice(..), IndexFormat::Uint32);
        pass.draw_indexed(0..3 * model.triangles, 0, 0..1);
    }
}

/// Amplification du déplacement, nulle si le réglage est absurde.
pub fn amount(settings: &ViewSettings) -> f32 {
    if settings.deformation.is_finite() { settings.deformation } else { 0.0 }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gfx::testing::{read, strict_gpu};

    /// Quadrilatère de coin `o` et de côtés `u`, `v`, découpé en `n` x `m`.
    fn sheet(o: Vec3, u: Vec3, v: Vec3, n: u32, m: u32) -> TriMesh {
        let point = |i: u32, j: u32| o + u * (i as f32 / n as f32) + v * (j as f32 / m as f32);
        let positions = (0..=m).flat_map(|j| (0..=n).map(move |i| point(i, j))).collect();
        let cells = (0..m).flat_map(|j| (0..n).map(move |i| j * (n + 1) + i));
        TriMesh { positions, triangles: cells.flat_map(|a| [[a, a + 1, a + n + 2], [a, a + n + 2, a + n + 1]]).collect() }
    }

    fn openness(mesh: &TriMesh) -> (DisplayMesh, Vec<[f32; 4]>) {
        let gpu = strict_gpu();
        let frame = FrameResources::new(&gpu.device, &gpu.queue);
        let mut layer = ObjectLayer::new(&gpu.device, &frame);
        layer.set_mesh(Some(mesh));
        let stage = Stage { center: Vec3::ZERO, radius: 1.0, platform_radius: 1.0, has_object: true };
        let mut encoder = gpu.device.create_command_encoder(&Default::default());
        layer.prepare(&mut encoder, &frame, &stage, &ViewSettings::default(), true);
        (DisplayMesh::build(mesh), read(&gpu, encoder, &layer.model.as_ref().unwrap().sky))
    }

    /// Sol au pied d'un long mur de hauteur H : part de ciel visible (1 + cos β) / 2, avec tan β = H / distance.
    #[test]
    fn sky_seen_from_the_foot_of_a_wall() {
        let mut mesh = sheet(Vec3::new(-6.0, 0.0, 0.0), Vec3::X * 12.0, Vec3::Y * 4.0, 24, 16);
        mesh.append(&sheet(Vec3::new(-6.0, 0.0, 0.0), Vec3::Z, Vec3::X * 12.0, 4, 24));
        let (display, sky) = openness(&mesh);
        for distance in [0.5_f32, 1.0, 2.0] {
            let k = display.shaded.iter().position(|s| {
                let p = display.positions[s[0] as usize];
                p[0] == 0.0 && p[1] == distance && p[2] == 0.0
            });
            let s = sky[k.unwrap()];
            let expected = 0.5 * (1.0 + (1.0 / distance).atan().cos());
            println!("distance {distance} : {:.3}, attendu {expected:.3}", s[0] / s[1]);
            assert!((s[0] / s[1] - expected).abs() < 0.05);
        }
    }

    #[test]
    fn a_convex_shape_sees_the_whole_sky() {
        let mesh = TriMesh {
            positions: [Vec3::X, Vec3::NEG_X, Vec3::Y, Vec3::NEG_Y, Vec3::Z, Vec3::NEG_Z].to_vec(),
            triangles: vec![[0, 2, 4], [2, 1, 4], [1, 3, 4], [3, 0, 4], [2, 0, 5], [1, 2, 5], [3, 1, 5], [0, 3, 5]],
        };
        let (_, sky) = openness(&mesh);
        assert!(sky.iter().all(|s| s[0] / s[1] > 0.97), "{sky:?}");
    }
}
