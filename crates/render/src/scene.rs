//! Scène et passes de rendu.

use crate::frame::{FrameResources, FrameUniform, Stage};
use crate::gfx::{self, Bind, COMMON, Draw, FLOW_GROUP, FRAME_GROUP, PASS_GROUP};
use crate::lines::{self, LineLayer};
use crate::object::{self, ObjectLayer};
use crate::overlays::OverlayLayer;
use crate::slice::{self, SliceLayer};
use crate::smoke::SmokeLayer;
use crate::streamlines::StreamlineLayer;
use crate::vortices::VortexLayer;
use crate::{Camera, Colormap};
use aero_cfd::{Gpu, VisFields};
use aero_geom::TriMesh;
use anyhow::{Context, ensure};
use glam::{Affine3A, Vec3};
use wgpu::*;

/// Ce que montre la couleur de la surface de l'objet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurfaceColor {
    /// Matière neutre éclairée
    Plain,
    /// Coefficient de pression lu dans le tampon des sondes (composante x)
    Pressure,
    /// Scalaire par sommet fourni par `set_vertex_scalar`, échelle `Colormap::Stress`
    Stress,
    /// Idem, `Colormap::Speed`
    Displacement,
    /// Idem, `Colormap::Safety`
    Safety,
}

impl SurfaceColor {
    /// Échelle à montrer en légende ; `None` pour la matière neutre.
    pub fn colormap(self) -> Option<Colormap> {
        match self {
            SurfaceColor::Plain => None,
            SurfaceColor::Pressure => Some(Colormap::Pressure),
            SurfaceColor::Stress => Some(Colormap::Stress),
            SurfaceColor::Displacement => Some(Colormap::Speed),
            SurfaceColor::Safety => Some(Colormap::Safety),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Quantity {
    Speed,
    Pressure,
    Vorticity,
}

impl Quantity {
    /// Échelle de la coupe, à montrer en légende.
    pub fn colormap(self) -> Colormap {
        match self {
            Quantity::Speed => Colormap::Speed,
            Quantity::Pressure => Colormap::Pressure,
            Quantity::Vorticity => Colormap::Stress,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SliceAxis {
    X,
    Y,
    Z,
}

/// Filets de fumée émis par un peigne en amont, portés par le champ courant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SmokeSettings {
    /// 0..1 : quantité de filets
    pub density: f32,
    pub opacity: f32,
    /// Couleur selon la vitesse locale plutôt que blanc
    pub color_by_speed: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StreamlineSettings {
    pub count: u32,
    /// Hauteur (0..1) du plan de départ dans la boîte de l'objet ; `None` = nappe répartie sur toute la hauteur
    pub height: Option<f32>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SliceSettings {
    pub axis: SliceAxis,
    /// Position dans le domaine, 0..1
    pub position: f32,
    pub quantity: Quantity,
    pub opacity: f32,
}

/// Structures tourbillonnaires (critère Q).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VortexSettings {
    /// 0..1 : du plus faible au plus intense
    pub threshold: f32,
    pub opacity: f32,
}

/// Repères ponctuels dessinés dans la scène.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Overlay {
    /// Flèche monde (effort, force ajoutée) ; `length` en m
    Arrow { from: Vec3, direction: Vec3, length: f32, color: [f32; 4] },
    /// Zone de fixation
    Sphere { center: Vec3, radius: f32, color: [f32; 4] },
    /// Petit repère toujours visible (maximum de contrainte, centre de gravité)
    Marker { at: Vec3, color: [f32; 4] },
}

#[derive(Clone, Debug, PartialEq)]
pub struct ViewSettings {
    pub surface: SurfaceColor,
    /// Valeurs aux extrémités de l'échelle de couleur de la surface
    pub surface_range: (f32, f32),
    pub smoke: Option<SmokeSettings>,
    pub streamlines: Option<StreamlineSettings>,
    pub slice: Option<SliceSettings>,
    pub vortices: Option<VortexSettings>,
    /// Échelle de vitesse des couleurs d'écoulement, en multiples de V
    pub speed_range: (f32, f32),
    /// Échelle de Cp des coupes
    pub cp_range: (f32, f32),
    pub show_platform: bool,
    pub show_tunnel: bool,
    pub show_edges: bool,
    /// Amplification du déplacement par sommet (0 = forme d'origine)
    pub deformation: f32,
    /// Montre aussi la forme d'origine en transparence
    pub ghost: bool,
    pub overlays: Vec<Overlay>,
    /// Le vent souffle : la fumée avance (sinon elle se fige)
    pub animate: bool,
}

impl Default for ViewSettings {
    fn default() -> Self {
        Self {
            surface: SurfaceColor::Plain,
            surface_range: (-1.0, 1.0),
            smoke: None,
            streamlines: None,
            slice: None,
            vortices: None,
            speed_range: (0.0, 1.6),
            cp_range: (-1.5, 1.0),
            show_platform: true,
            show_tunnel: true,
            show_edges: false,
            deformation: 0.0,
            ghost: false,
            overlays: Vec::new(),
            animate: true,
        }
    }
}

/// Textures de l'image, refaites quand sa taille change.
struct Targets {
    size: (u32, u32),
    color: TextureView,
    depth: TextureView,
    resolved: TextureView,
    tone_map: BindGroup,
    output: Texture,
    view: TextureView,
}

pub struct Renderer {
    gpu: Gpu,
    frame: FrameResources,
    screen_layout: BindGroupLayout,
    background: RenderPipeline,
    tone_map: RenderPipeline,
    platform: RenderPipeline,
    object: ObjectLayer,
    lines: LineLayer,
    smoke: SmokeLayer,
    streamlines: StreamlineLayer,
    slice: SliceLayer,
    vortices: VortexLayer,
    overlays: OverlayLayer,
    targets: Option<Targets>,
    seconds: f32,
}

/// Image demandée.
struct Shot<'a> {
    size: (u32, u32),
    camera: &'a Camera,
    settings: &'a ViewSettings,
    field: Option<&'a VisFields>,
    dt: f32,
    /// Image isolée : fumée établie et occultation complète dès la première image
    still: bool,
}

/// Rayon du plateau : arrondi à une valeur ronde pour ne pas changer à chaque retouche de l'objet.
fn platform_radius(object: f32) -> f32 {
    let wanted = 1.35 * object;
    let decade = 10_f32.powf(wanted.log10().floor());
    let steps = [1.0, 1.25, 1.6, 2.0, 2.5, 3.2, 4.0, 5.0, 6.3, 8.0, 10.0];
    decade * steps.into_iter().find(|s| s * decade >= wanted * 0.999).unwrap_or(10.0)
}

impl Renderer {
    /// Format de la texture produite.
    pub const FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;

    pub fn new(gpu: &Gpu) -> Self {
        let device = &gpu.device;
        let frame = FrameResources::new(device, &gpu.queue);
        let flow = VisFields::bind_group_layout(device);
        let screen_layout = gfx::layout(device, "écran", ShaderStages::FRAGMENT, &[Bind::Texture]);
        let post = gfx::shader(device, "écran", &[COMMON, include_str!("shaders/post.wgsl")]);
        let background = Draw {
            fragment: Some("fs_background"),
            depth: Some((false, CompareFunction::Always)),
            ..Draw::new("fond", &post, [Some(&frame.layout), None, None])
        };
        let tone_map = Draw {
            fragment: Some("fs_tone_map"),
            depth: None,
            samples: 1,
            target: Self::FORMAT,
            ..Draw::new("écran", &post, [Some(&frame.layout), None, Some(&screen_layout)])
        };
        let floor = gfx::shader(device, "plateau", &[COMMON, include_str!("shaders/platform.wgsl")]);
        Self {
            background: background.build(device),
            tone_map: tone_map.build(device),
            platform: Draw::translucent("plateau", &floor, [Some(&frame.layout), None, None]).build(device),
            object: ObjectLayer::new(device, &frame),
            lines: LineLayer::new(device, &frame),
            smoke: SmokeLayer::new(device, &frame, &flow),
            streamlines: StreamlineLayer::new(device, &frame, &flow),
            slice: SliceLayer::new(device, &frame, &flow),
            vortices: VortexLayer::new(device, &frame, &flow),
            overlays: OverlayLayer::new(device, &frame),
            gpu: gpu.clone(),
            frame,
            screen_layout,
            targets: None,
            seconds: 0.0,
        }
    }

    /// Maillage d'affichage (déjà raffiné), en coordonnées objet. `None` = plateforme vide.
    /// Les valeurs et déplacements par sommet du maillage précédent sont oubliés.
    pub fn set_object(&mut self, mesh: Option<&TriMesh>) {
        self.object.set_mesh(mesh);
    }

    /// Placement objet -> monde, changeable à chaque image (déplacement en direct).
    pub fn set_transform(&mut self, transform: Affine3A) {
        self.object.set_transform(transform);
    }

    /// Résultats des sondes du solveur (`vec4<f32>` par sommet, Cp en x) ; un par sommet du maillage d'affichage.
    /// Le tampon doit avoir l'usage `STORAGE`. Trop court ou absent, la surface est affichée « sans donnée » (gris).
    pub fn set_probe_buffer(&mut self, buffer: Option<wgpu::Buffer>) {
        self.object.set_probes(buffer);
    }

    /// Scalaire par sommet pour `Stress`, `Displacement`, `Safety`. NaN = sans donnée (gris).
    pub fn set_vertex_scalar(&mut self, values: &[f32]) {
        self.object.set_scalars(values);
    }

    /// Déplacement par sommet, m, repère monde.
    pub fn set_vertex_displacement(&mut self, values: &[[f32; 3]]) {
        self.object.set_displacement(values);
    }

    /// Plage de couleur de la coupe de vorticité pour ce champ, 1/s (échelle `Quantity::Vorticity.colormap()`).
    pub fn vorticity_range(field: &VisFields) -> (f32, f32) {
        slice::vorticity_range(field)
    }

    /// Dessine une image de `size` pixels ; `dt` = temps écoulé (s) pour l'animation.
    /// La vue renvoyée reste valable jusqu'au prochain changement de taille.
    pub fn render(
        &mut self,
        encoder: &mut wgpu::CommandEncoder,
        size: (u32, u32),
        camera: &Camera,
        settings: &ViewSettings,
        field: Option<&VisFields>,
        dt: f32,
    ) -> wgpu::TextureView {
        self.draw(encoder, Shot { size, camera, settings, field, dt, still: false })
    }

    /// Image complète relue côté processeur (rapport, capture, tests).
    /// La fumée est montrée établie jusqu'à la sortie de la veine ; la taille de l'image en direct n'est pas affectée.
    pub fn capture(
        &mut self,
        size: (u32, u32),
        camera: &Camera,
        settings: &ViewSettings,
        field: Option<&VisFields>,
    ) -> anyhow::Result<image::RgbaImage> {
        let limit = self.gpu.device.limits().max_texture_dimension_2d;
        ensure!(
            (1..=limit).contains(&size.0) && (1..=limit).contains(&size.1),
            "taille d'image {} x {} impossible : choisir entre 1 et {limit} pixels de côté",
            size.0,
            size.1
        );
        let live = self.targets.take();
        let mut encoder = self.gpu.device.create_command_encoder(&CommandEncoderDescriptor { label: Some("capture") });
        self.draw(&mut encoder, Shot { size, camera, settings, field, dt: 0.0, still: true });
        let shot = std::mem::replace(&mut self.targets, live).context("image non produite")?;
        read_back(&self.gpu, encoder, &shot.output, size)
    }

    fn draw(&mut self, encoder: &mut CommandEncoder, mut shot: Shot) -> TextureView {
        let limit = self.gpu.device.limits().max_texture_dimension_2d;
        shot.size = (shot.size.0.clamp(1, limit), shot.size.1.clamp(1, limit));
        shot.dt = if shot.settings.animate && shot.dt.is_finite() { shot.dt.max(0.0) } else { 0.0 };
        let Shot { size, camera, settings, field, dt, still } = shot;
        self.seconds = (self.seconds + dt) % 3600.0;
        let targets = match self.targets.take() {
            Some(targets) if targets.size == size => targets,
            _ => self.targets(size),
        };
        let stage = self.stage(settings, field);
        let uniform = FrameUniform::new(camera, size, &stage, settings, self.seconds);
        gfx::upload(&self.gpu.device, encoder, &self.frame.uniform, bytemuck::bytes_of(&uniform));
        self.object.prepare(encoder, &self.frame, &stage, settings, still);
        self.prepare_layers(encoder, &shot, &stage);
        self.main_pass(encoder, &targets, settings, field, uniform.sees_platform_from_above());
        {
            let mut pass = gfx::pass(encoder, "écran", Some(&targets.view), None);
            pass.set_pipeline(&self.tone_map);
            pass.set_bind_group(FRAME_GROUP, &self.frame.group, &[]);
            pass.set_bind_group(PASS_GROUP, &targets.tone_map, &[]);
            pass.draw(0..3, 0..1);
        }
        let view = targets.view.clone();
        self.targets = Some(targets);
        view
    }

    /// Encombrement de la scène : l'objet, à défaut la boîte annoncée par le champ, à défaut un mètre.
    fn stage(&self, settings: &ViewSettings, field: Option<&VisFields>) -> Stage {
        let sane = |(center, radius): &(Vec3, f32)| center.is_finite() && radius.is_finite() && *radius > 0.0;
        let still = self.object.bounds(0.0).filter(sane);
        let deformed = self.object.bounds(object::amount(settings)).filter(sane);
        let announced = field.map(|f| ((f.body_min + f.body_max) * 0.5, f.body_min.distance(f.body_max) * 0.5)).filter(sane);
        let (center, radius) = deformed.or(announced).unwrap_or((Vec3::ZERO, 0.5));
        let platform_radius = platform_radius(still.or(announced).map_or(0.5, |b| b.1));
        Stage { center, radius, platform_radius, has_object: deformed.is_some() }
    }

    fn prepare_layers(&mut self, encoder: &mut CommandEncoder, shot: &Shot, stage: &Stage) {
        let Shot { size, camera, settings, field, dt, still } = *shot;
        let device = &self.gpu.device;
        let mut segments = Vec::new();
        if settings.show_tunnel {
            let domain = field.map(|f| (f.levels[0].spec.origin.as_vec3(), f.levels[0].spec.max_corner().as_vec3()));
            lines::tunnel(&mut segments, stage, domain);
        }
        if let Some(field) = field {
            if let Some(smoke) = &settings.smoke {
                self.smoke.prepare(encoder, field, smoke, dt, still);
            }
            if let Some(streamlines) = &settings.streamlines {
                self.streamlines.prepare(encoder, field, streamlines);
            }
            if let Some(slice) = &settings.slice {
                self.slice.prepare(device, field, slice, &mut segments);
            }
            if let Some(vortices) = &settings.vortices {
                let view_proj = camera.view_projection(size.0 as f32 / size.1 as f32);
                self.vortices.prepare(encoder, &self.frame, field, vortices, &self.object, (view_proj, size));
            }
        }
        self.lines.prepare(device, &segments);
        self.overlays.prepare(device, &settings.overlays, stage);
    }

    fn main_pass(
        &self,
        encoder: &mut CommandEncoder,
        targets: &Targets,
        settings: &ViewSettings,
        field: Option<&VisFields>,
        above: bool,
    ) {
        let color = RenderPassColorAttachment {
            view: &targets.color,
            depth_slice: None,
            resolve_target: Some(&targets.resolved),
            ops: Operations { load: LoadOp::Clear(Color::BLACK), store: StoreOp::Discard },
        };
        let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
            label: Some("scène"),
            color_attachments: &[Some(color)],
            depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                view: &targets.depth,
                depth_ops: Some(Operations { load: LoadOp::Clear(1.0), store: StoreOp::Discard }),
                stencil_ops: None,
            }),
            ..Default::default()
        });
        let pass = &mut pass;
        pass.set_bind_group(FRAME_GROUP, &self.frame.group, &[]);
        pass.set_pipeline(&self.background);
        pass.draw(0..3, 0..1);
        if let Some(field) = field {
            pass.set_bind_group(FLOW_GROUP, field.bind_group(), &[]);
        }

        // Surfaces opaques
        self.object.draw(pass, settings.show_edges);
        self.overlays.draw_solid(pass);
        if field.is_some() && settings.streamlines.is_some_and(|s| s.count > 0) {
            self.streamlines.draw(pass);
        }
        // Vu de dessus, le plateau est derrière tout ce qui suit ; vu de dessous, il est devant.
        if settings.show_platform && above {
            self.draw_platform(pass);
        }
        if settings.ghost && object::amount(settings) != 0.0 {
            self.object.draw_ghost(pass);
        }
        self.lines.draw(pass);
        if field.is_some() {
            if settings.slice.is_some() {
                self.slice.draw(pass);
            }
            if settings.vortices.is_some() {
                self.vortices.draw(pass);
            }
            if settings.smoke.is_some() {
                self.smoke.draw(pass);
            }
        }
        if settings.show_platform && !above {
            self.draw_platform(pass);
        }
        self.overlays.draw_translucent(pass);
    }

    fn draw_platform(&self, pass: &mut RenderPass) {
        pass.set_pipeline(&self.platform);
        pass.draw(0..6, 0..1);
    }

    fn targets(&self, size: (u32, u32)) -> Targets {
        let device = &self.gpu.device;
        let transient = TextureUsages::TRANSIENT_ATTACHMENT;
        let resolved = gfx::target(device, "scène", size, gfx::HDR, 1, TextureUsages::TEXTURE_BINDING);
        let output = device.create_texture(&TextureDescriptor {
            label: Some("vue 3D"),
            size: Extent3d { width: size.0, height: size.1, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: TextureDimension::D2,
            format: Self::FORMAT,
            usage: TextureUsages::RENDER_ATTACHMENT | TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        Targets {
            size,
            color: gfx::target(device, "scène (échantillons)", size, gfx::HDR, gfx::SAMPLES, transient),
            depth: gfx::target(device, "scène (profondeur)", size, gfx::DEPTH, gfx::SAMPLES, transient),
            tone_map: gfx::bind(device, "écran", &self.screen_layout, vec![BindingResource::TextureView(&resolved)]),
            resolved,
            view: output.create_view(&TextureViewDescriptor::default()),
            output,
        }
    }
}

/// Soumet l'encodeur puis relit `texture`.
fn read_back(
    gpu: &Gpu,
    mut encoder: CommandEncoder,
    texture: &Texture,
    (width, height): (u32, u32),
) -> anyhow::Result<image::RgbaImage> {
    let row = 4 * width;
    let stride = row.next_multiple_of(COPY_BYTES_PER_ROW_ALIGNMENT);
    let buffer = gpu.device.create_buffer(&BufferDescriptor {
        label: Some("capture"),
        size: u64::from(stride) * u64::from(height),
        usage: BufferUsages::COPY_DST | BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    let layout = TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(stride), rows_per_image: None };
    encoder.copy_texture_to_buffer(texture.as_image_copy(), TexelCopyBufferInfo { buffer: &buffer, layout }, texture.size());
    gpu.queue.submit([encoder.finish()]);
    let (sender, receiver) = std::sync::mpsc::channel();
    buffer.map_async(MapMode::Read, .., move |result| drop(sender.send(result)));
    gpu.wait();
    receiver.recv().context("le GPU n'a pas rendu l'image")?.context("lecture de l'image impossible")?;
    let mapped = buffer.get_mapped_range(..).context("lecture de l'image impossible")?;
    let pixels = mapped.chunks(stride as usize).flat_map(|line| &line[..row as usize]).copied().collect();
    image::RgbaImage::from_raw(width, height, pixels).context("image relue incomplète")
}
