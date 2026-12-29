//! Du cas physique à la grille : domaine, niveaux emboîtés, classement des cellules, coût estimé.

use crate::kernels::{BULK, COVERED, GHOST, GpuWall, HIDDEN, OUTER, SOLID, WALL};
use crate::{FlowConditions, Ground};
use aero_geom::{Bvh, CfdVoxels, DIRS, GridSpec, Progress, TriMesh, WallCell, voxelize_cfd};
use anyhow::ensure;
use glam::{DVec3, Vec3};
use rayon::prelude::*;
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

/// Vitesse du vent en unités de réseau : nombre de Mach numérique 0,13, soit moins de 1 % d'erreur de compressibilité loin du corps.
pub(crate) const U_LATTICE: f64 = 0.075;
/// Au-delà, le niveau le plus grossier est dédoublé.
const MAX_COARSE_CELLS: f64 = 4.0e5;
const MAX_GRID_LEVELS: usize = 6;
/// Octets par cellule : deux jeux de 27 populations, deux champs macroscopiques, une moyenne, un drapeau, un texel d'affichage.
const BYTES_PER_CELL: u64 = 2 * 27 * 4 + 3 * 16 + 4 + 8;

/// Finesse de la grille autour de l'objet.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Quality {
    Preview,
    Normal,
    Fine,
    VeryFine,
}

impl Quality {
    pub const ALL: [Quality; 4] = [Quality::Preview, Quality::Normal, Quality::Fine, Quality::VeryFine];
    pub fn label(self) -> &'static str {
        match self {
            Quality::Preview => "Aperçu",
            Quality::Normal => "Normal",
            Quality::Fine => "Fin",
            Quality::VeryFine => "Très fin",
        }
    }
    /// Nombre de cellules visé dans la grille qui entoure l'objet.
    pub fn fine_cells(self) -> f64 {
        match self {
            Quality::Preview => 0.35e6,
            Quality::Normal => 1.6e6,
            Quality::Fine => 5.0e6,
            Quality::VeryFine => 11.0e6,
        }
    }
}

/// État supposé de la couche limite, que la grille ne peut pas prédire elle-même.
///
/// Sur un corps arrondi et lisse, il change tout : une sphère traîne deux à quatre fois plus tant que la couche limite reste
/// laminaire (Reynolds sous 200 000 environ), car l'écoulement décolle plus tôt.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum BoundaryLayer {
    /// Choix d'après le nombre de Reynolds
    #[default]
    Auto,
    Turbulent,
    Laminar,
}

/// Un calcul d'écoulement complet, tel que décrit par l'utilisateur.
#[derive(Clone)]
pub struct CaseSetup {
    /// Objet dans sa position finale, repère soufflerie, mètres.
    pub mesh: Arc<TriMesh>,
    pub flow: FlowConditions,
    pub ground: Ground,
    pub quality: Quality,
    pub boundary_layer: BoundaryLayer,
    /// Point autour duquel les moments sont calculés (centre de gravité en général).
    pub moment_point: DVec3,
}

#[derive(Clone, Copy, Debug)]
pub struct LevelPlan {
    pub spec: GridSpec,
}

/// Grille prévue et coût, calculés instantanément pour l'interface (aucune voxelisation).
#[derive(Clone, Debug)]
pub struct GridPlan {
    /// Du plus grossier (toute la soufflerie) au plus fin (autour de l'objet).
    pub levels: Vec<LevelPlan>,
    pub cells: u64,
    pub memory_bytes: u64,
    /// Longueur caractéristique de l'écoulement, m : longueur dans le vent, ou taille de face pour un corps plat.
    pub body_length: f64,
    /// Nombre de mises à jour de cellules pour que l'air avance d'une longueur caractéristique
    pub updates_per_length: f64,
}

impl GridPlan {
    /// Durée estimée jusqu'à un résultat stable, pour un débit GPU donné (millions de cellules/s).
    pub fn estimated_seconds(&self, mlups: f64) -> f64 {
        12.0 * self.updates_per_length / (mlups * 1e6)
    }
    /// Taille d'une cellule près de l'objet, m
    pub fn finest_cell(&self) -> f64 {
        self.levels.last().map_or(0.0, |l| l.spec.h)
    }
}

/// Boîte physique d'un niveau avant alignement.
#[derive(Clone, Copy)]
struct Region {
    lo: DVec3,
    hi: DVec3,
}

impl Region {
    fn volume(&self) -> f64 {
        let s = self.hi - self.lo;
        s.x * s.y * s.z
    }
}

/// Marges (amont, côtés, aval) autour de l'objet, en tailles d'objet, du deuxième niveau le plus fin à la soufflerie entière.
const MARGINS: [(f64, f64, f64); MAX_GRID_LEVELS - 1] =
    [(0.20, 0.18, 0.7), (0.50, 0.45, 1.6), (1.2, 1.1, 3.0), (3.0, 3.0, 6.0), (5.0, 5.0, 9.0)];

struct Layout {
    body: Region,
    /// Taille typique près du corps, puis au loin
    near: f64,
    far: f64,
    ground: bool,
}

impl Layout {
    fn new(case: &CaseSetup) -> Self {
        let b = case.mesh.aabb();
        let (lo, hi) = (b.min.as_dvec3(), b.max.as_dvec3());
        let longest = (hi - lo).max_element().max(1e-6);
        let s = (hi - lo).max(DVec3::splat(0.05 * longest));
        // un corps plat face au vent a un sillage à l'échelle de sa face, pas de son volume
        let near = (s.x * s.y * s.z).cbrt().max(0.8 * (s.y * s.z).sqrt());
        Self { body: Region { lo, hi }, near, far: near.max(0.4 * longest), ground: case.ground != Ground::None }
    }

    /// Niveau `k` en partant du plus fin (0), pour une cellule fine de côté `h`, avec `n` niveaux au total.
    fn region(&self, k: usize, n: usize, h: f64) -> Region {
        let (up, side, down) = if k == 0 {
            (8.0 * h, 8.0 * h, 8.0 * h + 0.3 * self.near)
        } else {
            // la dernière boîte est toujours la soufflerie complète
            let m = MARGINS[if k == n - 1 { (k - 1).max(3) } else { k - 1 }];
            let scale = self.near + (self.far - self.near) * (k as f64 / (n - 1) as f64).powi(2);
            // six cellules entre deux frontières de grille, quelle que soit la forme
            let cells = 6.0 * h * f64::from(1u32 << k);
            (m.0 * scale + cells, m.1 * scale + cells, m.2 * scale + cells)
        };
        let mut r = Region { lo: self.body.lo - DVec3::new(up, side, side), hi: self.body.hi + DVec3::new(down, side, side) };
        if self.ground {
            r.lo.z = r.lo.z.max(0.0);
            r.hi.z = r.hi.z.max(self.body.hi.z.max(0.0) + side);
        }
        r
    }

    /// Cellule fine telle que la grille fine contienne `target` cellules.
    fn cell_for(&self, target: f64) -> f64 {
        let (mut lo, mut hi) = (1e-6 * self.near, self.near);
        for _ in 0..60 {
            let h = (lo * hi).sqrt();
            if self.region(0, 5, h).volume() / h.powi(3) > target { lo = h } else { hi = h }
        }
        hi
    }
}

pub fn plan(case: &CaseSetup) -> GridPlan {
    let layout = Layout::new(case);
    let h = layout.cell_for(case.quality.fine_cells());
    let coarse_cells = |n: usize| layout.region(n - 1, n, h).volume() / (h * f64::from(1u32 << (n - 1))).powi(3);
    let n = (4..MAX_GRID_LEVELS).find(|&n| coarse_cells(n) < MAX_COARSE_CELLS).unwrap_or(MAX_GRID_LEVELS);

    // Du plus grossier au plus fin : chaque boîte est alignée sur les cellules de la précédente.
    let h0 = h * f64::from(1u32 << (n - 1));
    let outer = layout.region(n - 1, n, h);
    let center = (layout.body.lo + layout.body.hi) * 0.5;
    // Plan médian de l'objet sur une face de cellule : un objet symétrique voit une grille symétrique.
    let half_y = ((outer.hi.y - center.y) / h0).ceil().max(8.0);
    let nx = ((outer.hi.x - outer.lo.x) / h0).ceil().max(16.0);
    let (z0, nz) = if layout.ground {
        (0.0, (outer.hi.z / h0).ceil().max(8.0))
    } else {
        let half = ((outer.hi.z - center.z) / h0).ceil().max(8.0);
        (center.z - half * h0, 2.0 * half)
    };
    let origin = DVec3::new(outer.lo.x, center.y - half_y * h0, z0);
    let mut specs = vec![GridSpec { origin, h: h0, dims: [nx as u32, 2 * half_y as u32, nz as u32] }];
    for k in (0..n - 1).rev() {
        let parent = specs[specs.len() - 1];
        let r = layout.region(k, n, h);
        // au moins 3 cellules de la grille parente entre deux frontières
        let clear = 3.0;
        let max = DVec3::from_array(parent.dims.map(f64::from)) - DVec3::splat(clear);
        let mut lo = ((r.lo - parent.origin) / parent.h).floor().max(DVec3::splat(clear));
        let hi = ((r.hi - parent.origin) / parent.h).ceil().min(max);
        if layout.ground && parent.origin.z == 0.0 && lo.z <= 2.0 * clear {
            lo.z = 0.0;
        }
        let dims = (hi - lo) * 2.0;
        specs.push(GridSpec {
            origin: parent.origin + lo * parent.h,
            h: parent.h * 0.5,
            dims: [dims.x as u32, dims.y as u32, dims.z as u32],
        });
    }
    let cells = specs.iter().map(|s| s.count() as u64).sum();
    let s = layout.body.hi - layout.body.lo;
    let body_length = s.x.max((s.y * s.z).sqrt()).max(1e-6);
    let per_fine_step: f64 = specs.iter().rev().enumerate().map(|(k, s)| s.count() as f64 / f64::from(1u32 << k)).sum();
    GridPlan {
        levels: specs.into_iter().map(|spec| LevelPlan { spec }).collect(),
        cells,
        memory_bytes: cells * BYTES_PER_CELL,
        body_length,
        updates_per_length: per_fine_step * body_length / (h * U_LATTICE),
    }
}

/// Un niveau classé, prêt pour le GPU.
pub(crate) struct LevelData {
    pub spec: GridSpec,
    pub flags: Vec<u32>,
    /// Parois de l'objet d'abord (`body_walls`), puis cellules posées sur le sol
    pub walls: Vec<GpuWall>,
    pub body_walls: usize,
    /// Point de paroi de chaque cellule de paroi de l'objet, repère soufflerie, m
    pub wall_points: Vec<Vec3>,
    /// Raccord avec le niveau plus grossier : (parente, premier enfant, masque, sol) et (cellule couverte, premier enfant)
    pub parents: Vec<[u32; 4]>,
    pub covered: Vec<[u32; 2]>,
    /// Cellules réellement calculées (pour le débit et le découpage du travail)
    pub active: u64,
}

/// Cas voxelisé, prêt à être envoyé au GPU.
pub struct Prepared {
    pub case: CaseSetup,
    pub plan: GridPlan,
    /// Couche limite traitée comme laminaire (adhérence simple) plutôt que par la loi de paroi turbulente
    pub laminar: bool,
    /// Corps aussi large que long (balle, casque) : la loi de paroi s'applique sans recopier la vitesse d'amont derrière les marches
    pub bluff: bool,
    pub(crate) levels: Vec<LevelData>,
}

impl Prepared {
    /// Limites connues de la simulation pour ce cas, en clair.
    pub(crate) fn reliability_warnings(&self) -> Vec<String> {
        let (flow, plan) = (&self.case.flow, &self.plan);
        let mut out = Vec::new();
        let mach = flow.mach();
        if mach > 0.3 {
            out.push(format!(
                "Mach {mach:.2} : à cette vitesse l'air se comprime, ce que la simulation ignore. Au-delà de Mach 0,3 les efforts \
                 sont approximatifs, et près du son ils sont faux."
            ));
        }
        let re = flow.reynolds(plan.body_length);
        if re < 50.0 {
            out.push(format!("Reynolds {re:.0} : écoulement très visqueux, le calcul est peu précis dans ce régime."));
        }
        let size = self.case.mesh.aabb().size();
        let width = f64::from(size.y.min(size.z));
        if width > 0.6 * f64::from(size.x) && (1e5..6e5).contains(&flow.reynolds(width)) {
            out.push(
                "Si l'objet est arrondi et lisse, il est ici en pleine crise de traînée : selon son état de surface, la traînée \
                 réelle peut varier du simple au triple."
                    .into(),
            );
        }
        let across = f64::from(size.min_element()) / plan.finest_cell();
        if across < 6.0 {
            out.push(format!(
                "L'objet ne fait que {across:.0} cellules d'épaisseur : la portance reste bonne, mais la traînée est surestimée. \
                 Une qualité plus fine l'améliore."
            ));
        }
        out
    }
}

/// Partie lourde côté processeur (voxelisation). À lancer hors du fil d'interface.
pub fn prepare(case: &CaseSetup, progress: &Progress) -> anyhow::Result<Prepared> {
    ensure!(!case.mesh.is_empty(), "L'objet est vide : charge un fichier STL d'abord.");
    progress.stage("Analyse de la forme");
    let bvh = Bvh::build(case.mesh.clone());
    prepare_with(case, progress, |spec| {
        let mut voxels = voxelize_cfd(&bvh, spec, progress)?;
        voxels.walls.par_iter_mut().for_each(|w| face_the_wall(&bvh, spec, w));
        Ok(voxels)
    })
}

/// Comme [`prepare`], avec un voxeliseur au choix (formes analytiques dans les tests).
#[doc(hidden)]
pub fn prepare_with(
    case: &CaseSetup,
    progress: &Progress,
    voxelize: impl Fn(&GridSpec) -> anyhow::Result<CfdVoxels>,
) -> anyhow::Result<Prepared> {
    ensure!(case.flow.speed > 0.0 && case.flow.speed.is_finite(), "La vitesse du vent doit être positive.");
    let plan = plan(case);
    let last = plan.levels.len() - 1;
    let ground = case.ground != Ground::None;
    progress.stage("Découpage de l'espace autour de l'objet");
    let voxels = voxelize(&plan.levels[last].spec)?;
    ensure!(!voxels.walls.is_empty(), "L'objet est trop petit ou invalide : aucune paroi trouvée dans la soufflerie.");
    progress.check()?;
    progress.stage("Préparation des grilles");
    let mut levels = Vec::with_capacity(last + 1);
    for l in 0..=last {
        let spec = plan.levels[l].spec;
        let child = plan.levels.get(l + 1).map(|c| c.spec);
        levels.push(classify(spec, l == 0, child, ground && spec.origin.z == 0.0, (l == last).then_some(&voxels)));
        progress.check()?;
    }
    let finest = &mut levels[last];
    let body = &mut finest.walls[..finest.body_walls];
    let directions = edge_directions(&sharp_edge_points(&case.mesh, &finest.spec), &finest.spec, body);
    body.iter_mut().zip(directions).for_each(|(w, d)| w.edge = d);
    for l in 1..=last {
        let (parents, covered) = links(&levels[l - 1].spec, &levels[l].spec, ground);
        levels[l].parents = parents;
        levels[l].covered = covered;
    }
    let laminar = is_laminar(case, &plan);
    Ok(Prepared { case: case.clone(), plan, laminar, bluff: is_bluff(case), levels })
}

/// Régime de couche limite retenu. Un corps ramassé et arrondi (balle, casque) décolle tôt tant que sa couche limite est laminaire ;
/// un corps profilé garde un écoulement attaché, que la loi de paroi rend mieux dès que le Reynolds dépasse quelques dizaines de milliers.
fn is_laminar(case: &CaseSetup, plan: &GridPlan) -> bool {
    match case.boundary_layer {
        BoundaryLayer::Laminar => true,
        BoundaryLayer::Turbulent => false,
        BoundaryLayer::Auto => {
            let s = case.mesh.aabb().size().as_dvec3();
            case.flow.reynolds(plan.body_length) < 2e4 || (is_bluff(case) && case.flow.reynolds(s.y.min(s.z)) < 2.5e5)
        }
    }
}

fn is_bluff(case: &CaseSetup) -> bool {
    let s = case.mesh.aabb().size();
    s.y.min(s.z) > 0.6 * s.x
}

/// Arêtes vives saillantes (et bords de feuille), découpées en points espacés d'une fraction de cellule, en coordonnées de grille.
fn sharp_edge_points(mesh: &TriMesh, spec: &GridSpec) -> Vec<DVec3> {
    // 30° : au-delà, l'air ne suit plus la pente (angle critique de la lunette du corps d'Ahmed)
    const CREASE_COS: f32 = 0.866;
    let bounds = mesh.aabb();
    // sommets soudés par position : un STL brut ne partage pas ses sommets
    let mut ids = HashMap::new();
    let key = |p: Vec3| ((p - bounds.min) / (1e-5 * bounds.diagonal().max(1e-9))).round().as_ivec3();
    let mut weld = Vec::with_capacity(mesh.positions.len());
    for &p in &mesh.positions {
        let n = ids.len() as u32;
        weld.push(*ids.entry(key(p)).or_insert(n));
    }
    // par arête : extrémités, puis (sommet opposé, normale) de chaque face adjacente
    type Faces = Vec<(Vec3, Vec3)>;
    let mut edges: HashMap<(u32, u32), (Vec3, Vec3, Faces)> = HashMap::new();
    for (i, t) in mesh.triangles.iter().enumerate() {
        let normal = mesh.area_vector(i).normalize_or_zero();
        for e in 0..3 {
            let [a, b, c] = [t[e], t[(e + 1) % 3], t[(e + 2) % 3]].map(|v| v as usize);
            let k = (weld[a].min(weld[b]), weld[a].max(weld[b]));
            let entry = edges.entry(k).or_insert((mesh.positions[a], mesh.positions[b], Vec::new()));
            entry.2.push((mesh.positions[c], normal));
        }
    }
    let mut points = Vec::new();
    for (a, b, faces) in edges.values() {
        let sharp = match faces[..] {
            [_] => true,
            [(_, n0), (c1, n1)] => n0.dot(n1) < CREASE_COS && (c1 - *a).dot(n0) < 0.0,
            _ => false,
        };
        if sharp {
            let [a, b] = [a, b].map(|p| (p.as_dvec3() - spec.origin) / spec.h);
            let steps = (a.distance(b) / 0.5).ceil().max(1.0) as u32;
            points.extend((0..=steps).map(|s| a.lerp(b, f64::from(s) / f64::from(steps))));
        }
    }
    points
}

/// Direction (3 octets signés) et distance (1 octet, 127 = `RADIUS`) de l'arête vive la plus proche vers la cellule, dans le plan de
/// la paroi ; 0 = aucune arête à proximité.
///
/// Le noyau s'en sert pour reconnaître un air qui vient de contourner l'angle : il y a décollé, et le faire glisser l'aiderait à
/// recoller. Un cube perdrait un quart de sa traînée.
fn edge_directions(points: &[DVec3], spec: &GridSpec, walls: &[GpuWall]) -> Vec<u32> {
    const RADIUS: f64 = 2.5; // aussi dans wall.wgsl
    let mut buckets: HashMap<[i32; 3], Vec<DVec3>> = HashMap::new();
    let bucket = |p: DVec3| (p / RADIUS).floor().as_ivec3().to_array();
    for &p in points {
        buckets.entry(bucket(p)).or_default().push(p);
    }
    let direction = |w: &GpuWall| {
        let [i, j, k] = spec.coords(w.cell as usize).map(|c| f64::from(c) + 0.5);
        let n = Vec3::from_array(w.normal).as_dvec3();
        let foot = DVec3::new(i, j, k) - n * f64::from(w.dist);
        let [x, y, z] = bucket(foot);
        let around = (0..27).filter_map(|c| buckets.get(&[x + c % 3 - 1, y + c / 3 % 3 - 1, z + c / 9 - 1])).flatten();
        let nearest = around.min_by(|a, b| a.distance_squared(foot).total_cmp(&b.distance_squared(foot)))?;
        (nearest.distance(foot) < RADIUS).then(|| {
            let e = foot - *nearest;
            let e = e - n * e.dot(n);
            // cellule au droit de l'arête elle-même : pas de face en aval, rien à décoller
            if e.length() < 0.3 {
                return 0;
            }
            let distance = (e.length() / RADIUS * 127.0).clamp(1.0, 127.0);
            let e = e.normalize() * 127.0;
            u32::from_le_bytes([e.x as i8 as u8, e.y as i8 as u8, e.z as i8 as u8, distance as u8])
        })
    };
    walls.par_iter().map(|w| direction(w).unwrap_or(0)).collect()
}

/// Boîte d'un niveau fin exprimée en cellules du niveau parent : `lo` inclus, `hi` exclu.
fn child_box(parent: &GridSpec, child: &GridSpec) -> ([u32; 3], [u32; 3]) {
    let lo = ((child.origin - parent.origin) / parent.h).round();
    let lo = [lo.x as u32, lo.y as u32, lo.z as u32];
    (lo, std::array::from_fn(|a| lo[a] + child.dims[a] / 2))
}

/// Profondeur d'une cellule parente dans la boîte fine (0 = sur le bord) ; `None` hors de la boîte.
/// Une boîte posée sur le sol n'a pas de bord inférieur.
fn depth(c: [u32; 3], lo: [u32; 3], hi: [u32; 3], open_bottom: bool) -> Option<u32> {
    let mut d = u32::MAX;
    for a in 0..3 {
        if c[a] < lo[a] || c[a] >= hi[a] {
            return None;
        }
        if !(open_bottom && a == 2) {
            d = d.min(c[a] - lo[a]);
        }
        d = d.min(hi[a] - 1 - c[a]);
    }
    Some(d)
}

fn classify(spec: GridSpec, outermost: bool, child: Option<GridSpec>, ground: bool, voxels: Option<&CfdVoxels>) -> LevelData {
    let [nx, ny, nz] = spec.dims;
    let child = child.map(|c| child_box(&spec, &c));
    let border = if outermost { OUTER } else { GHOST };
    let mut flags = vec![BULK; spec.count()];
    let plane = (nx * ny) as usize;
    flags.par_chunks_mut(plane).enumerate().for_each(|(k, slab)| {
        let k = k as u32;
        for j in 0..ny {
            for i in 0..nx {
                let edge = i == 0 || j == 0 || i == nx - 1 || j == ny - 1 || k == nz - 1 || (k == 0 && !ground);
                let inside = child.and_then(|(lo, hi)| depth([i, j, k], lo, hi, ground && lo[2] == 0));
                let kind = match inside {
                    _ if edge => border,
                    Some(2) => COVERED,
                    Some(3..) => HIDDEN,
                    _ if ground && k == 0 => WALL,
                    _ => BULK,
                };
                let sponge = if outermost { sponge([i, j, k], spec.dims, ground) } else { 0 };
                slab[(i + nx * j) as usize] = kind | sponge << 8;
            }
        }
    });
    let (mut walls, mut wall_points) = (Vec::new(), Vec::new());
    if let Some(v) = voxels {
        flags.par_iter_mut().zip(&v.solid).for_each(|(f, &s)| {
            if s != 0 && *f & 7 != border {
                *f = SOLID
            }
        });
        let body: Vec<_> = v.walls.par_iter().filter(|w| matches!(flags[w.cell as usize] & 7, BULK | WALL)).copied().collect();
        for w in &body {
            flags[w.cell as usize] = WALL;
        }
        let normals = flatten_thin_walls(&spec, &flags, &body);
        walls =
            body.par_iter().zip(normals).map(|(w, normal)| gpu_wall(&spec, &flags, &WallCell { normal, ..*w }, ground)).collect();
        wall_points = body
            .iter()
            .map(|w| {
                let [i, j, k] = spec.coords(w.cell as usize);
                (spec.center(i, j, k) - Vec3::from_array(w.normal).as_dvec3() * f64::from(w.dist) * spec.h).as_vec3()
            })
            .collect();
    }
    let body_walls = walls.len();
    if ground {
        let on_body: HashSet<u32> = walls.iter().map(|w| w.cell).collect();
        walls.extend((0..plane as u32).filter(|c| flags[*c as usize] & 7 == WALL && !on_body.contains(c)).map(|cell| {
            let q = std::array::from_fn(|i| if DIRS[i][2] < 0 { 0.5 } else { -1.0 });
            gpu_wall(&spec, &flags, &WallCell { cell, q, normal: [0.0, 0.0, 1.0], dist: 0.5 }, true)
        }));
        for w in &mut walls[body_walls..] {
            w.kind = 1;
        }
    }
    let active = flags.par_iter().filter(|&&f| matches!(f & 7, BULK | WALL)).count() as u64;
    LevelData { spec, flags, walls, body_walls, wall_points, parents: Vec::new(), covered: Vec::new(), active }
}

/// Force de l'éponge (0..255) : absorbe les ondes de pression avant qu'elles n'atteignent le bord de la soufflerie.
fn sponge(c: [u32; 3], dims: [u32; 3], ground: bool) -> u32 {
    let mut s: f64 = 0.0;
    for a in 0..3 {
        let width = (f64::from(dims[a]) * 0.12).max(5.0);
        let from_lo = if a == 2 && ground { f64::INFINITY } else { f64::from(c[a]) };
        let d = from_lo.min(f64::from(dims[a] - 1 - c[a]));
        s = s.max(1.0 - d / width);
    }
    (s * s * 255.0) as u32
}

/// Remplace la normale « vers le point le plus proche » par celle des faces que les liens de la cellule traversent, et la distance par
/// celle au plan de ces faces. Au droit d'une arête, le point le plus proche donne une direction en biais : l'air y glisserait à
/// travers la paroi, et une plaque parallèle au vent se mettrait à porter.
fn face_the_wall(bvh: &Bvh, spec: &GridSpec, w: &mut WallCell) {
    let [i, j, k] = spec.coords(w.cell as usize);
    let center = spec.center(i, j, k).as_vec3();
    let (mut normal, mut dist, mut total) = (Vec3::ZERO, 0.0, 0.0);
    for (d, c) in DIRS.iter().enumerate() {
        if w.q[d] <= 0.0 {
            continue;
        }
        let c = Vec3::from_array(c.map(|v| v as f32));
        if let Some(hit) = bvh.raycast(center, c * spec.h as f32, 1.001) {
            let n = bvh.mesh().area_vector(hit.tri as usize).normalize_or_zero();
            let n = if n.dot(c) > 0.0 { -n } else { n };
            let weight = crate::lattice::weight(d) as f32;
            normal += weight * n;
            dist += weight * hit.t * -n.dot(c);
            total += weight;
        }
    }
    // faces opposées de part et d'autre d'une fente : garder l'estimation d'origine
    if normal.length() > 0.3 * total && total > 0.0 {
        w.normal = normal.normalize().to_array();
        w.dist = dist / total;
    }
}

/// Normales à utiliser pour le glissement. Là où l'objet est plus mince qu'une cellule (bord de fuite, voile), aucune cellule n'est
/// solide : chaque face glisserait selon sa propre pente et l'air s'échapperait des deux côtés à la fois, comme aspiré par un puits.
/// Les deux faces y partagent donc le plan moyen, et ce qui sort d'un côté rentre de l'autre.
fn flatten_thin_walls(spec: &GridSpec, flags: &[u32], walls: &[WallCell]) -> Vec<[f32; 3]> {
    let index: HashMap<u32, u32> = walls.iter().enumerate().map(|(i, w)| (w.cell, i as u32)).collect();
    let stride = [1i64, i64::from(spec.dims[0]), i64::from(spec.dims[0]) * i64::from(spec.dims[1])];
    let normal = |w: &WallCell| {
        let own = Vec3::from_array(w.normal);
        let mut other = Vec3::ZERO;
        for (q, c) in w.q.iter().zip(DIRS) {
            if *q > 0.0 {
                let across = (i64::from(w.cell) + (0..3).map(|a| stride[a] * i64::from(c[a])).sum::<i64>()) as u32;
                if flags[across as usize] & 7 == SOLID {
                    return w.normal;
                }
                other += index.get(&across).map_or(Vec3::ZERO, |&i| Vec3::from_array(walls[i as usize].normal));
            }
        }
        (own - other.normalize_or_zero()).try_normalize().unwrap_or(own).to_array()
    };
    walls.par_iter().map(normal).collect()
}

/// Met une cellule de paroi au format GPU, en y ajoutant les liens coupés par le sol.
fn gpu_wall(spec: &GridSpec, flags: &[u32], w: &WallCell, ground: bool) -> GpuWall {
    let [i, j, k] = spec.coords(w.cell as usize);
    let mut q = [0u8; 28];
    let mut ground_links = 0u32;
    for d in 0..27 {
        if w.q[d] > 0.0 {
            q[d] = (w.q[d] * 255.0).round().clamp(1.0, 255.0) as u8;
        }
        // le sol est à une demi-cellule sous le centre
        if ground && k == 0 && DIRS[d][2] < 0 && (q[d] == 0 || w.q[d] >= 0.5) {
            q[d] = 128;
            ground_links |= 1 << d;
        }
    }
    let n = Vec3::from_array(w.normal);
    let free = |r: f32| {
        let p = n * r;
        let b = p.floor();
        (0..8).all(|c| {
            let o = [c & 1, (c >> 1) & 1, c >> 2];
            let x = [i, j, k];
            let mut idx = [0u32; 3];
            for a in 0..3 {
                let v = x[a] as i32 + b[a] as i32 + o[a];
                if v < 0 || v >= spec.dims[a] as i32 {
                    return false;
                }
                idx[a] = v as u32;
            }
            flags[spec.index(idx[0], idx[1], idx[2])] & 7 != SOLID
        })
    };
    // lire la vitesse vers la 2e cellule : plus près, la loi de paroi verrait surtout l'erreur du schéma
    let reach = [2.0, 1.5].into_iter().find(|&y| y > w.dist && free(y - w.dist)).unwrap_or(0.0);
    let word = |b: usize| u32::from_le_bytes([q[4 * b], q[4 * b + 1], q[4 * b + 2], q[4 * b + 3]]);
    GpuWall {
        cell: w.cell,
        ground: ground_links,
        q: std::array::from_fn(word),
        kind: 0,
        dist: w.dist,
        reach,
        normal: w.normal,
        edge: 0,
    }
}

type Links = (Vec<[u32; 4]>, Vec<[u32; 2]>);

/// Listes de raccord entre un niveau parent et son niveau fin.
fn links(parent: &GridSpec, child: &GridSpec, ground: bool) -> Links {
    let (lo, hi) = child_box(parent, child);
    let open = ground && child.origin.z == 0.0;
    let (mut parents, mut covered) = (Vec::new(), Vec::new());
    for k in lo[2]..hi[2] {
        for j in lo[1]..hi[1] {
            for i in lo[0]..hi[0] {
                let first = [2 * (i - lo[0]), 2 * (j - lo[1]), 2 * (k - lo[2])];
                let id = parent.index(i, j, k) as u32;
                let fine = child.index(first[0], first[1], first[2]) as u32;
                match depth([i, j, k], lo, hi, open) {
                    Some(0) => {
                        let mut mask = 0;
                        for c in 0..8u32 {
                            let f = [first[0] + (c & 1), first[1] + (c >> 1 & 1), first[2] + (c >> 2)];
                            let edge = (0..3).any(|a| f[a] == child.dims[a] - 1 || (f[a] == 0 && !(open && a == 2)));
                            mask |= u32::from(edge) << c;
                        }
                        parents.push([id, fine, mask, u32::from(open && k == 0)]);
                    }
                    Some(2) => covered.push([id, fine]),
                    _ => {}
                }
            }
        }
    }
    (parents, covered)
}
