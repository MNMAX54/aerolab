//! Grille cartésienne et voxelisation « à liens coupés » pour le solveur d'écoulement.

use crate::topology::{Edges, Forest, is_open_shell};
use crate::{Bvh, Progress};
use anyhow::{Result, bail};
use glam::{DVec3, Vec3};
use rayon::prelude::*;

/// Grille cubique. `origin` est le **coin** de la cellule (0,0,0) ; x varie le plus vite dans l'index linéaire.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridSpec {
    pub origin: DVec3,
    pub h: f64,
    pub dims: [u32; 3],
}

impl GridSpec {
    pub fn count(&self) -> usize {
        self.dims.iter().map(|&d| d as usize).product()
    }
    pub fn index(&self, i: u32, j: u32, k: u32) -> usize {
        i as usize + self.dims[0] as usize * (j as usize + self.dims[1] as usize * k as usize)
    }
    pub fn coords(&self, index: usize) -> [u32; 3] {
        let (nx, ny) = (self.dims[0] as usize, self.dims[1] as usize);
        [(index % nx) as u32, ((index / nx) % ny) as u32, (index / (nx * ny)) as u32]
    }
    pub fn center(&self, i: u32, j: u32, k: u32) -> DVec3 {
        self.origin + DVec3::new(f64::from(i) + 0.5, f64::from(j) + 0.5, f64::from(k) + 0.5) * self.h
    }
    pub fn max_corner(&self) -> DVec3 {
        self.origin + DVec3::new(f64::from(self.dims[0]), f64::from(self.dims[1]), f64::from(self.dims[2])) * self.h
    }
}

/// Les 27 directions du réseau D3Q27 : `i = (cx+1) + 3*(cy+1) + 9*(cz+1)` ; l'opposé de `i` est `26 - i`, le repos est 13.
pub const DIRS: [[i32; 3]; 27] = {
    let mut d = [[0; 3]; 27];
    let mut i = 0;
    while i < 27 {
        d[i] = [(i % 3) as i32 - 1, ((i / 3) % 3) as i32 - 1, (i / 9) as i32 - 1];
        i += 1;
    }
    d
};

/// Cellule fluide dont au moins un lien vers une voisine traverse la surface.
#[derive(Clone, Copy, Debug)]
pub struct WallCell {
    /// Index linéaire dans la grille.
    pub cell: u32,
    /// Pour chaque direction `i` : fraction `0 < q <= 1` du lien `centre -> centre + c_i*h` où il touche la surface, ou `-1.0` si le lien est libre.
    pub q: [f32; 27],
    /// Normale unitaire au point de surface le plus proche, orientée vers le fluide (vers la cellule).
    pub normal: [f32; 3],
    /// Distance du centre à la surface, en nombre de cellules.
    pub dist: f32,
}

pub struct CfdVoxels {
    pub spec: GridSpec,
    /// 0 = fluide, 1 = solide (matière ou cavité fermée sans écoulement).
    pub solid: Vec<u8>,
    pub walls: Vec<WallCell>,
}

/// Indice de la direction nulle ; les 13 suivantes sont les opposées des 13 premières.
const REST: usize = 13;
const HALF: usize = 13;
/// Côté des blocs de cellules écartés d'un seul test quand la surface est loin.
const BLOCK: u32 = 8;
/// Cellules ajoutées autour de l'objet : au-delà, aucun lien ne peut toucher la surface.
const MARGIN: f64 = 2.0;
/// Les liens sont prolongés d'autant (en longueur de lien) pour qu'une surface qui passe par un centre soit toujours vue.
const OVERLAP: f32 = 1e-4;
const MIN_Q: f32 = 1e-3;
const NONE: u32 = u32::MAX;

/// Voxelise l'objet pour l'écoulement. Les parois plus fines qu'une cellule restent étanches (liens coupés).
///
/// Un maillage fermé est rempli par inondation : tout ce que l'air venu de l'extérieur n'atteint pas est solide. Un solide
/// troué est rempli par nombre d'enroulement, une coque ouverte (voile, coupe) ne l'est pas.
pub fn voxelize_cfd(bvh: &Bvh, spec: &GridSpec, progress: &Progress) -> Result<CfdVoxels> {
    if !(spec.h.is_finite() && spec.h > 0.0 && spec.origin.is_finite()) || spec.count() == 0 {
        bail!("grille de calcul invalide : choisissez une résolution et un domaine non nuls");
    }
    if spec.count() >= NONE as usize {
        bail!("grille de calcul trop grande ({} cellules) : réduisez la résolution ou le domaine", spec.count());
    }
    progress.check()?;
    let mut voxels = CfdVoxels { spec: *spec, solid: vec![0; spec.count()], walls: Vec::new() };
    let Some(region) = Region::around(bvh, spec) else { return Ok(voxels) };
    let band = Band::new(bvh, &region, progress)?;
    let edges = Edges::new(&bvh.mesh().triangles);
    let holed = edges.has_boundary() && !is_open_shell(bvh.mesh(), &edges);
    progress.check()?;
    let matter = if holed { fill_by_winding(bvh, &region, progress)? } else { vec![false; region.count()] };
    let solid = seal(bvh, &region, &band, matter);
    progress.check()?;
    for (row, cells) in solid.chunks_exact(region.dims[0] as usize).enumerate() {
        let first = region.grid_index(row * region.dims[0] as usize);
        cells.iter().zip(&mut voxels.solid[first..]).for_each(|(&s, out)| *out = u8::from(s));
    }
    voxels.walls = (0..region.count())
        .into_par_iter()
        .with_min_len(4096)
        .filter(|&c| !solid[c] && (holed || band.slot[c] != NONE))
        .filter_map(|c| wall(bvh, &region, &band, &solid, c))
        .collect();
    progress.check()?;
    Ok(voxels)
}

/// Partie de la grille qui entoure l'objet.
struct Region {
    spec: GridSpec,
    first: [u32; 3],
    dims: [u32; 3],
}

impl Region {
    /// `None` si l'objet est vide ou hors de la grille.
    fn around(bvh: &Bvh, spec: &GridSpec) -> Option<Self> {
        let body = bvh.mesh().aabb();
        if body.is_empty() {
            return None;
        }
        let lo = ((body.min.as_dvec3() - spec.origin) / spec.h - MARGIN).floor();
        let hi = ((body.max.as_dvec3() - spec.origin) / spec.h + MARGIN).ceil();
        let clip = |x: f64, a: usize| x.clamp(0.0, f64::from(spec.dims[a])) as u32;
        let first = [0, 1, 2].map(|a| clip(lo[a], a));
        let dims = [0, 1, 2].map(|a| clip(hi[a], a) - first[a]);
        (!dims.contains(&0)).then_some(Self { spec: *spec, first, dims })
    }
    fn count(&self) -> usize {
        self.dims.iter().map(|&d| d as usize).product()
    }
    fn index(&self, [i, j, k]: [u32; 3]) -> usize {
        i as usize + self.dims[0] as usize * (j as usize + self.dims[1] as usize * k as usize)
    }
    fn coords(&self, c: usize) -> [u32; 3] {
        let (nx, ny) = (self.dims[0] as usize, self.dims[1] as usize);
        [(c % nx) as u32, (c / nx % ny) as u32, (c / (nx * ny)) as u32]
    }
    fn grid_index(&self, c: usize) -> usize {
        let [i, j, k] = self.coords(c);
        self.spec.index(i + self.first[0], j + self.first[1], k + self.first[2])
    }
    fn center(&self, [i, j, k]: [u32; 3]) -> Vec3 {
        self.spec.center(i + self.first[0], j + self.first[1], k + self.first[2]).as_vec3()
    }
    /// Voisine dans la direction `dir`. `None` hors de la région : le lien sort de la grille ou ne peut pas être coupé.
    fn neighbour(&self, at: [u32; 3], dir: usize) -> Option<usize> {
        let mut to = [0; 3];
        for a in 0..3 {
            to[a] = at[a].checked_add_signed(DIRS[dir][a]).filter(|&x| x < self.dims[a])?;
        }
        Some(self.index(to))
    }
    /// Vrai sur une face de la région qui n'est pas aussi le bord de la grille : on y est forcément dehors.
    fn is_outside(&self, at: [u32; 3]) -> bool {
        (0..3).any(|a| {
            (at[a] == 0 && self.first[a] > 0) || (at[a] + 1 == self.dims[a] && self.first[a] + self.dims[a] < self.spec.dims[a])
        })
    }
    fn is_border(&self, at: [u32; 3]) -> bool {
        (0..3).any(|a| at[a] == 0 || at[a] + 1 == self.dims[a])
    }
}

/// Cellule assez proche de la surface pour qu'un de ses liens la traverse.
struct Near {
    cell: u32,
    point: Vec3,
    tri: u32,
    /// Premier et dernier impact le long de chacune des 13 directions positives (`REST + 1 + n`).
    /// Un seul lancer sert aux deux sens du lien, qui sont donc toujours d'accord.
    hits: [Option<[f32; 2]>; HALF],
}

/// Toutes les cellules proches de la surface.
struct Band {
    near: Vec<Near>,
    /// Rang dans `near` de chaque cellule de la région, ou `NONE`.
    slot: Vec<u32>,
}

impl Band {
    fn new(bvh: &Bvh, region: &Region, progress: &Progress) -> Result<Self> {
        let h = region.spec.h as f32;
        let reach = 3.0_f32.sqrt() * h * (1.0 + 2.0 * OVERLAP) + 1e-6 * bvh.mesh().aabb().diagonal();
        let blocks = region.dims.map(|d| d.div_ceil(BLOCK));
        let count = blocks.iter().map(|&b| b as usize).product::<usize>();
        let scan = |b: usize| {
            progress.check()?;
            let (nx, ny) = (blocks[0] as usize, blocks[1] as usize);
            let lo = [b % nx, b / nx % ny, b / (nx * ny)].map(|x| x as u32 * BLOCK);
            let hi = [0, 1, 2].map(|a| (lo[a] + BLOCK).min(region.dims[a]) - 1);
            let (from, to) = (region.center(lo), region.center(hi));
            let mut found = Vec::new();
            if bvh.closest_point(from.midpoint(to), from.distance(to) * 0.5 + reach).is_none() {
                return anyhow::Ok(found);
            }
            for k in lo[2]..=hi[2] {
                for j in lo[1]..=hi[1] {
                    for i in lo[0]..=hi[0] {
                        found.extend(Near::new(bvh, region, [i, j, k], h, reach));
                    }
                }
            }
            Ok(found)
        };
        let groups: Vec<Vec<Near>> = (0..count).into_par_iter().map(scan).collect::<Result<_>>()?;
        let near: Vec<Near> = groups.into_iter().flatten().collect();
        let mut slot = vec![NONE; region.count()];
        for (i, n) in near.iter().enumerate() {
            slot[n.cell as usize] = i as u32;
        }
        Ok(Self { near, slot })
    }

    fn get(&self, cell: usize) -> Option<&Near> {
        self.near.get(self.slot[cell] as usize)
    }

    /// Fraction du lien `cell -> to` (direction `dir`) où se trouve la première surface.
    fn cut(&self, cell: usize, to: usize, dir: usize) -> Option<f32> {
        if dir > REST {
            self.get(cell)?.hits[dir - REST - 1].map(|[first, _]| first)
        } else {
            self.get(to)?.hits[REST - 1 - dir].map(|[_, last]| 1.0 - last)
        }
    }
}

impl Near {
    fn new(bvh: &Bvh, region: &Region, at: [u32; 3], h: f32, reach: f32) -> Option<Self> {
        let center = region.center(at);
        let closest = bvh.closest_point(center, reach)?;
        let mut hits = [None; HALF];
        for (n, hit) in hits.iter_mut().enumerate() {
            let dir = REST + 1 + n;
            let link = Vec3::from_array(DIRS[dir].map(|c| c as f32)) * h;
            if closest.dist > link.length() * (1.0 + 2.0 * OVERLAP) || region.neighbour(at, dir).is_none() {
                continue;
            }
            let stretch = 1.0 + 2.0 * OVERLAP;
            bvh.trace(center - link * OVERLAP, link * stretch, 1.0, |found, _| {
                let t = (found.t * stretch - OVERLAP).clamp(0.0, 1.0);
                let [first, last] = hit.unwrap_or([t, t]);
                *hit = Some([first.min(t), last.max(t)]);
                1.0
            });
        }
        Some(Self { cell: region.index(at) as u32, point: closest.point, tri: closest.tri, hits })
    }
}

/// Cellules dont le centre est dans la matière d'après le nombre d'enroulement, qui tolère les trous.
fn fill_by_winding(bvh: &Bvh, region: &Region, progress: &Progress) -> Result<Vec<bool>> {
    let body = bvh.mesh().aabb();
    (0..region.count())
        .into_par_iter()
        .with_min_len(256)
        .map(|c| {
            if c % 1024 == 0 {
                progress.check()?;
            }
            let p = region.center(region.coords(c));
            Ok(body.contains(p) && bvh.is_inside(p))
        })
        .collect()
}

/// Complète `matter` par tout ce que l'air extérieur ne peut pas atteindre en suivant des liens libres.
///
/// On suit les 26 directions, comme le solveur : une cellule reliée à l'extérieur par une seule diagonale reçoit vraiment de
/// l'air. Une surface fermée coupe tous les liens qui la traversent, diagonales comprises, donc rien ne fuit.
fn seal(bvh: &Bvh, region: &Region, band: &Band, matter: Vec<bool>) -> Vec<bool> {
    let nx = region.dims[0] as usize;
    // une suite de cellules éloignées de la surface, le long de x, forme un seul élément
    let mut run = vec![0_u32; region.count()];
    let mut heads: Vec<u32> = Vec::new();
    let plain = |c: usize| band.slot[c] == NONE && !matter[c];
    for (c, run) in run.iter_mut().enumerate() {
        if c % nx == 0 || !plain(c) || !plain(c - 1) {
            heads.push(c as u32);
        }
        *run = heads.len() as u32 - 1;
    }
    let mut forest = Forest::new(heads.len());
    let above = [nx, nx * region.dims[1] as usize];
    for c in 0..region.count() {
        let at = region.coords(c);
        if plain(c) {
            // entre cellules éloignées, les voisines de face suffisent : une diagonale passe toujours par l'une d'elles,
            // ou par une cellule proche traitée ci-dessous
            for a in 0..2 {
                let n = c + above[a];
                if at[a + 1] + 1 < region.dims[a + 1] && plain(n) {
                    let known = at[0] > 0 && run[c - 1] == run[c] && run[n - 1] == run[n];
                    if !known {
                        forest.union(run[c], run[n]);
                    }
                }
            }
        } else if !matter[c] {
            for dir in (0..27).filter(|&d| d != REST) {
                let Some(n) = region.neighbour(at, dir) else { continue };
                if !matter[n] && band.cut(c, n, dir).is_none() {
                    forest.union(run[c], run[n]);
                }
            }
        }
    }
    let (label, count) = forest.labels();
    let zone = |c: usize| label[run[c] as usize] as usize;
    let mut open = vec![false; count];
    let mut doubtful: Vec<Vec<usize>> = vec![Vec::new(); count];
    for c in (0..region.count()).filter(|&c| !matter[c]) {
        let at = region.coords(c);
        if region.is_outside(at) {
            open[zone(c)] = true;
        } else if region.is_border(at) {
            doubtful[zone(c)].push(c);
        }
    }
    for (z, cells) in doubtful.iter().enumerate() {
        if open[z] || cells.is_empty() {
            continue;
        }
        // l'objet dépasse de la grille : la zone est de la matière si la majorité de ses cellules, prises loin de la surface
        // quand il y en a, est à l'intérieur
        let calm: Vec<usize> = cells.iter().copied().filter(|&c| plain(c)).collect();
        let pool = if calm.is_empty() { cells } else { &calm };
        let votes: Vec<bool> = pool
            .iter()
            .step_by(pool.len().div_ceil(15))
            .map(|&c| bvh.winding_number(region.center(region.coords(c))).abs() > 0.5)
            .collect();
        open[z] = 2 * votes.iter().filter(|&&inside| inside).count() < votes.len();
    }
    (0..region.count()).into_par_iter().with_min_len(4096).map(|c| matter[c] || !open[zone(c)]).collect()
}

/// Bilan des liens d'une cellule fluide ; `None` si tous sont libres.
fn wall(bvh: &Bvh, region: &Region, band: &Band, solid: &[bool], cell: usize) -> Option<WallCell> {
    let at = region.coords(cell);
    let mut q = [-1.0; 27];
    for dir in (0..27).filter(|&d| d != REST) {
        let Some(to) = region.neighbour(at, dir) else { continue };
        let hit = band.cut(cell, to, dir).or(solid[to].then_some(0.5));
        q[dir] = hit.map_or(-1.0, |t| t.clamp(MIN_Q, 1.0));
    }
    if q.iter().all(|&q| q < 0.0) {
        return None;
    }
    let center = region.center(at);
    let (point, tri) = match band.get(cell) {
        Some(n) => (n.point, n.tri),
        None => bvh.closest_point(center, f32::INFINITY).map(|c| (c.point, c.tri))?,
    };
    let h = region.spec.h as f32;
    let away = center - point;
    let dist = away.length() / h;
    let face = bvh.mesh().area_vector(tri as usize).normalize_or(Vec3::Z);
    let normal = if dist > MIN_Q { away / (dist * h) } else { face };
    Some(WallCell { cell: region.grid_index(cell) as u32, q, normal: normal.to_array(), dist })
}
