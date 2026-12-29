//! Grille cartésienne : matière réellement présente dans chaque cellule (moments), contacts entre cellules voisines.

use crate::Fill;
use crate::element::{FIRST, FULL, Moments, is_physical};
use crate::shape::{Lattice, Shape, Spans, Wall};
use aero_geom::Progress;
use glam::DVec3;
use rayon::prelude::*;
use std::array::from_fn;

pub const NONE: u32 = u32::MAX;

/// Droites par côté de cellule et par direction.
const RAYS: usize = 8;
/// Position des droites dans la cellule : Gauss à 2 points sur chaque quart (exact au degré 3, poids égaux).
const OFFSETS: [f64; RAYS] = {
    let g = 0.577_350_269_189_625_8;
    let mut o = [0.0; RAYS];
    let mut i = 0;
    while i < RAYS {
        let side = if i % 2 == 0 { -g } else { g };
        o[i] = ((i / 2) as f64 + 0.5 * (1.0 + side)) / (RAYS / 2) as f64;
        i += 1;
    }
    o
};
/// Tolérance de position, en cellules : bien au-dessus de l'arrondi des coordonnées STL (f32).
const SNAP: f64 = 1e-4;
/// Une cellule qui contient moins de matière que cela est ignorée ; ses efforts passent à la cellule active la plus proche.
const MIN_FRACTION: f64 = 1e-3;

/// Limite d'éléments actifs : 8 Ko par élément au plus fort du calcul (mesuré), soit 5,6 Go, tenable avec 16 Go de mémoire.
const MAX_CELLS: usize = 700_000;
/// Limites avant tri : cellules de la grille, et cellules de matière dont une peau creuse ne garde qu'une partie.
const MAX_GRID: usize = 100_000_000;
const MAX_TOUCHED: usize = 8_000_000;

/// Grille de cellules cubiques, une cellule vide de marge tout autour. Le nœud `(i, j, k)` est le coin inférieur de la
/// cellule de même index. L'axe le plus court varie le plus vite : les voisins restent proches en mémoire.
#[derive(Clone, Debug)]
pub struct Grid {
    pub origin: DVec3,
    pub h: f64,
    pub dims: [usize; 3],
    pub stride: [usize; 3],
    /// Axes du plus rapide au plus lent.
    order: [usize; 3],
}

impl Grid {
    pub fn new([min, max]: [DVec3; 2], resolution: u32) -> Self {
        let size = max - min;
        let h = size.max_element() / f64::from(resolution);
        let dims: [usize; 3] = from_fn(|a| (size[a] / h - SNAP).ceil().max(1.0) as usize + 2);
        let mut order = [0, 1, 2];
        order.sort_by_key(|&a| dims[a]);
        let mut stride = [1; 3];
        stride[order[1]] = dims[order[0]];
        stride[order[2]] = dims[order[0]] * dims[order[1]];
        // centrée en largeur (un objet symétrique donne un résultat symétrique), calée sur le dessous et sur le nez
        let slack = DVec3::from_array(from_fn(|a| if a == 1 { 0.5 * (size[a] / h - (dims[a] - 2) as f64) } else { 0.0 }));
        Self { origin: min + (slack - 1.0) * h, h, dims, stride, order }
    }

    pub fn len(&self) -> usize {
        self.dims.iter().product()
    }
    /// Comme `len`, sans débordement pour une résolution démesurée.
    fn volume(&self) -> usize {
        self.dims.iter().fold(1, |v: usize, &d| v.saturating_mul(d))
    }
    pub fn index(&self, c: [usize; 3]) -> usize {
        c[0] * self.stride[0] + c[1] * self.stride[1] + c[2] * self.stride[2]
    }
    pub fn coords(&self, index: usize) -> [usize; 3] {
        let mut c = [0; 3];
        let mut rest = index;
        for a in self.order {
            c[a] = rest % self.dims[a];
            rest /= self.dims[a];
        }
        c
    }
    /// Position en unités de cellule depuis l'origine de la grille.
    pub fn to_cells(&self, p: DVec3) -> DVec3 {
        (p - self.origin) / self.h
    }
    /// Rang (0 à 26) du nœud local `b` parmi les voisins du nœud local `a`, dans l'ordre des index de grille.
    pub fn neighbour_rank(&self, a: usize, b: usize) -> u32 {
        self.order.iter().rev().fold(0, |rank, &p| 3 * rank + 1 + (b >> p & 1) as u32 - (a >> p & 1) as u32)
    }
    /// Décalage d'index vers le nœud local `a` (bits x, y, z).
    pub fn corner_offset(&self, a: usize) -> usize {
        (0..3).map(|p| (a >> p & 1) * self.stride[p]).sum()
    }
}

/// Matière d'une cellule, pondérée par la raideur relative et par la masse volumique relative.
#[derive(Clone, Copy, Debug)]
pub struct CellMoments {
    pub stiffness: Moments,
    pub mass: Moments,
}

/// Types de cellule partagés : pleine, et cœur seul (remplissage partiel).
pub const FULL_CELL: u32 = 0;
pub const CORE_CELL: u32 = 1;
/// Premier type propre à une cellule.
pub const FIRST_CUT: u32 = 2;

pub struct Cells {
    pub grid: Grid,
    /// Index de grille des cellules actives, croissant.
    pub index: Vec<u32>,
    /// Entrée de `moments` pour chaque cellule active.
    pub kind: Vec<u32>,
    pub moments: Vec<CellMoments>,
    /// Bit `a` : la matière passe dans la voisine du côté +`a`.
    pub contact: Vec<u8>,
    /// Épaisseur locale approchée, en cellules (infinie loin de la surface).
    pub thickness: Vec<f32>,
    /// Cellule active pour chaque index de grille, ou `NONE`.
    lookup: Vec<u32>,
}

/// Peau et cœur, en unités de cellule.
#[derive(Clone, Copy)]
struct Shell {
    thickness: f64,
    core_stiffness: f64,
    core_density: f64,
}

#[derive(Clone, Copy, PartialEq)]
enum Zone {
    Skin,
    Core,
    /// Traversée par la frontière intérieure.
    Both,
}

impl Shell {
    fn keeps(&self, zone: Zone) -> bool {
        zone != Zone::Core || self.core_stiffness > 0.0
    }
}

struct Scan<'a> {
    grid: &'a Grid,
    /// Intervalles de matière le long de chaque axe, en unités de cellule.
    spans: [Spans; 3],
}

/// Points de contrôle de la profondeur, sur le réseau des demi-cellules, triés par clé.
struct Walls {
    keys: Vec<u64>,
    walls: Vec<Option<Wall>>,
}

impl Cells {
    #[cfg(test)]
    pub fn build(shape: &dyn Shape, fill: Fill, exponent: f64, resolution: u32, progress: &Progress) -> anyhow::Result<Self> {
        Self::reinforced(shape, &[], fill, exponent, resolution, progress)
    }

    /// `inserts` : pièces noyées dans la matière (longeron, tube), avec leur raideur et leur masse rapportées à celles de la matière
    /// principale. Elles s'ajoutent à ce qui occupe déjà la cellule et doivent faire partie de `shape`, qui dit ce qui se touche.
    pub fn reinforced(
        shape: &dyn Shape,
        inserts: &[(&dyn Shape, f64, f64)],
        fill: Fill,
        exponent: f64,
        resolution: u32,
        progress: &Progress,
    ) -> anyhow::Result<Self> {
        let grid = Grid::new(shape.bounds(), resolution);
        let too_big = |limit: usize, count: usize| {
            let advised = f64::from(resolution) * (limit as f64 / count as f64).cbrt();
            anyhow::anyhow!(
                "Résolution {resolution} trop fine pour la mémoire (environ {count} éléments, maximum {limit}) : essaie {}.",
                (0.95 * advised).floor().max(2.0)
            )
        };
        anyhow::ensure!(grid.volume() <= MAX_GRID, too_big(MAX_GRID, grid.volume()));
        let shell = match fill {
            Fill::Shell { thickness, infill } if infill < 1.0 => {
                Some(Shell { thickness: thickness / grid.h, core_stiffness: infill.powf(exponent), core_density: infill })
            }
            _ => None,
        };
        let scan = Scan::new(shape, &grid);
        progress.check()?;
        let touched = scan.touched();
        progress.check()?;
        let mut cells: Vec<(u32, u32, Option<CellMoments>, f32)> = match shell {
            None => {
                anyhow::ensure!(touched.len() <= MAX_CELLS, too_big(MAX_CELLS, touched.len()));
                touched.into_par_iter().map(|(cell, full)| scan.solid_cell(cell, full)).collect()
            }
            Some(shell) => {
                anyhow::ensure!(touched.len() <= MAX_TOUCHED, too_big(MAX_TOUCHED, touched.len()));
                let zones = scan.zones(shape, shell, &touched);
                let active = zones.iter().filter(|z| shell.keeps(**z)).count();
                anyhow::ensure!(active <= MAX_CELLS, too_big(MAX_CELLS, active));
                scan.shell_cells(shape, shell, &touched, &zones)
            }
        };
        progress.check()?;
        cells.retain(|c| c.2.is_none_or(|m| m.stiffness[0] >= MIN_FRACTION));

        let core = shell.map_or((1.0, 1.0), |s| (s.core_stiffness, s.core_density));
        let scaled = |f: f64| FULL.map(|m| m * f);
        for &(insert, stiffness, density) in inserts {
            let ([lo, hi], [low, high]) = (insert.bounds(), shape.bounds());
            anyhow::ensure!(
                (lo + grid.h).cmpge(low).all() && (hi - grid.h).cmple(high).all(),
                "Un renfort dépasse de l'objet : vérifie qu'il est dans le même repère et la même unité."
            );
            let embedded = Scan::new(insert, &grid);
            for (index, _, own, thickness) in embedded.touched().into_iter().map(|(cell, full)| embedded.solid_cell(cell, full)) {
                let own = own.unwrap_or(CellMoments { stiffness: FULL, mass: FULL });
                // le renfort prend la place de la matière principale : on retire ce qu'elle mettait dans ce volume
                let there = scan.matter(grid.coords(index as usize), Part::Whole)[0].max(1e-12);
                let swap = |base: Moments, extra: &Moments, k: f64| -> Moments {
                    let gain = k - (base[0] / there).min(1.0);
                    if gain >= 0.0 {
                        return from_fn(|i| base[i] + gain * extra[i]);
                    }
                    // renfort plus faible : alléger toute la cellule, une soustraction pourrait la rendre impossible
                    let left = (1.0 + gain * extra[0] / base[0].max(1e-12)).max(k.min(1.0));
                    base.map(|b| left * b)
                };
                let sum = |b: CellMoments| CellMoments {
                    stiffness: swap(b.stiffness, &own.stiffness, stiffness),
                    mass: swap(b.mass, &own.mass, density),
                };
                match cells.binary_search_by_key(&index, |c| c.0) {
                    Ok(i) => {
                        let shared = |k: u32| if k == FULL_CELL { (1.0, 1.0) } else { core };
                        let (s, m) = shared(cells[i].1);
                        let base = cells[i].2.unwrap_or(CellMoments { stiffness: scaled(s), mass: scaled(m) });
                        cells[i].2 = Some(sum(base));
                    }
                    Err(i) => cells.insert(
                        i,
                        (index, FIRST_CUT, Some(sum(CellMoments { stiffness: scaled(0.0), mass: scaled(0.0) })), thickness),
                    ),
                }
            }
        }
        let mut moments =
            vec![CellMoments { stiffness: FULL, mass: FULL }, CellMoments { stiffness: scaled(core.0), mass: scaled(core.1) }];
        if !inserts.is_empty() {
            cells.retain(|c| c.2.is_none_or(|m| m.stiffness[0] >= MIN_FRACTION));
            anyhow::ensure!(cells.len() <= MAX_CELLS, too_big(MAX_CELLS, cells.len()));
        }
        let mut out = Self {
            index: cells.iter().map(|c| c.0).collect(),
            kind: Vec::with_capacity(cells.len()),
            contact: Vec::new(),
            thickness: cells.iter().map(|c| c.3).collect(),
            lookup: Vec::new(),
            moments: Vec::new(),
            grid: grid.clone(),
        };
        for (_, kind, own, _) in cells {
            out.kind.push(own.map_or(kind, |m| {
                moments.push(m);
                moments.len() as u32 - 1
            }));
        }
        out.moments = moments;
        out.rebuild_lookup();
        out.contact = (0..out.len()).into_par_iter().map(|c| scan.contacts(&out, c)).collect();
        Ok(out)
    }

    pub fn len(&self) -> usize {
        self.index.len()
    }
    pub fn moments_of(&self, cell: usize) -> &CellMoments {
        &self.moments[self.kind[cell] as usize]
    }
    /// Cellule active à cet index de grille.
    pub fn at(&self, index: usize) -> Option<usize> {
        self.lookup.get(index).filter(|&&c| c != NONE).map(|&c| c as usize)
    }

    fn rebuild_lookup(&mut self) {
        self.lookup = vec![NONE; self.grid.len()];
        for (c, &i) in self.index.iter().enumerate() {
            self.lookup[i as usize] = c as u32;
        }
    }

    /// Ne garde que les cellules marquées.
    pub fn retain(&mut self, keep: &[bool]) {
        fn filter<T: Copy>(v: &mut Vec<T>, keep: &[bool]) {
            let mut k = keep.iter();
            v.retain(|_| *k.next().expect("une marque par cellule"));
        }
        filter(&mut self.index, keep);
        filter(&mut self.kind, keep);
        filter(&mut self.contact, keep);
        filter(&mut self.thickness, keep);
        self.rebuild_lookup();
    }

    /// Numéro de morceau de chaque cellule (contact par une face) et nombre de morceaux.
    pub fn pieces(&self) -> (Vec<u32>, usize) {
        let mut piece = vec![NONE; self.len()];
        let mut count = 0;
        let mut stack = Vec::new();
        for seed in 0..self.len() {
            if piece[seed] != NONE {
                continue;
            }
            piece[seed] = count;
            stack.push(seed);
            while let Some(c) = stack.pop() {
                for next in self.neighbours(c) {
                    if piece[next] == NONE {
                        piece[next] = count;
                        stack.push(next);
                    }
                }
            }
            count += 1;
        }
        (piece, count as usize)
    }

    /// Cellules voisines par une face que la matière traverse.
    pub fn neighbours(&self, cell: usize) -> impl Iterator<Item = usize> + '_ {
        let index = self.index[cell] as usize;
        (0..3).flat_map(move |a| {
            let up = (self.contact[cell] >> a & 1 == 1).then(|| self.at(index + self.grid.stride[a])).flatten();
            let down = self.at(index - self.grid.stride[a]).filter(|&d| self.contact[d] >> a & 1 == 1);
            up.into_iter().chain(down)
        })
    }
}

/// Portion de droite dans la matière, en coordonnées de cellule (0 à 1).
struct Segment {
    ray: usize,
    /// Position de la droite selon les deux axes suivants
    at: [f64; 2],
    part: [f64; 2],
}

/// Plus grand écart de longueur de matière entre deux droites voisines.
fn largest_step(segments: &[Segment]) -> f64 {
    // une direction qui ne voit rien (paroi mince entre deux droites) ne vaut rien
    if segments.is_empty() {
        return f64::INFINITY;
    }
    let mut length = [0.0; RAYS * RAYS];
    segments.iter().for_each(|s| length[s.ray] += s.part[1] - s.part[0]);
    let step = |r: usize| {
        let along = if !r.is_multiple_of(RAYS) { (length[r] - length[r - 1]).abs() } else { 0.0 };
        let across = if r >= RAYS { (length[r] - length[r - RAYS]).abs() } else { 0.0 };
        along.max(across)
    };
    (0..RAYS * RAYS).map(step).fold(0.0, f64::max)
}

/// Ajoute aux moments un segment porté par une droite de direction `axis` (intégrale exacte le long de la droite).
fn add_segment(m: &mut Moments, axis: usize, segment: &Segment) {
    let [a, b] = segment.part.map(|t| 2.0 * t - 1.0);
    let along = [(b - a) / 2.0, (b * b - a * a) / 4.0, (b * b * b - a * a * a) / 6.0];
    add_line(m, axis, segment.at, along, 1.0 / (RAYS * RAYS) as f64);
}

/// Ajoute les points du réseau `RAYS`³ portés par un segment de direction x.
fn add_points(m: &mut Moments, segment: &Segment) {
    for t in OFFSETS.into_iter().filter(|t| (segment.part[0]..segment.part[1]).contains(t)) {
        let x = 2.0 * t - 1.0;
        add_line(m, 0, segment.at, [1.0, x, x * x], 1.0 / (RAYS * RAYS * RAYS) as f64);
    }
}

fn add_line(m: &mut Moments, axis: usize, at: [f64; 2], along: [f64; 3], weight: f64) {
    let [sx, sy, sz] = [FIRST[axis], FIRST[(axis + 1) % 3], FIRST[(axis + 2) % 3]];
    let [y, z] = at.map(|t| 2.0 * t - 1.0);
    for (i, x) in along.into_iter().enumerate() {
        for (j, y) in [1.0, y, y * y].into_iter().enumerate() {
            for (k, z) in [1.0, z, z * z].into_iter().enumerate() {
                m[i * sx + j * sy + k * sz] += weight * x * y * z;
            }
        }
    }
}

/// Ce qu'on intègre dans une cellule.
#[derive(Clone, Copy)]
enum Part<'a> {
    Whole,
    Core(&'a Core),
    /// Tout sauf le cœur
    Skin(&'a Core),
}

/// Matière située à plus de `depth` sous la surface.
struct Core {
    /// Plans de paroi relevés aux 27 demi-nœuds de la cellule : profondeur à son origine, et normale.
    planes: [Option<(f64, [f64; 3])>; 27],
    depth: f64,
}

impl Core {
    /// Intervalle du cœur sur une demi-cellule d'une droite. La profondeur est la plus petite distance aux plans relevés aux
    /// 8 coins de la demi-cellule : exact pour des parois planes, y compris dans les angles et entre deux parois proches.
    fn clip(&self, axis: usize, [y, z]: [f64; 2], half: usize) -> [f64; 2] {
        let (b, c) = ((axis + 1) % 3, (axis + 2) % 3);
        let [mut low, mut high] = [0.5 * half as f64, 0.5 * (half + 1) as f64];
        for corner in 0..8 {
            let mut at = [0; 3];
            at[axis] = half + (corner & 1);
            at[b] = usize::from(y > 0.5) + (corner >> 1 & 1);
            at[c] = usize::from(z > 0.5) + (corner >> 2 & 1);
            let Some((offset, n)) = self.planes[at[0] + 3 * at[1] + 9 * at[2]] else { continue };
            let missing = self.depth - (offset + y * n[b] + z * n[c]);
            if n[axis] > 1e-12 {
                low = low.max(missing / n[axis]);
            } else if n[axis] < -1e-12 {
                high = high.min(missing / n[axis]);
            } else if missing >= 0.0 {
                high = low;
            }
        }
        [low, high]
    }
}

impl<'a> Scan<'a> {
    fn new(shape: &dyn Shape, grid: &'a Grid) -> Self {
        let positions = |a: usize| -> Vec<f64> {
            (0..grid.dims[a] * RAYS).map(|i| grid.origin[a] + grid.h * ((i / RAYS) as f64 + OFFSETS[i % RAYS])).collect()
        };
        let spans = from_fn(|axis| {
            let mut s = shape.spans(&Lattice { axis, u: positions((axis + 1) % 3), v: positions((axis + 2) % 3) });
            s.rescale(grid.origin[axis], grid.h);
            s
        });
        Self { grid, spans }
    }

    /// Cellules qui contiennent de la matière, dans l'ordre de la grille ; le booléen indique une cellule pleine.
    fn touched(&self) -> Vec<(u32, bool)> {
        const PARTIAL: u8 = 1 << 7;
        let dims = self.grid.dims;
        // par axe : nombre de droites qui traversent toute la cellule, et marque PARTIAL si une droite ne fait que l'entamer
        let cover: [Vec<u8>; 3] = from_fn(|a| {
            let (nx, ny) = (dims[a], dims[(a + 1) % 3]);
            let mut cover = vec![0u8; self.grid.len()];
            cover.par_chunks_mut(nx * ny).enumerate().for_each(|(k, layer)| {
                for v in k * RAYS..(k + 1) * RAYS {
                    for u in 0..ny * RAYS {
                        let line = &mut layer[u / RAYS * nx..][..nx];
                        for &[s0, s1] in self.spans[a].line(u, v) {
                            for i in (s0 + SNAP).floor() as usize..((s1 - SNAP).ceil() as usize).min(nx) {
                                if s0 <= i as f64 + SNAP && s1 >= (i + 1) as f64 - SNAP {
                                    line[i] += 1
                                } else {
                                    line[i] |= PARTIAL
                                }
                            }
                        }
                    }
                }
            });
            cover
        });
        let slab = self.grid.stride[self.grid.order[2]];
        (0..self.grid.len() / slab)
            .into_par_iter()
            .flat_map_iter(|s| s * slab..(s + 1) * slab)
            .filter_map(|index| {
                let c = self.grid.coords(index);
                let cover: [u8; 3] = from_fn(|a| {
                    let (b, d) = ((a + 1) % 3, (a + 2) % 3);
                    cover[a][c[a] + dims[a] * (c[b] + dims[b] * c[d])]
                });
                (cover != [0; 3]).then_some((index as u32, cover == [(RAYS * RAYS) as u8; 3]))
            })
            .collect()
    }

    /// Droites de direction `axis` qui traversent une cellule : position dans la cellule et intervalles de matière.
    fn rays(&self, cell: [usize; 3], axis: usize) -> impl Iterator<Item = ([f64; 2], &[[f64; 2]])> + '_ {
        let [b, c] = [cell[(axis + 1) % 3], cell[(axis + 2) % 3]].map(|i| i * RAYS);
        (0..RAYS * RAYS).map(move |r| {
            let (i, j) = (r % RAYS, r / RAYS);
            ([OFFSETS[i], OFFSETS[j]], self.spans[axis].line(b + i, c + j))
        })
    }

    /// Épaisseur locale : longueur moyenne des intervalles de matière qui passent par la cellule, dans la direction la plus
    /// courte.
    fn thickness(&self, cell: [usize; 3]) -> f32 {
        let along = |axis: usize| {
            let x = cell[axis] as f64;
            let (mut total, mut weighted) = (0.0, 0.0);
            for &[s0, s1] in self.rays(cell, axis).flat_map(|(_, spans)| spans) {
                let part = (s1.min(x + 1.0) - s0.max(x)).max(0.0);
                total += part;
                weighted += part * (s1 - s0);
            }
            if total > 0.0 { weighted / total } else { f64::INFINITY }
        };
        (0..3).map(along).fold(f64::INFINITY, f64::min) as f32
    }

    /// Moments de la matière d'une cellule, ou d'une partie de cette matière.
    ///
    /// Une paroi lisse est intégrée par les droites les plus proches de sa normale. Quand la longueur de matière saute d'une
    /// droite à l'autre (arête, trou étroit), aucune direction seule ne suffit : partant du réseau de points
    /// (`RAYS`³), on ajoute la correction exacte qu'apporte chaque direction. L'erreur restante est du second ordre.
    fn matter(&self, cell: [usize; 3], part: Part) -> Moments {
        /// Saut de longueur, en cellules, qu'une paroi vue de face (pente inférieure à 1,5) ne produit pas.
        const JUMP: f64 = 0.25;
        /// Écart de volume entre directions, en cellules, qui trahit une arête passée entre deux droites.
        const GAP: f64 = 0.025;
        let rays: [Vec<Segment>; 3] = from_fn(|axis| self.segments(cell, axis, part));
        let steps = rays.each_ref().map(|r| largest_step(r));
        let best = (0..3).min_by(|&a, &b| steps[a].total_cmp(&steps[b])).unwrap_or(0);
        let mut single = [0.0; 27];
        rays[best].iter().for_each(|s| add_segment(&mut single, best, s));
        let volume = rays.each_ref().map(|r| r.iter().map(|s| s.part[1] - s.part[0]).sum::<f64>() / (RAYS * RAYS) as f64);
        let gap = volume.iter().fold(0.0, |g: f64, v| g.max((v - volume[best]).abs()));
        // une peau occupe peu de place : ce qui manque se juge par rapport à elle
        let allowed = if matches!(part, Part::Skin(_)) { GAP.min(0.1 * volume[best]) } else { GAP };
        if steps[best] < JUMP && gap < allowed {
            return single;
        }
        let mut points = [0.0; 27];
        rays[0].iter().for_each(|s| add_points(&mut points, s));
        let distance = |a: &Moments, b: &Moments| a.iter().zip(b).map(|(a, b)| (a - b).powi(2)).sum::<f64>().sqrt();
        let mut corrections: Vec<Moments> = Vec::with_capacity(3);
        for (axis, segments) in rays.iter().enumerate() {
            let mut own = points.map(|p| -p);
            segments.iter().for_each(|s| add_segment(&mut own, axis, s));
            // une paroi oblique est corrigée à l'identique par deux directions : ne la compter qu'une fois
            let size = distance(&own, &[0.0; 27]);
            if corrections.iter().all(|c| distance(c, &own) > 0.25 * size) {
                corrections.push(own);
            }
        }
        let blend = from_fn(|i| points[i] + corrections.iter().map(|c| c[i]).sum::<f64>());
        // une cellule presque vide peut donner des moments impossibles : garder alors la direction seule
        if is_physical(&blend) { blend } else { single }
    }

    /// Segments de matière dans une cellule le long des droites de direction `axis`.
    fn segments(&self, cell: [usize; 3], axis: usize, part: Part) -> Vec<Segment> {
        let x = cell[axis] as f64;
        let mut out = Vec::with_capacity(RAYS * RAYS);
        for (ray, (at, spans)) in self.rays(cell, axis).enumerate() {
            let mut push = |low: f64, high: f64| {
                for &[s0, s1] in spans {
                    let part = [low.max(s0 - x), high.min(s1 - x)];
                    if part[1] > part[0] {
                        out.push(Segment { ray, at, part });
                    }
                }
            };
            match part {
                Part::Whole => push(0.0, 1.0),
                Part::Core(core) => (0..2).map(|half| core.clip(axis, at, half)).for_each(|[low, high]| push(low, high)),
                Part::Skin(core) => (0..2).for_each(|half| {
                    let (start, end) = (0.5 * half as f64, 0.5 * (half + 1) as f64);
                    match core.clip(axis, at, half) {
                        [low, high] if low < high => {
                            push(start, low);
                            push(high, end)
                        }
                        _ => push(start, end),
                    }
                }),
            }
        }
        out
    }

    fn solid_cell(&self, index: u32, full: bool) -> (u32, u32, Option<CellMoments>, f32) {
        if full {
            return (index, FULL_CELL, None, f32::INFINITY);
        }
        let cell = self.grid.coords(index as usize);
        let m = self.matter(cell, Part::Whole);
        (index, FIRST_CUT, Some(CellMoments { stiffness: m, mass: m }), self.thickness(cell))
    }

    /// Place de chaque cellule par rapport à la frontière intérieure de la peau.
    fn zones(&self, shape: &dyn Shape, shell: Shell, touched: &[(u32, bool)]) -> Vec<Zone> {
        const HALF_DIAGONAL: f64 = 0.866_025_403_784_438_6;
        let h = self.grid.h;
        let zone = |&(index, _): &(u32, bool)| {
            let center = DVec3::from_array(self.grid.coords(index as usize).map(|c| c as f64 + 0.5));
            let Some(wall) = shape.wall(self.grid.origin + center * h, (shell.thickness + 1.0) * h) else { return Zone::Core };
            let depth = wall.depth(self.grid.origin + center * h) / h;
            if depth + HALF_DIAGONAL <= shell.thickness {
                Zone::Skin
            } else if depth - HALF_DIAGONAL >= shell.thickness {
                Zone::Core
            } else {
                Zone::Both
            }
        };
        touched.par_iter().map(zone).collect()
    }

    /// Peau d'épaisseur constante et cœur : la frontière intérieure vient des plans de paroi relevés aux demi-cellules.
    fn shell_cells(
        &self,
        shape: &dyn Shape,
        shell: Shell,
        touched: &[(u32, bool)],
        zones: &[Zone],
    ) -> Vec<(u32, u32, Option<CellMoments>, f32)> {
        let mixed = touched.par_iter().zip(zones).filter(|(_, z)| **z == Zone::Both).map(|(t, _)| t.0);
        let walls = Walls::sample(shape, self.grid, mixed, (shell.thickness + 2.0) * self.grid.h);
        touched
            .par_iter()
            .zip(zones)
            .filter(|(_, z)| shell.keeps(**z))
            .map(|(&(index, full), zone)| {
                let cell = self.grid.coords(index as usize);
                let thickness = if full { f32::INFINITY } else { self.thickness(cell) };
                let shared = |kind| (index, kind, None, thickness);
                match zone {
                    Zone::Core => shared(CORE_CELL),
                    Zone::Skin if full => shared(FULL_CELL),
                    Zone::Skin => {
                        let m = self.matter(cell, Part::Whole);
                        (index, FIRST_CUT, Some(CellMoments { stiffness: m, mass: m }), thickness)
                    }
                    Zone::Both => {
                        // peau et cœur intégrés séparément : chacun est une matière réelle, leur somme aussi. Par différence, une
                        // peau très mince devant la cellule pourrait sortir négative et empêcher le calcul d'aboutir.
                        let core = Core { planes: walls.around(self.grid, cell), depth: shell.thickness };
                        let (skin, core) = (self.matter(cell, Part::Skin(&core)), self.matter(cell, Part::Core(&core)));
                        let mix = |c: f64| from_fn(|i| skin[i] + c * core[i]);
                        let own = CellMoments { stiffness: mix(shell.core_stiffness), mass: mix(shell.core_density) };
                        (index, FIRST_CUT, Some(own), thickness)
                    }
                }
            })
            .collect()
    }

    /// La matière traverse-t-elle les faces +x, +y, +z de la cellule vers une voisine active ?
    fn contacts(&self, cells: &Cells, cell: usize) -> u8 {
        let index = cells.index[cell] as usize;
        let at = self.grid.coords(index);
        (0..3)
            .filter(|&a| {
                cells.at(index + self.grid.stride[a]).is_some_and(|next| {
                    let shared = |c: usize| cells.kind[c] < FIRST_CUT;
                    (shared(cell) && shared(next)) || self.crosses_face(at, a)
                })
            })
            .fold(0, |bits, a| bits | 1 << a)
    }

    fn crosses_face(&self, cell: [usize; 3], axis: usize) -> bool {
        let face = (cell[axis] + 1) as f64;
        if self.rays(cell, axis).any(|(_, spans)| spans.iter().any(|s| s[0] < face - SNAP && s[1] > face + SNAP)) {
            return true;
        }
        // paroi mince parallèle à l'axe, qui passe entre deux droites : comparer les droites voisines de part et d'autre
        [(axis + 1) % 3, (axis + 2) % 3].into_iter().any(|along| {
            let third = 3 - axis - along;
            let x = cell[along] as f64;
            let line = |position: usize, t: usize| {
                let third = cell[third] * RAYS + t;
                let (u, v) = if (along + 1) % 3 == axis { (position, third) } else { (third, position) };
                self.spans[along].line(u, v).iter().map(|s| [s[0].max(x), s[1].min(x + 1.0)]).filter(|s| s[1] > s[0])
            };
            let border = (cell[axis] + 1) * RAYS;
            (0..RAYS).any(|t| line(border - 1, t).any(|a| line(border, t).any(|b| a[1].min(b[1]) - a[0].max(b[0]) > SNAP)))
        })
    }
}

impl Walls {
    fn key(grid: &Grid, node: [usize; 3]) -> u64 {
        node[0] as u64 + (2 * grid.dims[0] + 1) as u64 * (node[1] as u64 + (2 * grid.dims[1] + 1) as u64 * node[2] as u64)
    }

    fn nodes(cell: [usize; 3]) -> impl Iterator<Item = [usize; 3]> {
        (0..27).map(move |i| [2 * cell[0] + i % 3, 2 * cell[1] + i / 3 % 3, 2 * cell[2] + i / 9])
    }

    fn sample(shape: &dyn Shape, grid: &Grid, cells: impl ParallelIterator<Item = u32>, reach: f64) -> Self {
        let mut nodes: Vec<(u64, [usize; 3])> =
            cells.flat_map_iter(|c| Self::nodes(grid.coords(c as usize)).map(|n| (Self::key(grid, n), n))).collect();
        nodes.par_sort_unstable();
        nodes.dedup();
        let at = |n: [usize; 3]| grid.origin + DVec3::from_array(n.map(|i| 0.5 * i as f64)) * grid.h;
        Self {
            walls: nodes.par_iter().map(|&(_, n)| shape.wall(at(n), reach)).collect(),
            keys: nodes.into_iter().map(|n| n.0).collect(),
        }
    }

    /// Plans relevés aux 27 demi-nœuds d'une cellule, en unités de cellule.
    fn around(&self, grid: &Grid, cell: [usize; 3]) -> [Option<(f64, [f64; 3])>; 27] {
        let corner = grid.origin + DVec3::from_array(cell.map(|c| c as f64)) * grid.h;
        let mut nodes = Self::nodes(cell);
        from_fn(|_| {
            let node = nodes.next()?;
            let wall = self.keys.binary_search(&Self::key(grid, node)).ok().and_then(|i| self.walls[i])?;
            Some((wall.depth(corner) / grid.h, wall.inward.to_array()))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use aero_geom::{Bvh, samples::Sample};
    use std::sync::Arc;

    /// Plus petit pivot des produits de fonctions de déformation, rapporté à la quantité de matière : négatif, la cellule
    /// rendrait de l'énergie quand on la déforme, et le calcul ne pourrait pas aboutir.
    fn lowest(m: &Moments) -> f64 {
        const SPAN: [usize; 7] = [0, 1, 3, 9, 4, 12, 10];
        let mut a: [[f64; 7]; 7] = from_fn(|i| from_fn(|j| m[SPAN[i] + SPAN[j]] / m[0]));
        // Jacobi : valeurs propres d'une petite matrice symétrique
        for _ in 0..40 {
            for p in 0..7 {
                for q in p + 1..7 {
                    let angle = 0.5 * (2.0 * a[p][q]).atan2(a[p][p] - a[q][q]);
                    let (s, c) = angle.sin_cos();
                    for k in 0..7 {
                        (a[p][k], a[q][k]) = (c * a[p][k] + s * a[q][k], c * a[q][k] - s * a[p][k]);
                    }
                    for row in &mut a {
                        (row[p], row[q]) = (c * row[p] + s * row[q], c * row[q] - s * row[p]);
                    }
                }
            }
        }
        (0..7).map(|i| a[i][i]).fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn a_very_thin_skin_never_gives_a_negative_stiffness() {
        let mesh = Sample::Airplane.build();
        let size = f64::from(mesh.aabb().size().max_element());
        let bvh = Bvh::build(Arc::new(mesh));
        for (skin, infill, resolution) in [(4e-4, 0.03, 90), (4e-4, 0.03, 150), (1e-3, 0.0, 120), (3e-3, 0.2, 120)] {
            let fill = Fill::Shell { thickness: skin * size, infill };
            let cells = Cells::build(&bvh, fill, 2.0, resolution, &Progress::new()).unwrap();
            for (name, pick) in [("raideur", (|m| m.stiffness) as fn(&CellMoments) -> Moments), ("masse", |m| m.mass)] {
                let worst =
                    cells.moments.iter().map(pick).filter(|m| m[0] > 0.0).map(|m| lowest(&m)).fold(f64::INFINITY, f64::min);
                assert!(worst > -1e-9, "peau {skin}, résolution {resolution}, {name} : {worst:.1e}");
            }
        }
    }
}
