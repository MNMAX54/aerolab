//! Hiérarchie de volumes englobants : lancer de rayon, point le plus proche, nombre d'enroulement.

use crate::{Aabb, TriMesh};
use glam::{Vec3, Vec4};
use rayon::prelude::*;
use std::f32::consts::PI;
use std::ops::Range;
use std::sync::Arc;

#[derive(Clone, Copy, Debug)]
pub struct RayHit {
    pub t: f32,
    pub tri: u32,
    /// Coordonnées barycentriques des sommets 1 et 2.
    pub u: f32,
    pub v: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct Closest {
    pub point: Vec3,
    pub tri: u32,
    pub dist: f32,
}

/// Arbre à quatre branches sur les triangles d'un maillage. Requêtes sans allocation, utilisables depuis plusieurs fils.
pub struct Bvh {
    mesh: Arc<TriMesh>,
    nodes: Vec<Node>,
    dipoles: Vec<Dipoles>,
    /// Sommets des triangles, rangés dans l'ordre des feuilles, et leur numéro dans le maillage.
    corners: Vec<[Vec3; 3]>,
    ids: Vec<u32>,
    /// Plus grande coordonnée absolue du maillage.
    extent: f32,
}

/// Quatre boîtes rangées composante par composante, pour être testées ensemble.
#[repr(C, align(64))]
struct Node {
    lo: [Vec4; 3],
    hi: [Vec4; 3],
    child: [Child; 4],
}

/// Nuées de triangles des quatre enfants vues de loin (Barill et al. 2018, « Fast Winding Numbers for Soups and Clouds »).
struct Dipoles {
    center: [Vec4; 3],
    /// Somme des vecteurs d'aire, divisée par 4π.
    moment: [Vec4; 3],
    /// Carré de la distance au-delà de laquelle le dipôle remplace les triangles.
    reach2: Vec4,
}

/// Indice d'un nœud, ou `LEAF | nombre << COUNT_SHIFT | premier triangle`. Une place vide est une feuille sans triangle.
#[derive(Clone, Copy)]
struct Child(u32);

const LEAF: u32 = 1 << 31;
const COUNT_SHIFT: u32 = 28;
const MAX_LEAF: usize = 4;
/// Profondeur à partir de laquelle on coupe à la médiane : l'arbre ne dépasse alors jamais `SAH_DEPTH + 28` étages.
const SAH_DEPTH: u32 = 32;
/// Trois frères en attente par étage, plus le nœud courant.
const STACK: usize = 3 * (SAH_DEPTH as usize + 28) + 4;
const BINS: usize = 16;
/// Taille à partir de laquelle un sous-arbre est construit par un autre fil.
const PARALLEL: usize = 2048;
/// Un groupe de rayon r est remplacé par son dipôle au-delà de BETA * r.
const BETA: f32 = 2.2;

impl Child {
    const EMPTY: Self = Self(LEAF);

    fn leaf(first: usize, count: usize) -> Self {
        Self(LEAF | (count as u32) << COUNT_SHIFT | first as u32)
    }
    fn triangles(self) -> Option<Range<usize>> {
        let first = (self.0 & ((1 << COUNT_SHIFT) - 1)) as usize;
        let count = (self.0 & !LEAF) >> COUNT_SHIFT;
        (self.0 & LEAF != 0).then(|| first..first + count as usize)
    }
}

impl Bvh {
    pub fn build(mesh: Arc<TriMesh>) -> Self {
        assert!(mesh.triangles.len() < 1 << COUNT_SHIFT, "maillage trop grand pour l'arbre de recherche");
        let mut refs: Vec<Ref> = (0..mesh.triangles.len()).into_par_iter().map(|i| Ref::new(&mesh, i)).collect();
        let tree = Tree::build(&mut refs, &mesh, 0, 0);
        let corners = refs.par_iter().map(|r| mesh.triangle(r.tri as usize)).collect();
        let ids = refs.iter().map(|r| r.tri).collect();
        let extent = if refs.is_empty() { 0.0 } else { tree.bounds.min.abs().max(tree.bounds.max.abs()).max_element() };
        let mut bvh = Self { mesh, nodes: Vec::new(), dipoles: Vec::new(), corners, ids, extent };
        bvh.flatten(tree.into_four());
        bvh
    }

    pub fn mesh(&self) -> &Arc<TriMesh> {
        &self.mesh
    }

    /// Premier impact pour `0 < t <= t_max` (`dir` n'a pas besoin d'être unitaire ; `t` est exprimé en multiples de `dir`).
    pub fn raycast(&self, origin: Vec3, dir: Vec3, t_max: f32) -> Option<RayHit> {
        let mut nearest = None;
        self.trace(origin, dir, t_max, |hit, _| {
            nearest = Some(hit);
            hit.t
        });
        nearest
    }

    /// Tous les impacts, dans le désordre : `(t, signe)` avec signe = +1 si le rayon sort de la matière, -1 s'il y entre.
    ///
    /// Un rayon qui passe exactement par une arête ou un sommet n'est compté qu'une fois (la règle d'arbitrage revient à
    /// décaler le rayon d'un infiniment petit). Sur un maillage fermé, la somme des signes jusqu'à l'infini est donc
    /// exactement le nombre d'enroulement de l'origine. Il reste deux cas ambigus, à trancher avec [`Bvh::winding_number`] :
    /// une origine posée sur la surface (l'impact à `t` = 0 est ignoré, à l'arrondi près) et un maillage ouvert.
    pub fn raycast_all(&self, origin: Vec3, dir: Vec3, t_max: f32, out: &mut Vec<(f32, f32)>) {
        self.trace(origin, dir, t_max, |hit, sign| {
            out.push((hit.t, sign));
            t_max
        });
    }

    /// Appelle `visit(impact, signe)` pour chaque triangle touché ; la valeur renvoyée devient la portée du rayon.
    pub(crate) fn trace(&self, origin: Vec3, dir: Vec3, t_max: f32, mut visit: impl FnMut(RayHit, f32) -> f32) {
        let ray = Ray::new(origin, dir, self.extent);
        self.descend(
            t_max,
            |node, limit| ray.enter(node, limit),
            |i, limit| match ray.hit(&self.corners[i]) {
                Some((t, sign, u, v)) if t > 0.0 && t <= limit => visit(RayHit { t, tri: self.ids[i], u, v }, sign),
                _ => limit,
            },
        );
    }

    /// Point de la surface le plus proche de `p`, à `max_dist` au plus.
    pub fn closest_point(&self, p: Vec3, max_dist: f32) -> Option<Closest> {
        let q = [Vec4::splat(p.x), Vec4::splat(p.y), Vec4::splat(p.z)];
        let mut best = None;
        self.descend(
            max_dist * max_dist,
            |node, _| {
                let gap = |a: usize| (node.lo[a] - q[a]).max(q[a] - node.hi[a]).max(Vec4::ZERO);
                let (x, y, z) = (gap(0), gap(1), gap(2));
                x * x + y * y + z * z
            },
            |i, limit| {
                let point = closest_on_triangle(p, &self.corners[i]);
                let d2 = p.distance_squared(point);
                if d2 > limit || (best.is_some() && d2 == limit) {
                    return limit;
                }
                best = Some((point, i));
                d2
            },
        );
        best.map(|(point, i)| Closest { point, tri: self.ids[i], dist: p.distance(point) })
    }

    /// Descente du plus proche au plus lointain. `bound` minore la distance des quatre enfants ;
    /// `leaf` examine un triangle et renvoie la distance au-delà de laquelle plus rien n'intéresse.
    #[inline(always)]
    fn descend(&self, mut limit: f32, bound: impl Fn(&Node, f32) -> Vec4, mut leaf: impl FnMut(usize, f32) -> f32) {
        let mut stack = [(0.0_f32, Child(0)); STACK];
        let mut len = 1;
        while len > 0 {
            len -= 1;
            let (near, child) = stack[len];
            if near > limit {
                continue;
            }
            if let Some(range) = child.triangles() {
                for i in range {
                    limit = leaf(i, limit);
                }
                continue;
            }
            let node = &self.nodes[child.0 as usize];
            let near = bound(node, limit);
            let mut mask = near.cmple(Vec4::splat(limit)).bitmask();
            let base = len;
            while mask != 0 {
                let k = mask.trailing_zeros() as usize;
                mask &= mask - 1;
                // tri par insertion : le plus proche finit au sommet de la pile
                let entry = (near[k], node.child[k]);
                let mut slot = len;
                while slot > base && stack[slot - 1].0 < entry.0 {
                    stack[slot] = stack[slot - 1];
                    slot -= 1;
                }
                stack[slot] = entry;
                len += 1;
            }
        }
    }

    /// Nombre d'enroulement généralisé : ~1 dans la matière, ~0 dehors ; reste exploitable si le maillage est troué.
    ///
    /// Les corps qui se recouvrent s'additionnent (2 dans une zone commune). Angles solides exacts près du point,
    /// dipôles au loin : l'erreur est de l'ordre de 0,01.
    pub fn winding_number(&self, p: Vec3) -> f32 {
        let q = [Vec4::splat(p.x), Vec4::splat(p.y), Vec4::splat(p.z)];
        let mut far = Vec4::ZERO;
        let mut near = SolidAngle::default();
        let mut stack = [Child(0); STACK];
        let mut len = 1;
        while len > 0 {
            len -= 1;
            if let Some(range) = stack[len].triangles() {
                near.add(p, &self.corners[range]);
                continue;
            }
            let index = stack[len].0 as usize;
            let d = &self.dipoles[index];
            let [x, y, z] = [d.center[0] - q[0], d.center[1] - q[1], d.center[2] - q[2]];
            let r2 = x * x + y * y + z * z;
            let is_far = r2.cmpgt(d.reach2);
            let flux = (d.moment[0] * x + d.moment[1] * y + d.moment[2] * z) / (r2 * r2.sqrt());
            far += Vec4::select(is_far, flux, Vec4::ZERO);
            let mut mask = !is_far.bitmask() & 0xf;
            while mask != 0 {
                stack[len] = self.nodes[index].child[mask.trailing_zeros() as usize];
                mask &= mask - 1;
                len += 1;
            }
        }
        far.element_sum() + near.turns()
    }

    pub fn is_inside(&self, p: Vec3) -> bool {
        self.winding_number(p) > 0.5
    }

    /// Distance signée, négative dans la matière (infinie si le maillage est vide).
    pub fn signed_distance(&self, p: Vec3) -> f32 {
        let dist = self.closest_point(p, f32::INFINITY).map_or(f32::INFINITY, |c| c.dist);
        if self.is_inside(p) { -dist } else { dist }
    }

    /// Range un nœud et sa descendance en profondeur d'abord ; renvoie son indice.
    fn flatten(&mut self, children: Vec<Tree>) -> u32 {
        let index = self.nodes.len();
        let mut node = Node { lo: [Vec4::INFINITY; 3], hi: [Vec4::NEG_INFINITY; 3], child: [Child::EMPTY; 4] };
        let mut dipoles = Dipoles { center: [Vec4::ZERO; 3], moment: [Vec4::ZERO; 3], reach2: Vec4::INFINITY };
        for (k, tree) in children.iter().enumerate() {
            for a in 0..3 {
                node.lo[a][k] = tree.bounds.min[a];
                node.hi[a][k] = tree.bounds.max[a];
                dipoles.center[a][k] = tree.cluster.center[a];
                dipoles.moment[a][k] = tree.cluster.moment[a] / (4.0 * PI);
            }
            dipoles.reach2[k] = (BETA * tree.cluster.radius).powi(2);
        }
        self.nodes.push(node);
        self.dipoles.push(dipoles);
        for (k, tree) in children.into_iter().enumerate() {
            self.nodes[index].child[k] = match tree.kind {
                Kind::Leaf { first, count } => Child::leaf(first, count),
                Kind::Inner(_) => Child(self.flatten(tree.into_four())),
            };
        }
        index as u32
    }
}

/// Boîte d'un triangle pendant la construction.
struct Ref {
    lo: Vec3,
    tri: u32,
    hi: Vec3,
}

impl Ref {
    fn new(mesh: &TriMesh, tri: usize) -> Self {
        let [a, b, c] = mesh.triangle(tri);
        Self { lo: a.min(b).min(c), tri: tri as u32, hi: a.max(b).max(c) }
    }
    /// Double du centre de la boîte.
    fn center(&self) -> Vec3 {
        self.lo + self.hi
    }
}

/// Groupe de triangles réduit à un dipôle placé au centre d'aire.
#[derive(Clone, Copy, Default)]
struct Cluster {
    center: Vec3,
    /// Plus grande distance entre `center` et un point du groupe.
    radius: f32,
    moment: Vec3,
    area: f32,
}

impl Cluster {
    fn of_triangles(refs: &[Ref], mesh: &TriMesh) -> Self {
        let mut c = Self::default();
        let mut first_moment = Vec3::ZERO;
        for r in refs {
            let [p, q, s] = mesh.triangle(r.tri as usize);
            let normal = mesh.area_vector(r.tri as usize);
            let area = normal.length();
            c.moment += normal;
            c.area += area;
            first_moment += (p + q + s) * (area / 3.0);
        }
        let points = || refs.iter().flat_map(|r| mesh.triangle(r.tri as usize));
        c.center = if c.area > 0.0 { first_moment / c.area } else { points().next().unwrap_or_default() };
        c.radius = points().map(|p| p.distance(c.center)).fold(0.0, f32::max);
        c
    }

    fn merge(a: &Self, b: &Self, bounds: &Aabb) -> Self {
        let area = a.area + b.area;
        let center = if area > 0.0 { (a.center * a.area + b.center * b.area) / area } else { a.center.midpoint(b.center) };
        let corner = (center - bounds.min).max(bounds.max - center).length();
        let radius = (center.distance(a.center) + a.radius).max(center.distance(b.center) + b.radius).min(corner);
        Self { center, radius, moment: a.moment + b.moment, area }
    }
}

/// Arbre binaire provisoire.
struct Tree {
    bounds: Aabb,
    cluster: Cluster,
    kind: Kind,
}

enum Kind {
    Leaf { first: usize, count: usize },
    Inner(Box<[Tree; 2]>),
}

impl Tree {
    fn build(refs: &mut [Ref], mesh: &TriMesh, first: usize, depth: u32) -> Self {
        let Some(mid) = split(refs, depth) else {
            let bounds = refs.iter().fold(Aabb::EMPTY, |b, r| b.union(Aabb { min: r.lo, max: r.hi }));
            let kind = Kind::Leaf { first, count: refs.len() };
            return Self { bounds, cluster: Cluster::of_triangles(refs, mesh), kind };
        };
        let parallel = refs.len() > PARALLEL;
        let (left, right) = refs.split_at_mut(mid);
        let mut build_left = || Self::build(left, mesh, first, depth + 1);
        let mut build_right = || Self::build(right, mesh, first + mid, depth + 1);
        let (a, b) = if parallel { rayon::join(&mut build_left, &mut build_right) } else { (build_left(), build_right()) };
        let bounds = a.bounds.union(b.bounds);
        Self { bounds, cluster: Cluster::merge(&a.cluster, &b.cluster, &bounds), kind: Kind::Inner(Box::new([a, b])) }
    }

    /// Ouvre les plus grosses branches jusqu'à en avoir quatre.
    fn into_four(self) -> Vec<Tree> {
        let mut children = Vec::with_capacity(4);
        children.push(self);
        while children.len() < 4 {
            let inner = |t: &Tree| matches!(t.kind, Kind::Inner(_));
            let largest = (0..children.len())
                .filter(|&i| inner(&children[i]))
                .max_by(|&i, &j| half_area(&children[i].bounds).total_cmp(&half_area(&children[j].bounds)));
            let Some(i) = largest else { break };
            if let Kind::Inner(pair) = children.swap_remove(i).kind {
                children.extend(*pair);
            }
        }
        children
    }
}

fn half_area(b: &Aabb) -> f32 {
    let s = b.size();
    s.x * s.y + s.y * s.z + s.z * s.x
}

/// Range les triangles de part et d'autre de la meilleure coupe (heuristique d'aire, par classes) et renvoie sa position ;
/// `None` si le groupe doit rester une feuille.
fn split(refs: &mut [Ref], depth: u32) -> Option<usize> {
    let n = refs.len();
    if n <= 1 {
        return None;
    }
    let centers = Aabb::from_points(refs.iter().map(Ref::center));
    let size = centers.size();
    if depth >= SAH_DEPTH || size.max_element() <= 0.0 {
        if n <= MAX_LEAF {
            return None;
        }
        let axis = size.max_position();
        refs.select_nth_unstable_by(n / 2, |a, b| a.center()[axis].total_cmp(&b.center()[axis]));
        return Some(n / 2);
    }
    let scale = Vec3::select(size.cmpgt(Vec3::ZERO), Vec3::splat(BINS as f32 * 0.9999) / size, Vec3::ZERO);
    let bin_of = |r: &Ref| (r.center() - centers.min) * scale;
    let mut bins = [[(Aabb::EMPTY, 0_usize); BINS]; 3];
    let mut bounds = Aabb::EMPTY;
    for r in refs.iter() {
        let b = bin_of(r);
        let own = Aabb { min: r.lo, max: r.hi };
        bounds = bounds.union(own);
        for (axis, bins) in bins.iter_mut().enumerate() {
            let slot = &mut bins[(b[axis] as usize).min(BINS - 1)];
            *slot = (slot.0.union(own), slot.1 + 1);
        }
    }
    let (cost, axis, cut) =
        (0..3).filter(|&a| size[a] > 0.0).map(|a| best_cut(&bins[a], a)).min_by(|a, b| a.0.total_cmp(&b.0))?;
    // coût d'un nœud = coût d'un triangle
    if n <= MAX_LEAF && cost >= (n as f32 - 1.0) * half_area(&bounds) {
        return None;
    }
    let mid = partition(refs, |r| (bin_of(r)[axis] as usize).min(BINS - 1) <= cut);
    Some(if mid == 0 || mid == n { n / 2 } else { mid })
}

/// Coupe la moins chère d'un axe : (aire x nombre des deux côtés, axe, dernière classe à gauche).
fn best_cut(bins: &[(Aabb, usize); BINS], axis: usize) -> (f32, usize, usize) {
    let mut right = [0.0; BINS];
    let (mut bounds, mut count) = (Aabb::EMPTY, 0);
    for i in (1..BINS).rev() {
        (bounds, count) = (bounds.union(bins[i].0), count + bins[i].1);
        right[i] = if count == 0 { f32::INFINITY } else { half_area(&bounds) * count as f32 };
    }
    let mut best = (f32::INFINITY, axis, 0);
    (bounds, count) = (Aabb::EMPTY, 0);
    for i in 0..BINS - 1 {
        (bounds, count) = (bounds.union(bins[i].0), count + bins[i].1);
        let cost = if count == 0 { f32::INFINITY } else { half_area(&bounds) * count as f32 + right[i + 1] };
        if cost < best.0 {
            best = (cost, axis, i);
        }
    }
    best
}

fn partition<T>(items: &mut [T], keep_left: impl Fn(&T) -> bool) -> usize {
    let (mut left, mut right) = (0, items.len());
    while left < right {
        if keep_left(&items[left]) {
            left += 1;
        } else {
            right -= 1;
            items.swap(left, right);
        }
    }
    left
}

/// Rayon préparé : test étanche de Woop, Benthin et Wald (2013) contre les triangles, test de tranches contre les boîtes.
struct Ray {
    origin: Vec3,
    /// Permutation des axes : `axes[2]` est la direction dominante.
    axes: [usize; 3],
    shear: Vec3,
    inverse: [Vec4; 3],
    forward: [bool; 3],
    /// Origine décalée pour élargir les boîtes de l'arrondi du test des triangles.
    enter: [Vec4; 3],
    exit: [Vec4; 3],
}

impl Ray {
    fn new(origin: Vec3, dir: Vec3, extent: f32) -> Self {
        // + 0 transforme -0 en +0 : le signe de l'inverse reste cohérent avec `forward`
        let dir = dir + Vec3::ZERO;
        let z = dir.abs().max_position();
        let (x, y) = ((z + 1) % 3, (z + 2) % 3);
        let axes = if dir[z] < 0.0 { [y, x, z] } else { [x, y, z] };
        let shear = Vec3::new(dir[axes[0]] / dir[z], dir[axes[1]] / dir[z], 1.0 / dir[z]);
        let forward = [0, 1, 2].map(|a| dir[a] >= 0.0);
        let pad = 8.0 * f32::EPSILON * (extent + origin.abs().max_element());
        let shifted = |a: usize, pad: f32| Vec4::splat(origin[a] + if forward[a] { pad } else { -pad });
        Self {
            origin,
            axes,
            shear,
            inverse: [0, 1, 2].map(|a| Vec4::splat(1.0 / dir[a])),
            forward,
            enter: [0, 1, 2].map(|a| shifted(a, pad)),
            exit: [0, 1, 2].map(|a| shifted(a, -pad)),
        }
    }

    /// Distance d'entrée dans chacune des quatre boîtes, infinie si le rayon la manque.
    #[inline(always)]
    fn enter(&self, node: &Node, limit: f32) -> Vec4 {
        let (mut t0, mut t1) = (Vec4::ZERO, Vec4::splat(limit));
        for a in 0..3 {
            let (near, far) = if self.forward[a] { (node.lo[a], node.hi[a]) } else { (node.hi[a], node.lo[a]) };
            // un rayon contenu dans le plan d'une face donne 0 * inf = NaN : `x.max(t0)` garde alors `t0`
            t0 = ((near - self.enter[a]) * self.inverse[a]).max(t0);
            t1 = ((far - self.exit[a]) * self.inverse[a]).min(t1);
        }
        let hit = t0.cmple(t1 * (1.0 + 4.0 * f32::EPSILON));
        Vec4::select(hit, t0, Vec4::INFINITY)
    }

    /// `(t, signe, u, v)` de l'impact sur le plan du triangle, si le rayon passe à l'intérieur.
    #[inline(always)]
    fn hit(&self, corners: &[Vec3; 3]) -> Option<(f32, f32, f32, f32)> {
        let [x, y, z] = self.axes;
        let [a, b, c] = corners.map(|p| {
            let p = p - self.origin;
            [p[x] - self.shear.x * p[z], p[y] - self.shear.y * p[z], p[z]]
        });
        let (u, v, w) = (side(b, c), side(c, a), side(a, b));
        let leaving = u > 0.0 && v > 0.0 && w > 0.0;
        if !leaving && !(u < 0.0 && v < 0.0 && w < 0.0) {
            return None;
        }
        let det = u + v + w;
        let depth = u * f64::from(a[2]) + v * f64::from(b[2]) + w * f64::from(c[2]);
        let t = depth / det * f64::from(self.shear.z);
        Some((t as f32, if leaving { 1.0 } else { -1.0 }, (v / det) as f32, (w / det) as f32))
    }
}

/// Aire signée (double) du triangle origine-p-q dans le plan de projection. Les produits de deux `f32` étant exacts en `f64`,
/// le signe l'est aussi ; une valeur nulle est tranchée comme si l'origine était en (ε, ε²), donc de façon opposée
/// pour les deux triangles qui partagent l'arête.
#[inline(always)]
fn side(p: [f32; 3], q: [f32; 3]) -> f64 {
    let area = f64::from(p[0]) * f64::from(q[1]) - f64::from(p[1]) * f64::from(q[0]);
    if area != 0.0 {
        return area;
    }
    let tie = if p[1] != q[1] { p[1] - q[1] } else { q[0] - p[0] };
    if tie == 0.0 { 0.0 } else { f64::MIN_POSITIVE.copysign(f64::from(tie)) }
}

/// Somme d'angles solides (van Oosterom et Strackee 1983). Chaque triangle multiplie un nombre complexe d'argument Ω/2 :
/// une seule arc tangente à la fin, à condition de compter les tours.
struct SolidAngle {
    re: f64,
    im: f64,
    full_turns: f64,
}

impl Default for SolidAngle {
    fn default() -> Self {
        Self { re: 1.0, im: 0.0, full_turns: 0.0 }
    }
}

impl SolidAngle {
    #[inline(always)]
    fn add(&mut self, p: Vec3, triangles: &[[Vec3; 3]]) {
        for corners in triangles {
            let [a, b, c] = corners.map(|v| (v - p).as_dvec3());
            let (la, lb, lc) = (a.length(), b.length(), c.length());
            let im = a.dot(b.cross(c));
            let re = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
            let size = re.abs() + im.abs();
            if size == 0.0 {
                continue;
            }
            let (re, im) = (re / size, im / size);
            let next = (self.re * re - self.im * im, self.re * im + self.im * re);
            if self.im >= 0.0 && im > 0.0 && next.1 < 0.0 {
                self.full_turns += 1.0;
            } else if self.im < 0.0 && im < 0.0 && next.1 >= 0.0 {
                self.full_turns -= 1.0;
            }
            (self.re, self.im) = next;
        }
        let size = self.re.abs() + self.im.abs();
        (self.re, self.im) = (self.re / size, self.im / size);
    }

    /// Angle solide total rapporté à 4π.
    fn turns(&self) -> f32 {
        (self.full_turns + self.im.atan2(self.re) / std::f64::consts::TAU) as f32
    }
}

/// Point du triangle le plus proche de `p` (Ericson, « Real-Time Collision Detection », 5.1.5).
fn closest_on_triangle(p: Vec3, &[a, b, c]: &[Vec3; 3]) -> Vec3 {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return a + ab * ratio(d1, d1 - d3);
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return a + ac * ratio(d2, d2 - d6);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        return b + (c - b) * ratio(d4 - d3, (d4 - d3) + (d5 - d6));
    }
    let sum = va + vb + vc;
    a + ab * ratio(vb, sum) + ac * ratio(vc, sum)
}

/// `x / total` borné à 0..1, sans NaN pour un triangle aplati.
fn ratio(x: f32, total: f32) -> f32 {
    if total > 0.0 { (x / total).min(1.0) } else { 0.0 }
}
