//! Voisinage des triangles : arêtes, bords ouverts, ensembles disjoints.

use crate::TriMesh;
use glam::DVec3;
use rayon::prelude::*;

/// Ensembles disjoints (union-find).
pub(crate) struct Forest(Vec<u32>);

impl Forest {
    pub fn new(n: usize) -> Self {
        Self((0..n as u32).collect())
    }
    pub fn find(&mut self, mut i: u32) -> u32 {
        while self.0[i as usize] != i {
            let up = self.0[self.0[i as usize] as usize];
            self.0[i as usize] = up;
            i = up;
        }
        i
    }
    /// Réunit deux ensembles ; le représentant est le plus petit indice.
    pub fn union(&mut self, a: u32, b: u32) {
        let (a, b) = (self.find(a), self.find(b));
        self.0[a.max(b) as usize] = a.min(b);
    }
    /// Numérote les ensembles de 0 à n - 1 : renvoie (numéro de chaque élément, n).
    pub fn labels(mut self) -> (Vec<u32>, usize) {
        let mut count = 0;
        let mut label = vec![0; self.0.len()];
        for i in 0..self.0.len() {
            let root = self.find(i as u32) as usize;
            if root == i {
                label[i] = count;
                count += 1;
            } else {
                label[i] = label[root];
            }
        }
        (label, count as usize)
    }
}

/// Ensembles disjoints où chaque élément est du même côté que son représentant, ou du côté opposé.
pub(crate) struct ParityForest(Vec<u32>);

impl ParityForest {
    /// Chaque case contient `2 * parent + parité`.
    pub fn new(n: usize) -> Self {
        Self((0..n as u32).map(|i| 2 * i).collect())
    }
    fn find(&mut self, start: u32) -> (u32, u32) {
        let (mut root, mut parity) = (start, 0);
        while self.0[root as usize] >> 1 != root {
            parity ^= self.0[root as usize] & 1;
            root = self.0[root as usize] >> 1;
        }
        let (mut i, mut left) = (start, parity);
        while i != root {
            let link = self.0[i as usize];
            self.0[i as usize] = 2 * root + left;
            left ^= link & 1;
            i = link >> 1;
        }
        (root, parity)
    }
    /// Relie deux éléments, de côtés opposés si `odd` ; faux si c'est contradictoire.
    pub fn union(&mut self, a: u32, b: u32, odd: bool) -> bool {
        let ((a, pa), (b, pb)) = (self.find(a), self.find(b));
        let parity = pa ^ pb ^ u32::from(odd);
        if a != b {
            self.0[a.max(b) as usize] = 2 * a.min(b) + parity;
        }
        a != b || parity == 0
    }
    /// (numéro d'ensemble, côté) de chaque élément, et nombre d'ensembles.
    pub fn labels(mut self) -> (Vec<u32>, Vec<bool>, usize) {
        let mut count = 0;
        let mut label = vec![0; self.0.len()];
        let mut odd = vec![false; self.0.len()];
        for i in 0..self.0.len() {
            let (root, parity) = self.find(i as u32);
            if root as usize == i {
                label[i] = count;
                count += 1;
            } else {
                label[i] = label[root as usize];
                odd[i] = parity == 1;
            }
        }
        (label, odd, count as usize)
    }
}

/// Demi-arête `3 * t + k` : elle va du sommet `k` au sommet `k + 1` du triangle `t`.
#[derive(Clone, Copy)]
pub(crate) struct HalfEdge {
    /// Les deux sommets, le plus petit dans les bits de poids fort.
    key: u64,
    pub id: u32,
}

impl HalfEdge {
    fn key(a: u32, b: u32) -> u64 {
        u64::from(a.min(b)) << 32 | u64::from(a.max(b))
    }
    pub fn triangle(self) -> usize {
        self.id as usize / 3
    }
    /// Vrai si l'arête est parcourue du plus petit au plus grand sommet.
    pub fn forward(self, triangles: &[[u32; 3]]) -> bool {
        u64::from(triangles[self.triangle()][self.id as usize % 3]) == self.key >> 32
    }
}

/// Demi-arêtes regroupées par arête.
pub(crate) struct Edges(Vec<HalfEdge>);

impl Edges {
    pub fn new(triangles: &[[u32; 3]]) -> Self {
        let mut all: Vec<HalfEdge> = triangles
            .par_iter()
            .enumerate()
            .flat_map_iter(|(t, v)| {
                (0..3).map(move |k| HalfEdge { key: HalfEdge::key(v[k], v[(k + 1) % 3]), id: (3 * t + k) as u32 })
            })
            .collect();
        all.par_sort_unstable_by_key(|h| h.key);
        Self(all)
    }
    /// Une tranche par arête : une demi-arête pour un bord, deux pour une surface ordinaire, plus sinon.
    pub fn iter(&self) -> impl Iterator<Item = &[HalfEdge]> {
        self.0.chunk_by(|a, b| a.key == b.key)
    }
    /// Seul autre triangle qui porte l'arête `k` du triangle `t`, s'il y en a exactement un.
    pub fn twin(&self, triangles: &[[u32; 3]], t: usize, k: usize) -> Option<usize> {
        let key = HalfEdge::key(triangles[t][k], triangles[t][(k + 1) % 3]);
        let first = self.0.partition_point(|h| h.key < key);
        let edge = &self.0[first..first + self.0[first..].partition_point(|h| h.key == key)];
        let others: Vec<usize> = edge.iter().map(|h| h.triangle()).filter(|&n| n != t).collect();
        (others.len() == 1).then(|| others[0])
    }
    pub fn has_boundary(&self) -> bool {
        self.iter().any(|e| e.len() == 1)
    }
}

/// Bord ouvert : arêtes portées par un seul triangle, regroupées avec celles qui les touchent.
pub(crate) struct Opening {
    /// Extrémités, dans le sens du triangle qui porte l'arête.
    pub edges: Vec<[DVec3; 2]>,
    pub center: DVec3,
    /// Vecteur d'aire de l'ouverture, opposé à celui du bouchon qui la fermerait.
    pub area: DVec3,
}

impl Opening {
    fn new(edges: Vec<[DVec3; 2]>) -> Self {
        let center = edges.iter().map(|[a, _]| *a).sum::<DVec3>() / edges.len() as f64;
        let area = edges.iter().map(|[a, b]| (a - center).cross(b - center) * 0.5).sum();
        Self { edges, center, area }
    }
}

/// Ouvertures du maillage. Les bords voisins à 0,5 % près de la diagonale sont confondus : une fente entre deux
/// morceaux mal cousus a ainsi une aire nulle.
pub(crate) fn openings(mesh: &TriMesh, edges: &Edges) -> Vec<Opening> {
    let ends: Vec<[u32; 2]> = edges
        .iter()
        .filter(|e| e.len() == 1)
        .map(|e| {
            let (t, k) = (e[0].triangle(), e[0].id as usize % 3);
            [mesh.triangles[t][k], mesh.triangles[t][(k + 1) % 3]]
        })
        .collect();
    let points: Vec<_> = ends.iter().flatten().map(|&v| mesh.positions[v as usize]).collect();
    let (near, count) = crate::clean::weld(&points, mesh.aabb().diagonal() * 5e-3);
    let mut forest = Forest::new(count);
    for pair in near.as_chunks::<2>().0 {
        forest.union(pair[0], pair[1]);
    }
    let (label, n) = forest.labels();
    let mut groups = vec![Vec::new(); n];
    for (pair, ends) in near.as_chunks::<2>().0.iter().zip(points.as_chunks::<2>().0) {
        groups[label[pair[0] as usize] as usize].push([ends[0].as_dvec3(), ends[1].as_dvec3()]);
    }
    groups.into_iter().map(Opening::new).collect()
}

/// Distingue une coque sans épaisseur (voile, coupe, tube) d'un solide troué : ses ouvertures dépassent 10 % de l'aire des
/// morceaux ouverts. Un triangle isolé manquant n'est jamais une ouverture voulue.
pub(crate) fn is_open_shell(mesh: &TriMesh, edges: &Edges) -> bool {
    let missing: f64 = openings(mesh, edges).iter().filter(|o| o.edges.len() > 3).map(|o| o.area.length()).sum();
    if missing == 0.0 {
        return false;
    }
    let mut forest = Forest::new(mesh.triangles.len());
    for edge in edges.iter() {
        for pair in edge.windows(2) {
            forest.union(pair[0].triangle() as u32, pair[1].triangle() as u32);
        }
    }
    let (label, n) = forest.labels();
    let mut open = vec![false; n];
    for edge in edges.iter().filter(|e| e.len() == 1) {
        open[label[edge[0].triangle()] as usize] = true;
    }
    let area: f64 = (0..label.len()).filter(|&t| open[label[t] as usize]).map(|t| f64::from(mesh.area_vector(t).length())).sum();
    missing > 0.1 * area
}
