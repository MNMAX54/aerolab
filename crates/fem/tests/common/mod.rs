//! Formes analytiques et montage commun aux tests de validation.
#![allow(dead_code)]

use aero_fem::shape::{Lattice, Shape, Spans, Wall};
use aero_fem::*;
use aero_geom::{Bvh, Progress, TriMesh};
use glam::{DMat3, DVec3, Vec3};
use std::sync::Arc;

pub fn steel() -> Material {
    Material {
        name: "essai".into(),
        young: 200e9,
        poisson: 0.3,
        density: 7800.0,
        yield_strength: 250e6,
        ultimate_strength: 400e6,
    }
}

fn spans_of(lattice: &Lattice, line: impl Fn(DVec3, usize) -> Vec<[f64; 2]> + Sync) -> Spans {
    let axis = lattice.axis;
    Spans::from_lines(lattice, |u, v, out| {
        let mut p = DVec3::ZERO;
        p[(axis + 1) % 3] = u;
        p[(axis + 2) % 3] = v;
        out.extend(line(p, axis));
    })
}

fn subtract(from: Vec<[f64; 2]>, hole: Option<[f64; 2]>) -> Vec<[f64; 2]> {
    let Some([a, b]) = hole else { return from };
    from.into_iter().flat_map(|[s, e]| [[s, e.min(a)], [s.max(b), e]]).filter(|s| s[1] > s[0]).collect()
}

/// Corde découpée par `|p + t d|² = r²`, `p` et `d` étant déjà projetés.
fn chord(p: DVec3, d: DVec3, r: f64) -> Option<[f64; 2]> {
    let (a, b, c) = (d.length_squared(), p.dot(d), p.length_squared() - r * r);
    if a < 1e-20 {
        return (c < 0.0).then_some([f64::NEG_INFINITY, f64::INFINITY]);
    }
    let delta = b * b - a * c;
    (delta > 0.0).then(|| [(-b - delta.sqrt()) / a, (-b + delta.sqrt()) / a])
}

/// Pavé tourné autour de son centre, éventuellement percé d'un trou cylindrique d'axe local X.
pub struct Block {
    pub center: DVec3,
    pub half: DVec3,
    pub rotation: DMat3,
    pub hole: f64,
}

impl Block {
    pub fn new(center: DVec3, size: DVec3) -> Self {
        Self { center, half: 0.5 * size, rotation: DMat3::IDENTITY, hole: 0.0 }
    }
    /// Point donné en coordonnées locales, de -1 à 1 par axe.
    pub fn at(&self, local: DVec3) -> DVec3 {
        self.center + self.rotation * (local * self.half)
    }
}

impl Shape for Block {
    fn bounds(&self) -> [DVec3; 2] {
        let r = DMat3::from_cols(self.rotation.x_axis.abs(), self.rotation.y_axis.abs(), self.rotation.z_axis.abs()) * self.half;
        [self.center - r, self.center + r]
    }
    fn spans(&self, lattice: &Lattice) -> Spans {
        let to_local = self.rotation.transpose();
        spans_of(lattice, |p, axis| {
            let p = to_local * (p - self.center);
            let d = to_local.col(axis);
            let mut span = [f64::NEG_INFINITY, f64::INFINITY];
            for a in 0..3 {
                if d[a].abs() < 1e-14 {
                    if p[a].abs() > self.half[a] {
                        return vec![];
                    }
                } else {
                    let (s, e) = ((-self.half[a] - p[a]) / d[a], (self.half[a] - p[a]) / d[a]);
                    span = [span[0].max(s.min(e)), span[1].min(s.max(e))];
                }
            }
            if span[1] <= span[0] {
                return vec![];
            }
            let flat = |v: DVec3| DVec3::new(0.0, v.y, v.z);
            subtract(vec![span], if self.hole > 0.0 { chord(flat(p), flat(d), self.hole) } else { None })
        })
    }
    fn wall(&self, p: DVec3, reach: f64) -> Option<Wall> {
        let q = self.rotation.transpose() * (p - self.center);
        let mut on = q.clamp(-self.half, self.half);
        let mut inward = DVec3::ZERO;
        if on == q {
            let gap = self.half - q.abs();
            let a = (0..3).min_by(|&a, &b| gap[a].total_cmp(&gap[b])).unwrap();
            on[a] = self.half[a] * if q[a] < 0.0 { -1.0 } else { 1.0 };
            inward[a] = -on[a].signum();
        } else {
            inward = (on - q).normalize();
        }
        (on.distance(q) <= reach).then(|| Wall { point: self.center + self.rotation * on, inward: self.rotation * inward })
    }
}

/// Sphère creuse centrée à l'origine.
pub struct HollowSphere {
    pub inner: f64,
    pub outer: f64,
}

impl Shape for HollowSphere {
    fn bounds(&self) -> [DVec3; 2] {
        [DVec3::splat(-self.outer), DVec3::splat(self.outer)]
    }
    fn spans(&self, lattice: &Lattice) -> Spans {
        spans_of(lattice, |p, axis| {
            let d = DVec3::AXES[axis];
            subtract(chord(p, d, self.outer).into_iter().collect(), chord(p, d, self.inner))
        })
    }
    fn wall(&self, p: DVec3, reach: f64) -> Option<Wall> {
        let r = p.length();
        let n = p.normalize();
        let wall = if r - self.inner < self.outer - r {
            Wall { point: n * self.inner, inward: n }
        } else {
            Wall { point: n * self.outer, inward: -n }
        };
        (wall.point.distance(p) <= reach).then_some(wall)
    }
}

/// Deux formes disjointes ou jointives réunies.
pub struct Pair<'a>(pub &'a Block, pub &'a Block);

impl Shape for Pair<'_> {
    fn bounds(&self) -> [DVec3; 2] {
        let (a, b) = (self.0.bounds(), self.1.bounds());
        [a[0].min(b[0]), a[1].max(b[1])]
    }
    fn spans(&self, lattice: &Lattice) -> Spans {
        let (a, b) = (self.0.spans(lattice), self.1.spans(lattice));
        let index = |list: &[f64], x: f64| list.iter().position(|&y| y == x).unwrap();
        Spans::from_lines(lattice, |u, v, out| {
            let (i, j) = (index(&lattice.u, u), index(&lattice.v, v));
            let mut all: Vec<[f64; 2]> = a.line(i, j).iter().chain(b.line(i, j)).copied().collect();
            all.sort_by(|a, b| a[0].total_cmp(&b[0]));
            for s in all.iter().skip(1).fold(all.first().map(|&f| vec![f]).unwrap_or_default(), |mut merged, &s| {
                let last = merged.last_mut().unwrap();
                if s[0] <= last[1] {
                    last[1] = last[1].max(s[1])
                } else {
                    merged.push(s)
                }
                merged
            }) {
                out.push(s);
            }
        })
    }
    fn wall(&self, p: DVec3, reach: f64) -> Option<Wall> {
        self.0.wall(p, reach).or(self.1.wall(p, reach))
    }
}

pub struct Setup<'a> {
    pub shape: &'a dyn Shape,
    pub material: Material,
    pub fill: Fill,
    pub supports: Supports,
    pub cases: Vec<LoadCase>,
    pub resolution: u32,
    pub samples: Vec<DVec3>,
}

impl<'a> Setup<'a> {
    pub fn new(shape: &'a dyn Shape, resolution: u32) -> Self {
        let supports = Supports::Fixed(vec![FixedRegion::Below { z: 0.0 }]);
        Self { shape, material: steel(), fill: Fill::Solid, supports, cases: vec![], resolution, samples: vec![] }
    }
    pub fn try_run(&self, progress: &Progress) -> anyhow::Result<FemResult> {
        let samples: Vec<Vec3> = self.samples.iter().map(|p| p.as_vec3()).collect();
        let bvh = Bvh::build(Arc::new(TriMesh::default()));
        let input = FemInput {
            bvh: &bvh,
            material: self.material.clone(),
            fill: self.fill,
            infill_exponent: 2.0,
            supports: self.supports.clone(),
            cases: self.cases.clone(),
            resolution: self.resolution,
            samples: &samples,
        };
        solve_shape(self.shape, &input, progress)
    }
    pub fn run(&self) -> FemResult {
        let r = self.try_run(&Progress::new()).unwrap();
        for c in &r.cases {
            eprintln!(
                "  [{} éléments, {} nœuds, {} itérations, résidu {:.1e}, {:.2} s] {:?}",
                r.elements, r.nodes, c.iterations, c.relative_residual, r.seconds, r.warnings
            );
            assert!(c.relative_residual <= 1e-8);
        }
        r
    }
}

pub fn case(forces: Vec<PointForce>) -> LoadCase {
    LoadCase { name: "essai".into(), forces, body_acceleration: DVec3::ZERO }
}

/// Force `total` répartie uniformément sur la face locale `axis = side` d'un pavé (`n` x `n` points au centre des mailles).
pub fn on_face(block: &Block, axis: usize, side: f64, total: DVec3, n: usize) -> Vec<PointForce> {
    let t = |i: usize| (2 * i + 1) as f64 / n as f64 - 1.0;
    (0..n * n)
        .map(|i| {
            let mut local = DVec3::splat(side);
            local[(axis + 1) % 3] = t(i % n);
            local[(axis + 2) % 3] = t(i / n);
            PointForce { position: block.at(local).as_vec3(), force: (total / (n * n) as f64).as_vec3() }
        })
        .collect()
}

/// Compare à la référence et affiche l'écart.
pub fn close(what: &str, value: f64, expected: f64, tolerance: f64) {
    let error = value / expected - 1.0;
    eprintln!("{what} : attendu {expected:.5e}, calculé {value:.5e}, écart {:+.3} %", 100.0 * error);
    assert!(error.abs() <= tolerance, "{what} : écart {:.3} % > {:.3} %", 100.0 * error, 100.0 * tolerance);
}

pub fn d(v: [f32; 3]) -> DVec3 {
    Vec3::from_array(v).as_dvec3()
}
