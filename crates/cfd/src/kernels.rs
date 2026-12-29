//! Assemblage des noyaux WGSL et structures partagées avec le GPU.

use crate::lattice::{RELAX, moments, neighbour, opposite, reconstruct, weight};
use aero_geom::DIRS;
use bytemuck::{Pod, Zeroable};
use std::fmt::Write;

pub const BULK: u32 = 0;
pub const WALL: u32 = 1;
pub const SOLID: u32 = 2;
pub const GHOST: u32 = 3;
pub const COVERED: u32 = 4;
pub const HIDDEN: u32 = 5;
pub const OUTER: u32 = 6;

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct LevelUniform {
    pub dims: [u32; 3],
    pub n: u32,
    pub u_in: [f32; 3],
    pub tau0: f32,
    pub ground: [f32; 3],
    pub nu: f32,
    pub smag2: f32,
    pub sponge: f32,
    pub body_walls: u32,
    pub walls: u32,
    pub origin: [f32; 3],
    pub h: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct GpuWall {
    pub cell: u32,
    pub ground: u32,
    pub q: [u32; 7],
    pub kind: u32,
    pub dist: f32,
    pub reach: f32,
    pub normal: [f32; 3],
    /// Direction depuis l'arête vive la plus proche (3 octets signés, puis 127) ; 0 = pas d'arête à proximité
    pub edge: u32,
}

const COMMON: &str = include_str!("shaders/common.wgsl");
const FROM_GRADIENT: &str = include_str!("shaders/from_gradient.wgsl");

fn pull() -> String {
    (0..27).fold(String::new(), |mut s, i| {
        writeln!(s, "let f{i}=fa[{}+{i}u*n];", neighbour("id", i, -1)).unwrap();
        s
    })
}

/// Octet `q` du lien `d` dans `w.q`.
fn q_byte(d: usize) -> String {
    format!("((w.q[{}] >> {}u) & 255u)", d / 4, 8 * (d % 4))
}

/// Populations entrantes d'une cellule de paroi : lues chez la voisine, ou rebond interpolé si le lien est coupé
/// (Bouzidi, Firdaouss et Lallemand, 2001, avec paroi mobile).
///
/// Les adresses inutiles sont remplacées par la cellule elle-même : on reste dans la grille, et le rebond interpolé se réduit au
/// rebond simple quand la cellule opposée est aussi une paroi.
fn bounce() -> String {
    let mut s = String::new();
    for i in 0..27 {
        writeln!(s, "let s{i}_=fa[id+{i}u*n];").unwrap();
    }
    s += "let f13=s13_;\n";
    for i in (0..27).filter(|&i| i != 13) {
        let o = opposite(i);
        let c = DIRS[o];
        let (w2, w6) = (2.0 * weight(i), 6.0 * weight(i));
        write!(
            s,
            "let j{i}_ = {qo}; let c{i}_ = j{i}_ != 0u; let q{i}_ = f32(j{i}_) / 255.0; let far{i}_ = q{i}_ >= 0.5;
let i{i}_ = fa[select({from}, id, c{i}_) + {i}u*n];
let v{i}_ = fa[select(id, {away}, c{i}_ && !far{i}_ && {qi} == 0u) + {o}u*n];
var f{i} = i{i}_; var k{i}_ = 0.0;
if (c{i}_) {{
  let c = vec3<f32>({cx}.0, {cy}.0, {cz}.0); let floor = (w.ground >> {o}u) & 1u; let k = select(1.0, 0.5 / q{i}_, far{i}_) * {w6:.9} * r0;
  f{i} = select(2.0 * q{i}_ * s{o}_ + (1.0 - 2.0 * q{i}_) * v{i}_, (0.5 * s{o}_ + (q{i}_ - 0.5) * s{i}_) / max(q{i}_, 0.5), far{i}_) - k * dot(c, select(run.body, lv.ground, floor == 1u));
  if (floor == w.kind) {{
    k{i}_ = k; let cu = dot(c, m0.xyz);
    force += (s{o}_ + f{i}) * c; mass += s{o}_ - f{i}; even += c * ({w2:.9} * (m0.w + r0 * (4.5 * cu * cu - uu)));
    area += {w6:.9} * c; open += k * c; md += k * c * c; mo += k * vec3<f32>(c.x * c.y, c.x * c.z, c.y * c.z);
  }}
}}
",
            qo = q_byte(o),
            qi = q_byte(i),
            from = neighbour("id", i, -1),
            away = neighbour("id", i, 1),
            cx = c[0],
            cy = c[1],
            cz = c[2],
        )
        .unwrap();
    }
    s
}

/// Ajoute aux populations rebondies l'effet d'une paroi qui glisse à la vitesse `slip`.
fn add_slip() -> String {
    (0..27).filter(|&i| i != 13).fold(String::new(), |mut s, i| {
        let c = DIRS[i];
        writeln!(s, "f{i} += k{i}_ * dot(vec3<f32>({}.0, {}.0, {}.0), slip);", c[0], c[1], c[2]).unwrap();
        s
    })
}

fn expand(src: &str, target: &str) -> String {
    let store = reconstruct(|i, e| format!("{target}[id+{i}u*n]={e};"));
    let body = src
        .replace("//%PULL", &pull())
        .replace("//%BOUNCE", &bounce())
        .replace("//%SLIP", &add_slip())
        .replace("//%MOMENTS", &moments())
        .replace("//%RELAX", RELAX)
        .replace("//%FROM_GRADIENT", FROM_GRADIENT)
        .replace("//%STORE", &store);
    format!("{COMMON}\n{body}")
}

pub fn bulk() -> String {
    expand(include_str!("shaders/bulk.wgsl"), "fb")
}
pub fn wall() -> String {
    expand(include_str!("shaders/wall.wgsl"), "fb")
}
pub fn ghost() -> String {
    expand(include_str!("shaders/ghost.wgsl"), "f")
}
pub fn restrict() -> String {
    expand(include_str!("shaders/restrict.wgsl"), "f")
}
pub fn fill() -> String {
    expand(include_str!("shaders/fill.wgsl"), "f")
}
pub fn publish() -> String {
    expand(include_str!("shaders/publish.wgsl"), "")
}
pub fn probe() -> String {
    expand(include_str!("shaders/probe.wgsl"), "")
}
pub fn stats() -> &'static str {
    include_str!("shaders/stats.wgsl")
}
