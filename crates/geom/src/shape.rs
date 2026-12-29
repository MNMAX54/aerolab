//! Outils de construction des modèles d'exemple : profils, surfaces réglées entre sections, révolution, courbes.

use crate::TriMesh;
use glam::{Vec2, Vec3};
use std::f32::consts::{PI, TAU};

/// Bouchon d'une section : reçoit le maillage, le premier sommet de la section et leur nombre.
pub(crate) type Cap = fn(&mut TriMesh, u32, u32);

/// Relie des sections fermées qui ont toutes le même nombre de points, et bouche les deux extrémités.
pub(crate) fn loft(rings: &[Vec<Vec3>], cap: Cap) -> TriMesh {
    let n = rings[0].len() as u32;
    let mut mesh = TriMesh { positions: rings.concat(), triangles: Vec::new() };
    for r in 0..rings.len() as u32 - 1 {
        for i in 0..n {
            let j = (i + 1) % n;
            let quad = [r * n + i, r * n + j, (r + 1) * n + j, (r + 1) * n + i];
            mesh.triangles.extend(split_quad(&mesh.positions, quad));
        }
    }
    let first_cap = mesh.triangles.len();
    cap(&mut mesh, 0, n);
    mesh.triangles[first_cap..].iter_mut().for_each(|t| t.swap(1, 2));
    cap(&mut mesh, (rings.len() as u32 - 1) * n, n);
    outward(mesh)
}

/// Coupe un quadrilatère par sa plus petite diagonale.
fn split_quad(p: &[Vec3], [a, b, c, d]: [u32; 4]) -> [[u32; 3]; 2] {
    let length = |i: u32, j: u32| p[i as usize].distance_squared(p[j as usize]);
    if length(a, c) <= length(b, d) { [[a, b, c], [a, c, d]] } else { [[a, b, d], [b, c, d]] }
}

/// Éventail autour du centre de la section.
pub(crate) fn cap_fan(mesh: &mut TriMesh, first: u32, n: u32) {
    let ring = &mesh.positions[first as usize..(first + n) as usize];
    let center = ring.iter().sum::<Vec3>() / n as f32;
    let hub = mesh.positions.len() as u32;
    mesh.positions.push(center);
    mesh.triangles.extend((0..n).map(|i| [first + i, first + (i + 1) % n, hub]));
}

/// Bande entre les deux faces d'un profil (sommet `i` relié à `n - i`).
pub(crate) fn strip(mesh: &mut TriMesh, first: u32, n: u32) {
    let half = n / 2;
    for i in 0..half {
        let [a, b, c, d] = [first + i, first + i + 1, first + n - i - 1, first + (n - i) % n];
        let quads = if i == 0 {
            vec![[a, b, c]]
        } else if i + 1 == half {
            vec![[a, b, d]]
        } else {
            vec![[a, b, c], [a, c, d]]
        };
        mesh.triangles.extend(quads);
    }
}

/// Retourne un maillage fermé dont le volume signé est négatif.
pub(crate) fn outward(mut mesh: TriMesh) -> TriMesh {
    let origin = mesh.aabb().center();
    let volume: f32 = (0..mesh.triangles.len())
        .map(|i| {
            let [a, b, c] = mesh.triangle(i).map(|p| p - origin);
            a.dot(b.cross(c))
        })
        .sum();
    if volume < 0.0 {
        mesh.triangles.iter_mut().for_each(|t| t.swap(1, 2));
    }
    mesh
}

/// Solide de révolution autour de X. Le profil (x = rayon, y = abscisse) part de l'axe et y revient, ou se referme sur
/// lui-même s'il ne touche pas l'axe.
pub(crate) fn lathe(profile: &[Vec2], segments: u32) -> TriMesh {
    let on_axis = |p: &Vec2| p.x == 0.0;
    let mut mesh = TriMesh::default();
    let columns: Vec<Vec<u32>> = profile
        .iter()
        .map(|p| {
            let first = mesh.positions.len() as u32;
            let turns = if on_axis(p) { 1 } else { segments };
            mesh.positions.extend((0..turns).map(|s| {
                let (sin, cos) = (s as f32 / segments as f32 * TAU).sin_cos();
                Vec3::new(p.y, p.x * cos, p.x * sin)
            }));
            (0..segments).map(|s| first + s % turns).collect()
        })
        .collect();
    let closed = !on_axis(&profile[0]);
    for k in 0..profile.len() - usize::from(!closed) {
        let (a, b) = (&columns[k], &columns[(k + 1) % columns.len()]);
        for s in 0..segments as usize {
            let e = (s + 1) % segments as usize;
            let quad = split_quad(&mesh.positions, [a[s], a[e], b[e], b[s]]);
            mesh.triangles.extend(quad.into_iter().filter(|t| t[0] != t[1] && t[1] != t[2] && t[2] != t[0]));
        }
    }
    outward(mesh)
}

/// Section d'aile : contour fermé de corde 1, du bord de fuite au bord d'attaque par l'extrados, retour par l'intrados.
pub(crate) struct Foil(Vec<Vec2>);

impl Foil {
    /// Profil NACA à quatre chiffres, bord de fuite fermé, `n` intervalles par face resserrés aux deux bords.
    pub fn naca(digits: u32, n: usize) -> Self {
        let camber = (digits / 1000 % 10) as f32 / 100.0;
        let at = ((digits / 100 % 10) as f32 / 10.0).max(0.1);
        let thickness = (digits % 100) as f32 / 100.0;
        let point = |i: usize, side: f32| {
            let x = 0.5 * (1.0 + (PI * i as f32 / n as f32).cos());
            let half = 5.0 * thickness * (0.2969 * x.sqrt() + x * (-0.126 + x * (-0.3516 + x * (0.2843 - 0.1036 * x))));
            let ahead = if x < at { at } else { 1.0 - at };
            let base = if x < at { 0.0 } else { 1.0 - 2.0 * at };
            let (line, slope) =
                (camber / (ahead * ahead) * (base + 2.0 * at * x - x * x), 2.0 * camber / (ahead * ahead) * (at - x));
            let normal = Vec2::new(-slope, 1.0).normalize();
            let half = if i == 0 { 0.0 } else { half };
            Vec2::new(x, line) + normal * (side * half)
        };
        Self((0..=n).map(|i| point(i, 1.0)).chain((1..n).rev().map(|i| point(i, -1.0))).collect())
    }

    /// Section placée dans l'espace : bord d'attaque en `nose`, corde selon +X, épaisseur selon `up` multipliée par `fat`.
    pub fn ring(&self, nose: Vec3, chord: f32, up: Vec3, fat: f32) -> Vec<Vec3> {
        self.0.iter().map(|p| nose + (Vec3::X * p.x + up * (p.y * fat)) * chord).collect()
    }
}

/// Section superelliptique dans le plan x = cste : demi-largeur, bas, haut, exposant (2 = ellipse, plus = plus carré).
pub(crate) fn superellipse(x: f32, half_width: f32, bottom: f32, top: f32, exponent: f32, n: usize) -> Vec<Vec3> {
    let (middle, half_height) = (0.5 * (bottom + top), 0.5 * (top - bottom));
    (0..n)
        .map(|i| {
            let (sin, cos) = (i as f32 / n as f32 * TAU).sin_cos();
            // rayon polaire de |y|^e + |z|^e = 1 : points répartis selon l'angle, sans entassement aux coins
            let r = (sin.abs().powf(exponent) + cos.abs().powf(exponent)).powf(-1.0 / exponent);
            Vec3::new(x, half_width * r * cos, middle + half_height * r * sin)
        })
        .collect()
}

/// Courbe lisse passant par les lignes `[x, valeurs...]`, triées par x croissant (Hermite, pentes paraboliques).
pub(crate) fn curve<const N: usize>(table: &[[f32; N]], x: f32) -> [f32; N] {
    let last = table.len() - 1;
    let i = table.partition_point(|row| row[0] <= x).clamp(1, last) - 1;
    let slope = |j: usize, c: usize| {
        let secant = |j: usize| (table[j + 1][c] - table[j][c]) / (table[j + 1][0] - table[j][0]);
        if j == 0 || j == last {
            return secant(j.min(last - 1));
        }
        let (before, after) = (table[j][0] - table[j - 1][0], table[j + 1][0] - table[j][0]);
        (secant(j - 1) * after + secant(j) * before) / (before + after)
    };
    let step = table[i + 1][0] - table[i][0];
    let t = ((x - table[i][0]) / step).clamp(0.0, 1.0);
    let (t2, t3) = (t * t, t * t * t);
    std::array::from_fn(|c| {
        (2.0 * t3 - 3.0 * t2 + 1.0) * table[i][c]
            + (t3 - 2.0 * t2 + t) * step * slope(i, c)
            + (3.0 * t2 - 2.0 * t3) * table[i + 1][c]
            + (t3 - t2) * step * slope(i + 1, c)
    })
}

/// `n + 1` abscisses de `a` à `b`, resserrées à une extrémité (`ease` > 1 : près de `a`).
pub(crate) fn spaced(a: f32, b: f32, n: usize, ease: f32) -> impl Iterator<Item = f32> {
    (0..=n).map(move |i| a + (b - a) * (i as f32 / n as f32).powf(ease))
}
