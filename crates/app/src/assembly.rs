//! Réunit plusieurs pièces en un seul modèle, chacune à sa place.

use aero_geom::{Aabb, TriMesh, load_mesh};
use anyhow::{Context, Result, bail, ensure};
use glam::{Affine3A, EulerRot, Quat, Vec3};
use std::path::PathBuf;

/// Une pièce et sa place, dans les unités du fichier : rotation autour de X, puis Y, puis Z, puis translation, puis symétrie.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Part {
    pub path: PathBuf,
    pub offset: Vec3,
    /// Degrés
    pub turn: Vec3,
    /// Image miroir par rapport au plan `axe = 0` (0 = x, 1 = y, 2 = z)
    pub mirror: Option<usize>,
}

impl Part {
    /// Lit `piece.stl`, `piece.stl@x,y,z` ou `piece.stl@x,y,z,rx,ry,rz`, suivi au besoin de `~x`, `~y` ou `~z`.
    pub fn parse(text: &str) -> Result<Self> {
        let (rest, mirror) = match text.rsplit_once('~') {
            Some((r, axis @ ("x" | "y" | "z"))) => (r, "xyz".find(axis)),
            _ => (text, None),
        };
        let mut part = Self { path: rest.into(), mirror, ..Self::default() };
        if let Some((path, place)) = rest.rsplit_once('@')
            && let Ok(n) = place.split(',').map(|v| v.trim().parse::<f32>()).collect::<Result<Vec<_>, _>>()
        {
            part.path = path.into();
            (part.offset, part.turn) = match n[..] {
                [x, y, z] => (Vec3::new(x, y, z), Vec3::ZERO),
                [x, y, z, a, b, c] => (Vec3::new(x, y, z), Vec3::new(a, b, c)),
                _ => bail!("« {text} » : la place d'une pièce s'écrit @x,y,z ou @x,y,z,rx,ry,rz."),
            };
            ensure!(n.iter().all(|v| v.is_finite()), "« {text} » : position illisible.");
        }
        Ok(part)
    }

    fn matrix(&self) -> Affine3A {
        let r = self.turn * std::f32::consts::PI / 180.0;
        // XYZEx de glam applique X en premier, autour des axes fixes du fichier
        let placed = Affine3A::from_rotation_translation(Quat::from_euler(EulerRot::XYZEx, r.x, r.y, r.z), self.offset);
        let flip = self.mirror.map_or(Vec3::ONE, |a| {
            let mut s = Vec3::ONE;
            s[a] = -1.0;
            s
        });
        Affine3A::from_scale(flip) * placed
    }
}

pub struct Assembly {
    pub mesh: TriMesh,
    pub warnings: Vec<String>,
}

pub fn assemble(parts: &[Part]) -> Result<Assembly> {
    ensure!(!parts.is_empty(), "Aucune pièce à assembler.");
    let mut mesh = TriMesh::default();
    let (mut boxes, mut warnings) = (Vec::new(), Vec::new());
    for part in parts {
        let loaded = load_mesh(&part.path)?;
        let placed = loaded.mesh.transformed(&part.matrix());
        ensure!(!placed.is_empty(), "« {} » ne contient aucune surface exploitable.", loaded.name);
        warnings.extend(loaded.warnings.iter().map(|w| format!("{} : {w}", loaded.name)));
        boxes.push(placed.aabb());
        mesh.append(&placed);
    }
    if laid_out_for_printing(parts, &boxes) {
        warnings.push(
            "Les pièces sont toutes posées à plat au même endroit : elles sont orientées pour l'impression, pas à leur place dans \
             l'objet. Donne leur position (piece.stl@x,y,z,rx,ry,rz) ou exporte l'assemblage depuis le logiciel de CAO."
                .into(),
        );
    }
    let groups = separate_groups(&boxes, 0.005 * mesh.aabb().diagonal());
    if groups > 1 {
        warnings.push(format!("L'assemblage est en {groups} morceaux qui ne se touchent pas : vérifie la position des pièces."));
    }
    Ok(Assembly { mesh, warnings })
}

/// Des pièces centrées sur l'origine et posées sur z = 0 viennent d'un plateau d'imprimante.
fn laid_out_for_printing(parts: &[Part], boxes: &[Aabb]) -> bool {
    let flat = |b: &Aabb| {
        let (c, s) = (b.center(), b.size());
        b.min.z.abs() < 0.01 * s.max_element() && c.x.abs() < 0.05 * s.x && c.y.abs() < 0.05 * s.y
    };
    let as_is = parts.iter().all(|p| p.offset == Vec3::ZERO && p.turn == Vec3::ZERO && p.mirror.is_none());
    parts.len() > 2 && as_is && boxes.iter().filter(|b| flat(b)).count() * 5 > parts.len() * 4
}

/// Nombre de paquets de pièces dont les boîtes englobantes ne se touchent pas.
fn separate_groups(boxes: &[Aabb], gap: f32) -> usize {
    let touch = |a: &Aabb, b: &Aabb| (a.expanded(gap).min.cmple(b.max) & b.min.cmple(a.expanded(gap).max)).all();
    let mut left: Vec<usize> = (0..boxes.len()).collect();
    let mut groups = 0;
    while let Some(first) = left.pop() {
        groups += 1;
        let mut front = vec![first];
        while let Some(i) = front.pop() {
            let (near, far): (Vec<_>, Vec<_>) = left.iter().partition(|&&j| touch(&boxes[i], &boxes[j]));
            front.extend(near);
            left = far;
        }
    }
    groups
}

/// Commande `aerolab assembler` : écrit le modèle réuni et résume ce qu'il contient.
pub fn run(out: &std::path::Path, parts: &[Part]) -> Result<String> {
    let a = assemble(parts)?;
    let mut bytes = Vec::new();
    aero_geom::write_stl_binary(&a.mesh, &mut bytes)?;
    std::fs::write(out, bytes).with_context(|| format!("impossible d'écrire {}", out.display()))?;
    let s = a.mesh.aabb().size();
    let mut text = format!(
        "{} pièces réunies dans {} : {} triangles, {:.1} × {:.1} × {:.1} (unités du fichier)",
        parts.len(),
        out.display(),
        a.mesh.triangles.len(),
        s.x,
        s.y,
        s.z
    );
    for w in &a.warnings {
        text += &format!("\nÀ savoir : {w}");
    }
    Ok(text)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn placement_syntax() {
        let p = Part::parse("dossier/aile @2.stl@10,-5,0,0,90,0~y").unwrap();
        assert_eq!(p.path, PathBuf::from("dossier/aile @2.stl"));
        assert_eq!((p.offset, p.turn, p.mirror), (Vec3::new(10.0, -5.0, 0.0), Vec3::new(0.0, 90.0, 0.0), Some(1)));
        assert_eq!(Part::parse("~/a@b.stl").unwrap().path, PathBuf::from("~/a@b.stl"));
        assert!(Part::parse("a.stl@1,2").is_err());
    }

    #[test]
    fn rotation_then_translation_then_mirror() {
        let p = Part { offset: Vec3::new(0.0, 5.0, 0.0), turn: Vec3::new(0.0, 0.0, 90.0), mirror: Some(1), ..Part::default() };
        // (1,0,0) tourne vers +Y, avance à (0,6,0), puis passe de l'autre côté du plan y = 0
        assert!(p.matrix().transform_point3(Vec3::X).distance(Vec3::new(0.0, -6.0, 0.0)) < 1e-5);
    }

    #[test]
    fn parts_are_joined_and_layout_problems_reported() {
        let dir = std::env::temp_dir().join(format!("aerolab-assemblage-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let cube = aero_geom::samples::cuboid(Vec3::splat(10.0)).transformed(&Affine3A::from_translation(Vec3::Z * 5.0));
        let paths: Vec<PathBuf> = (0..3).map(|i| dir.join(format!("p{i}.stl"))).collect();
        for p in &paths {
            aero_geom::write_stl_binary(&cube, &mut std::fs::File::create(p).unwrap()).unwrap();
        }
        let raw: Vec<Part> = paths.iter().map(|p| Part { path: p.clone(), ..Part::default() }).collect();
        assert!(assemble(&raw).unwrap().warnings.iter().any(|w| w.contains("impression")));
        let mut placed = raw.clone();
        (placed[1].offset.x, placed[2].offset.x) = (10.0, 50.0);
        let a = assemble(&placed).unwrap();
        assert_eq!(a.mesh.aabb().size().x, 60.0);
        assert!(a.warnings.iter().any(|w| w.contains("2 morceaux")), "{:?}", a.warnings);
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
