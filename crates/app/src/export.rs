//! Fichiers de sortie : CSV (tableur français), VTK (ParaView), images.

use crate::engine::{CaseInfo, PolarPoint};
use aero_cfd::{Coefficients, FieldSnapshot, Reference, SimSnapshot};
use anyhow::{Context, Result};
use std::fmt::Write as _;
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};

/// Nom de fichier sans caractère gênant.
pub fn file_stem(name: &str) -> String {
    let base =
        name.rsplit_once('.').filter(|(_, e)| matches!(e.to_ascii_lowercase().as_str(), "stl" | "obj")).map_or(name, |p| p.0);
    let clean: String = base.chars().map(|c| if c.is_alphanumeric() || " -_".contains(c) { c } else { '-' }).collect();
    let clean = clean.trim();
    if clean.is_empty() { "objet".into() } else { clean.into() }
}

/// Virgule décimale, pour s'ouvrir directement dans un tableur en français (séparateur point-virgule).
fn cell(v: f64) -> String {
    if v.is_finite() { format!("{v:.6e}").replace('.', ",") } else { String::new() }
}

pub fn forces_csv(snap: &SimSnapshot, info: &CaseInfo, area: f64) -> String {
    let reference = Reference { area, length: info.length };
    let mut out = String::from(
        "\u{FEFF}temps (s);traînée (N);latérale (N);portance (N);roulis (N·m);tangage (N·m);lacet (N·m);Cx;Cy;Cz;Cm\n",
    );
    for s in snap.history.iter() {
        let c = Coefficients::new(&s.loads, &info.flow, &reference);
        let (f, m) = (s.loads.force, s.loads.moment);
        let row = [s.time, f.x, f.y, f.z, m.x, m.y, m.z, c.cx, c.cy, c.cz, c.cm].map(cell).join(";");
        let _ = writeln!(out, "{row}");
    }
    out
}

pub fn polar_csv(points: &[PolarPoint]) -> String {
    let mut out =
        String::from("\u{FEFF}incidence (°);Cx;Cz;Cy;Cm;finesse;traînée (N);portance (N);incertitude Cx;incertitude Cz\n");
    for p in points {
        let c = &p.coefficients;
        let row = [p.angle, c.cx, c.cz, c.cy, c.cm, p.glide(), p.force.x, p.force.z, p.ci.x, p.ci.z].map(cell).join(";");
        let _ = writeln!(out, "{row}");
    }
    out
}

/// VTK « legacy » binaire, un fichier par grille emboîtée (ParaView les superpose). Renvoie les fichiers écrits.
pub fn write_vtk(path: &Path, field: &FieldSnapshot, info: &CaseInfo) -> Result<Vec<PathBuf>> {
    let mut written = Vec::new();
    let (speed, q) = (info.flow.speed as f32, info.flow.dynamic_pressure() as f32);
    let last = field.levels.len().saturating_sub(1);
    for (i, (spec, data)) in field.levels.iter().enumerate() {
        // la grille la plus fine porte le nom demandé
        let file = if i == last {
            path.to_path_buf()
        } else {
            let stem = path.file_stem().unwrap_or_default().to_string_lossy();
            path.with_file_name(format!("{stem} (grille {}).vtk", last - i + 1))
        };
        let f = std::fs::File::create(&file).with_context(|| format!("impossible d'écrire {}", file.display()))?;
        let mut w = BufWriter::new(f);
        let (o, h, d) = (spec.origin, spec.h, spec.dims);
        write!(
            w,
            "# vtk DataFile Version 3.0\nAeroLab, vitesse (m/s) et pression (Pa)\nBINARY\nDATASET STRUCTURED_POINTS\nDIMENSIONS {} {} {}\nORIGIN {} {} {}\nSPACING {h} {h} {h}\nCELL_DATA {}\nVECTORS vitesse float\n",
            d[0] + 1,
            d[1] + 1,
            d[2] + 1,
            o.x,
            o.y,
            o.z,
            data.len()
        )?;
        for c in data {
            for v in &c[..3] {
                w.write_all(&(v * speed).to_be_bytes())?;
            }
        }
        write!(w, "\nSCALARS pression float 1\nLOOKUP_TABLE default\n")?;
        for c in data {
            w.write_all(&(c[3] * q).to_be_bytes())?;
        }
        writeln!(w)?;
        w.flush()?;
        written.push(file);
    }
    Ok(written)
}

pub fn png_bytes(image: &image::RgbaImage) -> Result<Vec<u8>> {
    let mut out = std::io::Cursor::new(Vec::new());
    // sans transparence : l'image est la même dans tous les lecteurs
    image::DynamicImage::ImageRgba8(image.clone()).to_rgb8().write_to(&mut out, image::ImageFormat::Png)?;
    Ok(out.into_inner())
}

pub fn base64(bytes: &[u8]) -> String {
    const T: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for c in bytes.chunks(3) {
        let n = u32::from(c[0]) << 16 | u32::from(*c.get(1).unwrap_or(&0)) << 8 | u32::from(*c.get(2).unwrap_or(&0));
        for i in 0..4 {
            out.push(if i <= c.len() { char::from(T[(n >> (18 - 6 * i)) as usize & 63]) } else { '=' });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn base64_reference_vectors() {
        for (raw, coded) in [("", ""), ("f", "Zg=="), ("fo", "Zm8="), ("foo", "Zm9v"), ("foobar", "Zm9vYmFy")] {
            assert_eq!(base64(raw.as_bytes()), coded);
        }
    }

    #[test]
    fn names_and_cells() {
        assert_eq!(file_stem("mon avion.STL"), "mon avion");
        assert_eq!(file_stem("a/b:c.stl"), "a-b-c");
        assert_eq!(file_stem("???"), "---");
        assert_eq!(cell(0.5), "5,000000e-1");
        assert_eq!(cell(f64::NAN), "");
    }
}
