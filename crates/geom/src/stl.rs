//! Lecture (STL binaire et ASCII, OBJ simple) et écriture STL.

use crate::{MeshReport, TriMesh, clean};
use anyhow::{Context, Result, bail};
use glam::Vec3;
use rayon::prelude::*;
use std::path::Path;

/// Résultat complet d'un import : maillage nettoyé, bilan, et avertissements en français pour l'interface.
#[derive(Clone, Debug)]
pub struct LoadedMesh {
    pub mesh: TriMesh,
    pub report: MeshReport,
    pub name: String,
    pub warnings: Vec<String>,
}

const HEADER: usize = 84;
const FACET: usize = 50;
const MAX_TRIANGLES: usize = 50_000_000;
/// Au-delà, les calculs d'aire en simple précision débordent : la coordonnée est forcément corrompue.
const MAX_COORDINATE: f32 = 1e12;

/// Triangles lus, trois sommets chacun, avant tout nettoyage.
type Soup = Vec<[Vec3; 3]>;

/// Charge un fichier `.stl` (binaire ou ASCII) ou `.obj`, dans les unités du fichier (aucune mise à l'échelle).
pub fn load_mesh(path: &Path) -> Result<LoadedMesh> {
    let shown = path.display();
    if path.is_dir() {
        bail!("« {shown} » est un dossier : dépose le fichier STL lui-même");
    }
    let bytes = std::fs::read(path).with_context(|| format!("impossible de lire « {shown} » : vérifie que le fichier existe"))?;
    let name = path.file_name().map_or_else(|| shown.to_string(), |n| n.to_string_lossy().into_owned());
    load_mesh_bytes(&name, &bytes)
}

/// Même chose depuis la mémoire ; `file_name` sert au format et au nom affiché.
pub fn load_mesh_bytes(file_name: &str, bytes: &[u8]) -> Result<LoadedMesh> {
    let mut warnings = Vec::new();
    let soup = read(file_name, bytes, &mut warnings)?;
    if soup.len() > MAX_TRIANGLES {
        bail!("« {file_name} » contient {} triangles : simplifie le maillage sous {MAX_TRIANGLES}", soup.len());
    }
    let usable = |t: &&[Vec3; 3]| t.iter().all(|p| p.abs().max_element() <= MAX_COORDINATE && p.is_finite());
    let positions: Vec<Vec3> = soup.par_iter().filter(usable).flat_map_iter(|t| *t).collect();
    let count = positions.len() / 3;
    if count < soup.len() {
        warnings.push(format!("{} triangle(s) ignoré(s) : coordonnées invalides", soup.len() - count));
    }
    let raw = TriMesh { positions, triangles: (0..count as u32).map(|i| [3 * i, 3 * i + 1, 3 * i + 2]).collect() };
    let (mesh, report) = clean(&raw);
    if mesh.is_empty() {
        bail!("« {file_name} » ne contient aucun triangle exploitable : exporte de nouveau l'objet en STL");
    }
    describe(&report, &mut warnings);
    let name = Path::new(file_name).file_stem().map_or_else(|| file_name.to_owned(), |s| s.to_string_lossy().into_owned());
    Ok(LoadedMesh { mesh, report, name, warnings })
}

fn describe(report: &MeshReport, warnings: &mut Vec<String>) {
    if report.open_edges > 0 {
        warnings.push(format!(
            "Le maillage a des trous ({} arêtes ouvertes) : l'intérieur est estimé, le volume et la masse sont approchés",
            report.open_edges
        ));
    }
    if report.non_manifold_edges > 0 {
        warnings.push(format!(
            "{} arête(s) partagée(s) par plus de deux triangles : des pièces se touchent ou se recouvrent",
            report.non_manifold_edges
        ));
    }
    if report.flipped_triangles > 0 {
        warnings.push(format!("{} triangle(s) à l'envers, retourné(s) vers l'extérieur", report.flipped_triangles));
    }
    if report.open_edges == 0 && !report.watertight {
        warnings.push("La surface n'a pas d'intérieur bien défini : vérifie le modèle d'origine".to_owned());
    }
}

fn read(file_name: &str, bytes: &[u8], warnings: &mut Vec<String>) -> Result<Soup> {
    if bytes.is_empty() {
        bail!("« {file_name} » est vide : exporte de nouveau l'objet en STL");
    }
    let declared = bytes.get(80..HEADER).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
    if declared.is_some_and(|n| n > 0 && bytes.len() == HEADER + FACET * n) {
        return Ok(read_binary(bytes));
    }
    if let Some(format) = foreign_format(bytes) {
        bail!("« {file_name} » est un fichier {format}, pas un maillage STL : ouvre-le dans son logiciel et exporte-le en STL");
    }
    let text = bytes.strip_prefix(b"\xEF\xBB\xBF").unwrap_or(bytes).trim_ascii_start();
    let is_obj = Path::new(file_name).extension().is_some_and(|e| e.eq_ignore_ascii_case("obj"));
    if !is_obj && starts_with(text, b"solid") && looks_like_text(text) {
        return Ok(read_ascii(text, warnings));
    }
    if is_obj || (looks_like_text(text) && lines(text).any(|l| l.starts_with(b"v ")) && lines(text).any(|l| l.starts_with(b"f ")))
    {
        return Ok(read_obj(text, warnings));
    }
    let soup = read_binary(bytes);
    if !is_plausible(&soup) {
        bail!("« {file_name} » n'est pas un maillage reconnu : dépose un fichier STL (binaire ou texte) ou OBJ");
    }
    match declared {
        Some(n) if n <= soup.len() && n > 0 => Ok(soup[..n].to_vec()),
        _ => {
            warnings.push(format!(
                "Fichier incomplet : {} triangles annoncés, {} lus. Exportez-le de nouveau si des morceaux manquent",
                declared.unwrap_or(0),
                soup.len()
            ));
            Ok(soup)
        }
    }
}

/// Nom d'un format courant reconnu à sa signature.
fn foreign_format(bytes: &[u8]) -> Option<&'static str> {
    const SIGNATURES: [(&[u8], &str); 20] = [
        (b"%PDF", "PDF"),
        (b"PK\x03\x04", "3MF ou ZIP"),
        (b"ISO-10303-21", "STEP"),
        (b"glTF", "glTF (GLB)"),
        (b"Kaydara FBX", "FBX"),
        (b"; FBX", "FBX"),
        (b"BLENDER", "Blender"),
        (b"\x28\xB5\x2F\xFD", "compressé (Zstandard, peut-être Blender)"),
        (b"\x1F\x8B", "compressé (gzip)"),
        (b"Rar!", "RAR"),
        (b"7z\xBC\xAF", "7-Zip"),
        (b"ply", "PLY"),
        (b"#VRML", "VRML"),
        (b"\xD0\xCF\x11\xE0", "SolidWorks, Inventor ou Office"),
        (b"AC10", "DWG (AutoCAD)"),
        (b"3D Geometry", "3DM (Rhino)"),
        (b"\x89PNG", "image PNG"),
        (b"\xFF\xD8\xFF", "image JPEG"),
        (b"<", "XML ou HTML (AMF, COLLADA, page web...)"),
        (b"{", "JSON (glTF ?)"),
    ];
    let text = bytes.strip_prefix(b"\xEF\xBB\xBF").unwrap_or(bytes).trim_ascii_start();
    SIGNATURES.iter().find(|(signature, _)| starts_with(text, signature)).map(|s| s.1)
}

fn starts_with(text: &[u8], prefix: &[u8]) -> bool {
    text.get(..prefix.len()).is_some_and(|t| t.eq_ignore_ascii_case(prefix))
}

/// Un STL binaire contient des octets nuls dès les premiers triangles, un fichier texte jamais.
fn looks_like_text(bytes: &[u8]) -> bool {
    !bytes[..bytes.len().min(4096)].contains(&0)
}

fn read_binary(bytes: &[u8]) -> Soup {
    let float = |b: &[u8]| f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
    let vertex = |b: &[u8]| Vec3::new(float(b), float(&b[4..]), float(&b[8..]));
    let facets = bytes.get(HEADER..).unwrap_or_default();
    facets.par_chunks_exact(FACET).map(|f| [vertex(&f[12..]), vertex(&f[24..]), vertex(&f[36..])]).collect()
}

/// Des octets quelconques lus comme nombres ont des exposants répartis au hasard ; de vraies coordonnées, non.
fn is_plausible(soup: &Soup) -> bool {
    let sample = || soup.iter().step_by(soup.len().div_ceil(1000).max(1));
    let sane = |x: f32| x == 0.0 || (1e-15..=1e9).contains(&x.abs());
    let good = sample().filter(|t| t.iter().all(|p| p.to_array().into_iter().all(sane) && !p.is_nan())).count();
    let distinct = sample().any(|t| t[0] != t[1]);
    distinct && 10 * good >= 9 * sample().count()
}

fn lines(text: &[u8]) -> impl Iterator<Item = &[u8]> {
    text.split(|&b| b == b'\n' || b == b'\r').map(|l| l.trim_ascii())
}

fn tokens(line: &[u8]) -> impl Iterator<Item = &[u8]> {
    line.split(u8::is_ascii_whitespace).filter(|t| !t.is_empty())
}

/// Nombre décimal, virgule acceptée ; NaN s'il est illisible (le triangle sera écarté et signalé).
fn number(token: Option<&[u8]>) -> f32 {
    let text = token.and_then(|t| std::str::from_utf8(t).ok()).unwrap_or("");
    text.parse().or_else(|_| text.replace(',', ".").parse()).unwrap_or(f32::NAN)
}

fn fan(polygon: &[Vec3], soup: &mut Soup) {
    soup.extend(polygon.windows(2).skip(1).map(|w| [polygon[0], w[0], w[1]]));
}

fn read_ascii(text: &[u8], warnings: &mut Vec<String>) -> Soup {
    let mut soup = Soup::new();
    let mut polygon: Vec<Vec3> = Vec::new();
    let mut incomplete = 0;
    let mut close = |polygon: &mut Vec<Vec3>| {
        incomplete += usize::from((1..3).contains(&polygon.len()));
        fan(polygon, &mut soup);
        polygon.clear();
    };
    for line in lines(text) {
        let mut words = tokens(line).peekable();
        // le nom qui suit « solid » est libre : on reprend au premier mot « facet » de la ligne
        if words.peek().is_some_and(|w| w.eq_ignore_ascii_case(b"solid") || w.eq_ignore_ascii_case(b"endsolid")) {
            while words.next_if(|w| !w.eq_ignore_ascii_case(b"facet")).is_some() {}
        }
        while let Some(word) = words.next() {
            if word.eq_ignore_ascii_case(b"vertex") {
                polygon.push(Vec3::new(number(words.next()), number(words.next()), number(words.next())));
            } else if word.eq_ignore_ascii_case(b"facet") || word.eq_ignore_ascii_case(b"endfacet") {
                close(&mut polygon);
            }
        }
    }
    close(&mut polygon);
    if incomplete > 0 {
        warnings.push(format!("{incomplete} facette(s) incomplète(s) ignorée(s) : le fichier est peut-être tronqué"));
    }
    soup
}

fn read_obj(text: &[u8], warnings: &mut Vec<String>) -> Soup {
    let mut soup = Soup::new();
    let mut vertices: Vec<Vec3> = Vec::new();
    let mut broken = 0;
    for line in lines(text) {
        let mut words = tokens(line);
        match words.next() {
            Some(b"v") => vertices.push(Vec3::new(number(words.next()), number(words.next()), number(words.next()))),
            Some(b"f") => {
                let corner = |word: &[u8]| {
                    let index: i64 = std::str::from_utf8(word).ok()?.split('/').next()?.parse().ok()?;
                    // à partir de 1, ou négatif en comptant depuis le dernier sommet lu
                    let index = if index < 0 { index + vertices.len() as i64 } else { index - 1 };
                    vertices.get(usize::try_from(index).ok()?).copied()
                };
                match words.take_while(|w| !w.starts_with(b"#")).map(corner).collect::<Option<Vec<_>>>() {
                    Some(polygon) if polygon.len() >= 3 => fan(&polygon, &mut soup),
                    _ => broken += 1,
                }
            }
            _ => {}
        }
    }
    if broken > 0 {
        warnings.push(format!("{broken} face(s) ignorée(s) : sommets manquants ou inconnus"));
    }
    soup
}

pub fn write_stl_binary(mesh: &TriMesh, out: &mut dyn std::io::Write) -> std::io::Result<()> {
    let mut bytes = Vec::with_capacity(HEADER + FACET * mesh.triangles.len());
    // ne doit pas commencer par « solid », que certains lecteurs prennent pour du texte
    bytes.extend_from_slice(b"AeroLab STL binaire");
    bytes.resize(80, 0);
    bytes.extend_from_slice(&(mesh.triangles.len() as u32).to_le_bytes());
    for i in 0..mesh.triangles.len() {
        let [a, b, c] = mesh.triangle(i);
        for v in [mesh.area_vector(i).normalize_or_zero(), a, b, c] {
            v.to_array().iter().for_each(|x| bytes.extend_from_slice(&x.to_le_bytes()));
        }
        bytes.extend_from_slice(&[0, 0]);
    }
    out.write_all(&bytes)
}
