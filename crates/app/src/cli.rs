//! Ligne de commande : les mêmes calculs, sans fenêtre.

use crate::assembly::Part;
use crate::diagnostic::{Finding, Inputs, Level, diagnose};
use crate::engine::Reinforcement;
use crate::engine::*;
use crate::export;
use crate::format as f;
use crate::placement::{Axis, LengthUnit, Pose};
use crate::report::{Figure, Report, StructView};
use aero_cfd::{BoundaryLayer, Gpu, Ground, Quality, SimState, VisMode};
use aero_fem::material_library;
use aero_geom::Progress;
use aero_geom::samples::Sample;
use aero_render::{Camera, Renderer, SurfaceColor, ViewSettings};
use anyhow::{Context, Result, anyhow, bail, ensure};
use serde_json::{Value, json};
use std::io::Write as _;
use std::path::PathBuf;
use std::sync::Arc;

pub const HELP: &str = "\
AéroLab : soufflerie numérique et calcul de contraintes pour un objet 3D.

  aerolab [OBJET] [options]       ouvre la fenêtre, avec l'objet et les réglages donnés
  aerolab essais OBJET [options]  fait tous les essais et range les résultats dans un dossier
  aerolab piece OBJET [options]   banc d'essai d'une pièce : appui, poussée, torsion, chute, bascule, soleil, impression
  aerolab assembler SORTIE.stl PIÈCE...
                                  réunit plusieurs pièces en un seul modèle
  aerolab calc OBJET [options]    calcule sans fenêtre
  aerolab exemples                liste les modèles fournis
  aerolab materiaux               liste les matériaux

OBJET est un fichier .stl ou .obj, ou un modèle fourni (avion, aile, voiture, fusee, drone, sphere, cube).

Objet
  --unite mm|cm|m|pouces          unité du fichier (devinée sinon)
  --longueur M                    plus grande dimension voulue, en mètres
  --tourner AXES                  quarts de tour, dans l'ordre : x, y, z (ex. zz fait un demi-tour à plat)
  --incidence, --derapage, --roulis DEGRÉS
  --hauteur M                     distance au sol du point le plus bas
  --masse KG                      masse réelle, tout compris (sinon : celle de la matière)
  --cg MM                         distance du centre de gravité au nez (sinon : milieu du volume)

Air
  --vitesse M/S                   20 par défaut
  --vitesse-max M/S               vitesse la plus élevée prévue, pour les efforts maximaux (sinon : 1,5 fois)
  --altitude M                    0 par défaut
  --eau                           eau douce au lieu de l'air
  --sol aucun|fixe|route
  --qualite apercu|normal|fin|tresfin
  --couche-limite auto|lisse|agitee
  --surface auto|face|dessus|M²   surface de référence de Cx et Cz
  --polaire DE:À:PAS              balaie l'incidence (ex. -4:16:2)

Structure
  --contraintes                   calcule aussi les contraintes
  --materiau NOM                  début du nom suffit (voir aerolab materiaux)
  --peau MM  --remplissage %      objet creux
  --renfort FICHIER.stl           longeron ou tube noyé dans l'objet, à sa place (peut se répéter)
  --materiau-renfort NOM          sa matière, tube carbone par défaut
  --fixation vol|base
  --finesse rapide|normal|fin
  --facteur-charge N              multiplie le poids

Banc d'essai (aerolab piece)
  --force N                       effort appliqué, 100 par défaut (10 N = 1 kg)
  --couches x|y|z                 axe d'empilement des couches d'impression, z par défaut
  --couleur clair|sombre          pour l'échauffement au soleil

Assemblage
  Une pièce s'écrit piece.stl, piece.stl@x,y,z ou piece.stl@x,y,z,rx,ry,rz (unités du fichier, degrés ;
  rotations autour de X, puis Y, puis Z, avant le déplacement). Ajouter ~x, ~y ou ~z pour l'image miroir.

Fenêtre
  --lancer                        démarre la soufflerie, puis les contraintes si --contraintes est donné

Sorties
  --dossier D                     dossier de la commande essais (sinon : nom de l'objet)
  --images D                      images de la pression, de l'écoulement et des contraintes
  --json F  --csv F  --image F.png  --rapport F.html  --vtk F.vtk
  --silencieux                    n'affiche pas l'avancement

Code de sortie : 0 réussi, 1 calcul impossible, 2 commande mal écrite.";

#[derive(Debug, PartialEq)]
pub enum Command {
    Window(Option<Box<Options>>),
    Calc(Box<Options>),
    Piece(Box<Options>),
    Assemble(PathBuf, Vec<Part>),
    Print(String),
}

#[derive(Debug, PartialEq)]
pub struct Options {
    pub origin: Origin,
    pub unit: Option<LengthUnit>,
    pub length: Option<f64>,
    pub turns: Vec<Axis>,
    pub pitch: Option<f64>,
    pub yaw: f64,
    pub roll: f64,
    pub height: Option<f64>,
    pub speed: Option<f64>,
    pub ground: Option<Ground>,
    pub air: AirSettings,
    pub area_mode: AreaMode,
    pub custom_area: f64,
    pub polar: Option<PolarSettings>,
    pub stress: bool,
    pub material: Option<String>,
    pub thickness: Option<f64>,
    pub infill: Option<f64>,
    pub attachment: Attachment,
    pub detail: Detail,
    pub load_factor: f64,
    pub json: Option<PathBuf>,
    pub csv: Option<PathBuf>,
    pub image: Option<PathBuf>,
    pub report: Option<PathBuf>,
    pub vtk: Option<PathBuf>,
    pub images: Option<PathBuf>,
    pub folder: Option<PathBuf>,
    pub launch: bool,
    pub mass: Option<f64>,
    /// Pièces d'une autre matière noyées dans l'objet, et leur matière
    pub inserts: Vec<PathBuf>,
    pub insert_material: Option<String>,
    /// Banc d'essai de pièce : effort appliqué (N), axe d'empilement des couches, couleur sombre ou claire
    pub force: Option<f64>,
    pub layers: Option<usize>,
    pub dark: Option<bool>,
    pub top_speed: Option<f64>,
    pub quiet: bool,
}

impl Options {
    pub fn new(origin: Origin) -> Self {
        Self {
            origin,
            unit: None,
            length: None,
            turns: Vec::new(),
            pitch: None,
            yaw: 0.0,
            roll: 0.0,
            height: None,
            speed: None,
            ground: None,
            air: AirSettings::default(),
            area_mode: AreaMode::Auto,
            custom_area: 0.0,
            polar: None,
            stress: false,
            material: None,
            thickness: None,
            infill: None,
            attachment: Attachment::Free,
            detail: Detail::Normal,
            load_factor: 1.0,
            json: None,
            csv: None,
            image: None,
            report: None,
            vtk: None,
            images: None,
            folder: None,
            launch: false,
            mass: None,
            inserts: Vec::new(),
            insert_material: None,
            force: None,
            layers: None,
            dark: None,
            top_speed: None,
            quiet: false,
        }
    }
}

impl Options {
    /// Commande `essais` : air, contraintes et, pour un objet qui vole, balayage d'incidence ; tout est rangé dans un dossier.
    fn all_tests(&mut self, object: &str) {
        let name = std::path::Path::new(object).file_stem().map_or("objet".into(), |n| n.to_string_lossy());
        let folder = self.folder.get_or_insert_with(|| format!("{name}-essais").into()).clone();
        self.stress = true;
        let on_ground = self.ground.is_some_and(|g| g != Ground::None) || self.origin == Origin::Sample(Sample::Car);
        if self.polar.is_none() && !on_ground {
            self.polar = Some(PolarSettings { from: -4.0, to: 12.0, step: 4.0, quality: Quality::Preview });
        }
        self.json.get_or_insert_with(|| folder.join("resultats.json"));
        self.csv.get_or_insert_with(|| folder.join("efforts.csv"));
        self.report.get_or_insert_with(|| folder.join("rapport.html"));
        self.images.get_or_insert(folder);
    }

    /// Position de l'objet et réglages de l'air : ce qui est demandé, sinon ce qui est conseillé pour le modèle.
    pub fn placement(&self, model: &Model) -> (Pose, AirSettings) {
        let hints = model.hints;
        let mut air = self.air.clone();
        air.speed = self.speed.or(hints.map(|h| h.speed)).unwrap_or(20.0);
        air.ground = self.ground.unwrap_or(if hints.is_some_and(|h| h.on_ground) { Ground::Moving } else { Ground::None });
        let scale = match (self.length, self.unit) {
            (Some(l), _) => l / model.longest(),
            (None, Some(u)) if !matches!(model.origin, Origin::Sample(_)) => u.metres(),
            _ => model.default_scale(),
        };
        let pitch = self.pitch.or(hints.map(|h| h.pitch_deg)).unwrap_or(0.0);
        let mut pose = Pose { roll: self.roll, yaw: self.yaw, pitch, ..Pose::new(scale) };
        self.turns.iter().for_each(|a| pose.quarter_turn(*a));
        let default_height = if air.ground == Ground::None { 0.25 * model.longest() * scale } else { 0.0 };
        pose.set_height(&model.source, self.height.unwrap_or(default_height));
        (pose, air)
    }

    /// Charge les renforts donnés par `--renfort`.
    pub fn reinforcements(&self, model: &Model) -> Result<Vec<Reinforcement>> {
        let material = find_material(Some(self.insert_material.as_deref().unwrap_or("Tube carbone")))?;
        self.inserts.iter().map(|p| Reinforcement::load(p, model, material.clone())).collect()
    }

    pub fn structure(&self) -> Result<StructSettings> {
        let mut s = StructSettings::new(find_material(self.material.as_deref())?);
        s.shell = self.thickness.is_some() || self.infill.is_some();
        s.thickness = self.thickness.unwrap_or(s.thickness);
        s.infill = self.infill.unwrap_or(s.infill);
        s.attachment = self.attachment;
        s.detail = self.detail;
        Ok(s)
    }
}

/// Minuscules sans accents, pour comparer ce qui est tapé.
fn plain(s: &str) -> String {
    s.trim()
        .to_lowercase()
        .chars()
        .map(|c| match c {
            'é' | 'è' | 'ê' | 'ë' => 'e',
            'à' | 'â' => 'a',
            'î' | 'ï' => 'i',
            'ô' => 'o',
            'û' | 'ù' | 'ü' => 'u',
            'ç' => 'c',
            c => c,
        })
        .collect()
}

fn origin(text: &str) -> Origin {
    let names: [(&[&str], Sample); 7] = [
        (&["avion", "airplane"], Sample::Airplane),
        (&["aile", "wing"], Sample::Wing),
        (&["voiture", "car"], Sample::Car),
        (&["fusee", "rocket"], Sample::Rocket),
        (&["drone"], Sample::Drone),
        (&["sphere"], Sample::Sphere),
        (&["cube"], Sample::Cube),
    ];
    let name = plain(text);
    match names.iter().find(|(n, _)| n.contains(&name.as_str())) {
        Some((_, s)) if !std::path::Path::new(text).exists() => Origin::Sample(*s),
        _ => Origin::File(PathBuf::from(text)),
    }
}

fn pick<T: Copy>(option: &str, value: &str, choices: &[(&str, T)]) -> Result<T> {
    let v = plain(value);
    choices.iter().find(|c| c.0 == v).map(|c| c.1).ok_or_else(|| {
        let list: Vec<_> = choices.iter().map(|c| c.0).collect();
        anyhow!("{option} : « {value} » n'est pas possible. Choix : {}.", list.join(", "))
    })
}

fn number(option: &str, value: &str, lo: f64, hi: f64) -> Result<f64> {
    let v = f::parse(value).ok_or_else(|| anyhow!("{option} : « {value} » n'est pas un nombre."))?;
    ensure!((lo..=hi).contains(&v), "{option} : {value} est hors limites (de {lo} à {hi}).");
    Ok(v)
}

pub fn parse(args: &[String]) -> Result<Command> {
    let Some(first) = args.first() else { return Ok(Command::Window(None)) };
    if args.iter().any(|a| matches!(a.as_str(), "--help" | "-h" | "--aide")) || first == "aide" {
        return Ok(Command::Print(HELP.into()));
    }
    Ok(match first.as_str() {
        "--version" | "-V" => Command::Print(format!("aerolab {}", env!("CARGO_PKG_VERSION"))),
        "exemples" => {
            let lines: Vec<_> = Sample::ALL.iter().map(|s| format!("{} : {}", s.label(), s.description())).collect();
            Command::Print(lines.join("\n"))
        }
        "materiaux" | "matériaux" => {
            let line = |m: &aero_fem::Material| {
                format!(
                    "{} : rigidité {}, limite {}, {} kg/m³",
                    m.name,
                    f::si(m.young, "Pa"),
                    f::si(m.yield_strength, "Pa"),
                    f::num(m.density, 0)
                )
            };
            Command::Print(material_library().iter().map(line).collect::<Vec<_>>().join("\n"))
        }
        "assembler" => {
            let [_, out, parts @ ..] = args else {
                bail!("Il manque le fichier à écrire : aerolab assembler SORTIE.stl PIÈCE...")
            };
            ensure!(!parts.is_empty(), "Il manque les pièces : aerolab assembler {out} PIÈCE...");
            Command::Assemble(out.into(), parts.iter().map(|p| Part::parse(p)).collect::<Result<_>>()?)
        }
        "calc" | "essais" | "piece" | "pièce" => {
            ensure!(args.get(1).is_some_and(|a| !a.starts_with("--")), "Il manque l'objet : aerolab {first} FICHIER.stl");
            let mut o = options(&args[1..])?;
            if first == "essais" {
                o.all_tests(&args[1]);
            }
            if first.starts_with("pi") { Command::Piece(Box::new(o)) } else { Command::Calc(Box::new(o)) }
        }
        // lancé par le Finder
        a if a.starts_with("-psn") => Command::Window(None),
        a if a.starts_with('-') => bail!("Option inconnue : {a}"),
        _ => Command::Window(Some(Box::new(options(args)?))),
    })
}

/// Lit l'objet (un fichier, un modèle fourni, ou plusieurs pièces déjà à leur place) puis ses options.
fn options(args: &[String]) -> Result<Options> {
    let (objects, args) = args.split_at(args.iter().position(|a| a.starts_with("--")).unwrap_or(args.len()));
    let mut o = Options::new(match objects {
        [one] => origin(one),
        many => Origin::Parts(many.iter().map(PathBuf::from).collect()),
    });
    let mut it = args.iter();
    while let Some(raw) = it.next() {
        let (key, inline) = raw.split_once('=').map_or((raw.as_str(), None), |(k, v)| (k, Some(v.to_string())));
        let mut value = || inline.clone().or_else(|| it.next().cloned()).ok_or_else(|| anyhow!("{key} attend une valeur."));
        match key {
            "--unite" | "--unité" => {
                let units = [
                    ("mm", LengthUnit::Millimetre),
                    ("cm", LengthUnit::Centimetre),
                    ("m", LengthUnit::Metre),
                    ("pouces", LengthUnit::Inch),
                ];
                o.unit = Some(pick(key, &value()?, &units)?);
            }
            "--longueur" => o.length = Some(number(key, &value()?, 1e-6, 1e5)?),
            "--tourner" => {
                for c in plain(&value()?).chars().filter(|c| !",; ".contains(*c)) {
                    o.turns.push(pick(key, &c.to_string(), &[("x", Axis::X), ("y", Axis::Y), ("z", Axis::Z)])?);
                }
            }
            "--incidence" => o.pitch = Some(number(key, &value()?, -180.0, 180.0)?),
            "--derapage" | "--dérapage" => o.yaw = number(key, &value()?, -180.0, 180.0)?,
            "--roulis" => o.roll = number(key, &value()?, -180.0, 180.0)?,
            "--hauteur" => o.height = Some(number(key, &value()?, 0.0, 1e6)?),
            "--vitesse" => o.speed = Some(number(key, &value()?, 1e-3, 1000.0)?),
            "--altitude" => o.air.altitude = number(key, &value()?, 0.0, 20_000.0)?,
            "--cg" => o.air.cg = Some(number(key, &value()?, -1e6, 1e6)? * 1e-3),
            "--eau" => o.air.water = true,
            "--sol" => {
                let grounds =
                    [("aucun", Ground::None), ("fixe", Ground::Fixed), ("route", Ground::Moving), ("defilant", Ground::Moving)];
                o.ground = Some(pick(key, &value()?, &grounds)?);
            }
            "--qualite" | "--qualité" => {
                let q = [
                    ("apercu", Quality::Preview),
                    ("normal", Quality::Normal),
                    ("fin", Quality::Fine),
                    ("tresfin", Quality::VeryFine),
                ];
                o.air.quality = pick(key, &value()?.replace([' ', '-'], ""), &q)?;
            }
            "--couche-limite" => {
                let b = [
                    ("auto", BoundaryLayer::Auto),
                    ("lisse", BoundaryLayer::Laminar),
                    ("laminaire", BoundaryLayer::Laminar),
                    ("agitee", BoundaryLayer::Turbulent),
                    ("turbulente", BoundaryLayer::Turbulent),
                ];
                o.air.boundary_layer = pick(key, &value()?, &b)?;
            }
            "--surface" => {
                let v = value()?;
                let modes = [("auto", AreaMode::Auto), ("face", AreaMode::Frontal), ("dessus", AreaMode::Planform)];
                if f::parse(&v).is_some() {
                    o.area_mode = AreaMode::Custom;
                    o.custom_area = number(key, &v, 1e-12, 1e9)?;
                } else {
                    o.area_mode = pick(key, &v, &modes)?;
                }
            }
            "--polaire" => {
                let v = value()?;
                let n: Vec<f64> = v.split(':').map(|p| number(key, p, -90.0, 90.0)).collect::<Result<_>>()?;
                let [from, to, step] = n[..] else { bail!("--polaire s'écrit DE:À:PAS, par exemple -4:16:2.") };
                ensure!(step > 0.0, "--polaire : le pas doit être positif.");
                o.polar = Some(PolarSettings { from, to, step, quality: Quality::Preview });
            }
            "--contraintes" => o.stress = true,
            "--materiau" | "--matériau" => o.material = Some(value()?),
            "--peau" => o.thickness = Some(number(key, &value()?, 1e-3, 1e4)? * 1e-3),
            "--remplissage" => o.infill = Some(number(key, &value()?, 0.0, 100.0)? * 0.01),
            "--fixation" => o.attachment = pick(key, &value()?, &[("vol", Attachment::Free), ("base", Attachment::Base)])?,
            "--finesse" => {
                o.detail = pick(key, &value()?, &[("rapide", Detail::Quick), ("normal", Detail::Normal), ("fin", Detail::Fine)])?;
            }
            "--facteur-charge" => o.load_factor = number(key, &value()?, -100.0, 1000.0)?,
            "--json" => o.json = Some(value()?.into()),
            "--csv" => o.csv = Some(value()?.into()),
            "--image" => o.image = Some(value()?.into()),
            "--rapport" => o.report = Some(value()?.into()),
            "--vtk" => o.vtk = Some(value()?.into()),
            "--images" => o.images = Some(value()?.into()),
            "--dossier" => o.folder = Some(value()?.into()),
            "--lancer" => o.launch = true,
            "--force" => o.force = Some(number(key, &value()?, 1e-3, 1e7)?),
            "--couches" => o.layers = Some(pick(key, &value()?, &[("x", 0), ("y", 1), ("z", 2)])?),
            "--couleur" => {
                o.dark = Some(pick(key, &value()?, &[("noir", true), ("sombre", true), ("clair", false), ("blanc", false)])?)
            }
            "--renfort" => o.inserts.push(value()?.into()),
            "--materiau-renfort" => o.insert_material = Some(value()?),
            "--masse" => o.mass = Some(number(key, &value()?, 1e-6, 1e6)?),
            "--vitesse-max" => o.top_speed = Some(number(key, &value()?, 1e-3, 1000.0)?),
            "--silencieux" => o.quiet = true,
            _ => bail!("Option inconnue : {key}"),
        }
    }
    Ok(o)
}

fn find_material(name: Option<&str>) -> Result<aero_fem::Material> {
    let library = material_library();
    let wanted = plain(name.unwrap_or("PLA"));
    let found = library
        .iter()
        .find(|m| plain(&m.name).starts_with(&wanted))
        .or(library.iter().find(|m| plain(&m.name).contains(&wanted)));
    found
        .cloned()
        .ok_or_else(|| anyhow!("Matériau inconnu : {}. La liste est donnée par : aerolab materiaux", name.unwrap_or("PLA")))
}

struct Console {
    quiet: bool,
}

impl Console {
    fn line(&self, text: &str) {
        if !self.quiet {
            eprint!("\r\x1b[2K{text}");
            let _ = std::io::stderr().flush();
        }
    }
    fn end(&self) {
        if !self.quiet {
            eprint!("\r\x1b[2K");
        }
    }
}

pub fn run(o: &Options) -> Result<()> {
    let console = Console { quiet: o.quiet };
    let mut settings = o.structure()?;
    for folder in o.images.iter().chain(&o.folder) {
        std::fs::create_dir_all(folder).with_context(|| format!("impossible de créer {}", folder.display()))?;
    }
    console.line("Lecture de l'objet");
    let progress = Progress::new();
    let model = load_model(o.origin.clone(), &progress);
    console.end();
    let model = model?;
    let gpu = Gpu::headless()?;

    settings.inserts = o.reinforcements(&model)?;
    let (pose, air) = o.placement(&model);
    let areas = areas(&model.source, &pose);
    let (area, area_label) = areas.choose(o.area_mode, o.custom_area, air.ground);
    let started = std::time::Instant::now();
    let run = start_run(&gpu, &model, &pose, &air, &progress)?;
    run.handle.set_gpu_budget_ms(30.0);
    let snap = wait_converged(&run, &progress, |s| {
        let state = match s.state {
            SimState::Settling => "Le vent s'établit",
            _ => "Moyenne en cours",
        };
        console.line(&format!(
            "{state} : {} %, {} M cellules/s",
            f::num(f64::from(s.progress) * 100.0, 0),
            f::num(f64::from(s.mlups), 0)
        ));
    })?;
    let air_seconds = started.elapsed().as_secs_f64();
    let aero = aero_result(&snap, &run.info, area).context("La soufflerie n'a donné aucun effort moyen.")?;

    let mut polar = Vec::new();
    if let Some(p) = &o.polar {
        let settings = PolarSettings { quality: o.air.quality, ..*p };
        run_polar(&gpu, &model, &pose, &air, &settings, area, &progress, |point| {
            console.line(&format!("Polaire : {}", f::unit(f::trimmed(point.angle, 1), "°")));
            polar.push(point);
        })?;
    }

    let (mut structure, mut no_stress) = (None, None);
    if o.stress {
        console.line("Calcul des contraintes");
        let loads = run.handle.read_wall_loads()?;
        // un échec ici ne doit ni faire perdre la soufflerie, ni passer inaperçu
        match solve_structure(&model, &pose, &settings, Some((loads, air.speed)), &progress) {
            Ok(result) => {
                let combined = result.combined(air.speed, o.load_factor);
                let limit = result.speed_limit(o.load_factor);
                structure = Some((result, combined, limit));
            }
            Err(e) => no_stress = Some(format!("{e:#}")),
        }
    }
    console.end();

    let view = structure.as_ref().map(|(result, combined, limit)| StructView {
        result,
        combined,
        speed: air.speed,
        load_factor: o.load_factor,
        limit: Some(*limit),
    });
    let (wall, probes) = (run.handle.read_wall_loads()?, run.handle.read_probes()?);
    let mut diagnosis = diagnose(&Inputs {
        model: &model,
        info: &run.info,
        aero: &aero,
        polar: &polar,
        structure: view.as_ref(),
        wall: &wall,
        probes: &probes,
        planform: areas.planform,
        mass: o.mass,
        top_speed: o.top_speed,
    });
    if let Some(e) = &no_stress {
        diagnosis.findings.insert(0, Finding { level: Level::Fault, text: format!("Solidité inconnue. {e}"), idea: None });
    }
    print_summary(&run.info, &aero, area_label, &snap.warnings, view.as_ref(), &polar);
    diagnosis.print();
    if let Some(p) = &o.json {
        let mut value = to_json(&model, &run.info, &areas, &aero, area_label, &snap.warnings, view.as_ref(), &polar, air_seconds);
        value["diagnostic"] = diagnosis.to_json();
        write(p, serde_json::to_string_pretty(&value)?.as_bytes())?;
    }
    if let Some(p) = &o.csv {
        write(p, export::forces_csv(&snap, &run.info, area).as_bytes())?;
    }
    if let Some(p) = &o.vtk {
        export::write_vtk(p, &run.handle.read_field(VisMode::Mean)?, &run.info)?;
    }
    if o.image.is_some() || o.report.is_some() || o.images.is_some() {
        let mut studio = Studio::new(&gpu, &model, &run);
        if let Some(folder) = &o.images {
            let mut shots = vec![
                ("pression", Shot::Pressure),
                ("ecoulement", Shot::Flow),
                ("fumee", Shot::Smoke),
                ("tourbillons", Shot::Vortices),
            ];
            shots.extend(view.as_ref().map(|v| ("contraintes", Shot::Stress(v.combined))));
            for (name, shot) in shots {
                write(&folder.join(format!("{name}.png")), &export::png_bytes(&studio.shot((1600, 1000), shot)?)?)?;
            }
        }
        if let Some(p) = &o.image {
            write(p, &export::png_bytes(&studio.shot((1600, 1000), Shot::Flow)?)?)?;
        }
        if let Some(p) = &o.report {
            let mut report = Report::new(&model, &pose, pose.height(&model.source));
            report.add_air(&run.info, &aero, area_label, &snap.warnings);
            let size = (1400, 840);
            report.figures.push(Figure::new(
                "Pression de l’air sur l’objet : en rouge elle pousse, en bleu elle aspire.",
                &studio.shot(size, Shot::Pressure)?,
            )?);
            report.figures.push(Figure::new(
                "Trajet de l’air autour de l’objet, coloré selon sa vitesse.",
                &studio.shot(size, Shot::Flow)?,
            )?);
            if let Some(v) = &view {
                report.add_structure(v);
                report.figures.push(Figure::new(
                    "Contraintes dans la matière : plus c’est chaud, plus l’objet force.",
                    &studio.shot(size, Shot::Stress(v.combined))?,
                )?);
            }
            report.polar.clone_from(&polar);
            report.diagnosis = Some(diagnosis.clone());
            write(p, report.to_html().as_bytes())?;
        }
    }
    if let Some(folder) = &o.folder {
        println!("\nRésultats rangés dans {}", folder.display());
    }
    ensure!(no_stress.is_none(), "La soufflerie a abouti, mais pas le calcul de solidité : voir le premier défaut ci-dessus.");
    Ok(())
}

fn write(path: &std::path::Path, bytes: &[u8]) -> Result<()> {
    std::fs::write(path, bytes).with_context(|| format!("impossible d'écrire {}", path.display()))
}

enum Shot<'a> {
    Pressure,
    Flow,
    Smoke,
    Vortices,
    Stress(&'a aero_fem::Combined),
}

/// Images hors fenêtre.
struct Studio {
    renderer: Renderer,
    camera: Camera,
    vis: Arc<aero_cfd::VisFields>,
    size: f64,
}

impl Studio {
    fn new(gpu: &Gpu, model: &Model, run: &LiveRun) -> Self {
        let mut renderer = Renderer::new(gpu);
        renderer.set_object(Some(&model.display));
        renderer.set_transform(run.info.pose.matrix());
        renderer.set_probe_buffer(Some(run.probe_buffer.clone()));
        let mut camera = Camera::default();
        camera.frame(run.info.bounds, 1.6);
        camera.zoom(1.2, None);
        Self { renderer, camera, vis: run.handle.vis(), size: model.longest() * run.info.pose.scale }
    }
    fn shot(&mut self, size: (u32, u32), shot: Shot) -> Result<image::RgbaImage> {
        let mut s = ViewSettings {
            surface: SurfaceColor::Pressure,
            surface_range: (-1.5, 1.0),
            show_tunnel: false,
            ..Default::default()
        };
        match shot {
            Shot::Pressure => {}
            Shot::Flow => s.streamlines = Some(crate::report::FLOW_LINES),
            Shot::Smoke => s.smoke = Some(aero_render::SmokeSettings { density: 0.5, opacity: 0.7, color_by_speed: true }),
            Shot::Vortices => s.vortices = Some(aero_render::VortexSettings { threshold: 0.5, opacity: 0.8 }),
            Shot::Stress(c) => {
                self.renderer.set_vertex_scalar(&c.von_mises);
                self.renderer.set_vertex_displacement(&c.displacement);
                s.surface = SurfaceColor::Stress;
                s.surface_range = (0.0, c.max_von_mises.max(1.0));
                s.deformation = auto_amplification(f64::from(c.max_displacement), self.size) as f32;
                s.ghost = true;
            }
        }
        self.renderer.capture(size, &self.camera, &s, Some(&self.vis))
    }
}

fn print_summary(
    info: &CaseInfo,
    r: &AeroResult,
    area_label: &str,
    warnings: &[String],
    s: Option<&StructView>,
    polar: &[PolarPoint],
) {
    let line = |label: &str, value: String| println!("{label:<24}{value}");
    let (_, unit, k) = f::prefixed(r.force.length(), "N");
    let decimals = f::decimals_for(r.force.length() * k, 3);
    let force = |v: f64, ci: f64| format!("{} ± {}", f::num(v * k, decimals), f::unit(f::margin(ci * k, decimals), &unit));
    line("Vitesse", format!("{}, {}", f::unit(f::trimmed(info.flow.speed, 2), "m/s"), info.air.fluid_label()));
    line("Traînée", force(r.force.x, r.force_ci.x));
    line("Portance", force(r.force.z, r.force_ci.z));
    line("Force latérale", force(r.force.y, r.force_ci.y));
    line("Finesse", r.glide.map_or("–".into(), |g| f::sig(g, 3)));
    line("Cx, Cz, Cy", [r.coefficients.cx, r.coefficients.cz, r.coefficients.cy].map(|c| f::num(c, 4)).join("  "));
    line("Surface de référence", format!("{} ({area_label})", f::unit(f::sig(r.reference.area, 4), "m²")));
    line("Moment de tangage", f::si(r.moment.y, "N·m"));
    line("Reynolds, Mach", format!("{}  {}", crate::ui::results::reynolds(r.reynolds), f::num(r.mach, 3)));
    if let Some(v) = s {
        let c = v.combined;
        line("Contrainte maximale", f::si(f64::from(c.max_von_mises), "Pa"));
        line("Coefficient de sécurité", crate::ui::structure::safety_text(f64::from(c.safety_factor)));
        line("Flèche maximale", f::length(f64::from(c.max_displacement)));
        line("Masse", f::unit(f::sig(v.result.fem.mass, 3), "kg"));
        line("Vitesse limite", v.limit.map_or("–".into(), SpeedLimit::text));
    }
    for p in polar {
        let c = &p.coefficients;
        line(
            &format!("Incidence {}", f::unit(f::trimmed(p.angle, 1), "°")),
            format!("Cx {}  Cz {}  finesse {}", f::num(c.cx, 4), f::num(c.cz, 4), f::num(p.glide(), 2)),
        );
    }
    summarize_polar(polar).sentences.iter().for_each(|s| println!("{}", f::typo(s)));
    for w in warnings.iter().chain(s.iter().flat_map(|v| &v.result.fem.warnings)) {
        println!("Attention{}: {}", f::NNBSP, f::typo(w));
    }
}

fn v3(v: glam::DVec3) -> Value {
    json!([v.x, v.y, v.z])
}

#[expect(clippy::too_many_arguments)]
fn to_json(
    model: &Model,
    info: &CaseInfo,
    areas: &Areas,
    r: &AeroResult,
    area_label: &str,
    warnings: &[String],
    s: Option<&StructView>,
    polar: &[PolarPoint],
    seconds: f64,
) -> Value {
    let (c, e, p) = (&r.coefficients, &r.coefficients_ci, &info.pose);
    let structure = s.map(|v| {
        let (f, m) = (&v.result.fem, &v.result.settings.material);
        json!({
            "materiau": { "nom": m.name, "young_pa": m.young, "poisson": m.poisson, "densite_kg_m3": m.density,
                "limite_elasticite_pa": m.yield_strength, "rupture_pa": m.ultimate_strength },
            "remplissage": v.result.settings.fill_label(),
            "fixation": v.result.settings.attachment_label(),
            "contrainte_max_pa": v.combined.max_von_mises,
            "contrainte_max_brute_pa": v.combined.max_von_mises_raw,
            "coefficient_securite": v.combined.safety_factor,
            "fleche_max_m": v.combined.max_displacement,
            "masse_kg": f.mass,
            "centre_de_gravite_m": v3(f.center_of_mass),
            "vitesse_limite_m_s": match v.limit { Some(SpeedLimit::At(x)) => json!(x), Some(SpeedLimit::Already) => json!(0.0), _ => Value::Null },
            "elements": f.elements,
            "taille_element_m": f.element_size,
            "duree_s": f.seconds,
            "cas": f.cases.iter().map(|c| json!({
                "nom": c.name, "force_appliquee_n": v3(c.applied_force), "reaction_n": v3(c.reaction_force),
                "acceleration_m_s2": v3(c.rigid_acceleration), "residu_relatif": c.relative_residual, "iterations": c.iterations,
            })).collect::<Vec<_>>(),
            "avertissements": f.warnings,
        })
    });
    json!({
        "objet": {
            "nom": model.name,
            "triangles": model.triangles_in,
            "dimensions_m": v3(model.size.as_dvec3() * p.scale),
            "incidence_deg": p.pitch, "derapage_deg": p.yaw, "roulis_deg": p.roll,
            "surface_face_m2": areas.frontal, "surface_dessus_m2": areas.planform,
            "avertissements": model.warnings,
        },
        "air": {
            "vitesse_m_s": info.flow.speed,
            "fluide": info.flow.fluid.name,
            "densite_kg_m3": info.flow.fluid.density,
            "sol": ground_label(info.air.ground),
            "qualite": info.air.quality.label(),
            "cellules": info.cells,
            "plus_petite_cellule_m": info.finest_cell,
            "duree_s": seconds,
        },
        "aerodynamique": {
            "stable": r.settled,
            "trainee_n": r.force.x, "laterale_n": r.force.y, "portance_n": r.force.z,
            "incertitude_n": v3(r.force_ci),
            "frottement_n": v3(r.friction),
            "moment_n_m": v3(r.moment),
            "cx": c.cx, "cy": c.cy, "cz": c.cz, "cl": c.cl, "cm": c.cm, "cn": c.cn,
            "incertitude_cx": e.x, "incertitude_cy": e.y, "incertitude_cz": e.z,
            "finesse": r.glide,
            "centre_de_poussee_depuis_nez_m": r.center_of_pressure,
            "pression_dynamique_pa": r.dynamic_pressure,
            "reynolds": r.reynolds, "mach": r.mach,
            "surface_reference_m2": r.reference.area, "surface_reference": area_label,
            "longueur_reference_m": r.reference.length,
            "avertissements": warnings,
        },
        "polaire": polar.iter().map(|p| json!({
            "incidence_deg": p.angle, "cx": p.coefficients.cx, "cz": p.coefficients.cz, "cm": p.coefficients.cm,
            "finesse": Some(p.glide()).filter(|g| g.is_finite()),
        })).collect::<Vec<_>>(),
        "structure": structure,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parsed(line: &str) -> Result<Command> {
        parse(&line.split_whitespace().map(String::from).collect::<Vec<_>>())
    }

    #[test]
    fn window_and_information_commands() {
        assert_eq!(parsed("").unwrap(), Command::Window(None));
        let window = |line: &str| match parsed(line).unwrap() {
            Command::Window(Some(o)) => *o,
            other => panic!("{other:?}"),
        };
        assert_eq!(window("piece.stl").origin, Origin::File("piece.stl".into()));
        let o = window("piece.stl --vitesse 15 --incidence 4 --contraintes --lancer");
        assert!(o.launch && o.stress && o.speed == Some(15.0) && o.pitch == Some(4.0));
        assert_eq!(window("Fusée").origin, Origin::Sample(Sample::Rocket));
        assert_eq!(parsed("calc x.stl --help").unwrap(), Command::Print(HELP.into()));
    }

    #[test]
    fn a_full_calculation_line() {
        let line = "calc a.stl --vitesse 12,5 --incidence -5 --unite pouces --qualite Aperçu --sol route --tourner xzz --surface 0,25 \
                    --contraintes --peau 1,2 --remplissage=20 --fixation base --polaire -4:16:2 --json o.json --silencieux";
        let Command::Calc(o) = parsed(line).unwrap() else { panic!() };
        assert_eq!((o.speed, o.pitch, o.unit), (Some(12.5), Some(-5.0), Some(LengthUnit::Inch)));
        assert_eq!((o.air.quality, o.ground), (Quality::Preview, Some(Ground::Moving)));
        assert_eq!(o.turns, [Axis::X, Axis::Z, Axis::Z]);
        assert_eq!((o.area_mode, o.custom_area), (AreaMode::Custom, 0.25));
        assert!(o.stress && o.quiet && o.attachment == Attachment::Base);
        assert!((o.thickness.unwrap() - 1.2e-3).abs() < 1e-12 && (o.infill.unwrap() - 0.2).abs() < 1e-12);
        assert_eq!(o.polar.unwrap().angles().len(), 11);
        assert_eq!(o.json, Some("o.json".into()));
    }

    #[test]
    fn all_tests_fill_a_folder() {
        let Command::Calc(o) = parsed("essais mon/avion.stl --vitesse 15").unwrap() else { panic!() };
        assert!(o.stress && o.polar.is_some());
        assert_eq!(o.report, Some("avion-essais/rapport.html".into()));
        // un objet au sol n'a pas de polaire ; un dossier donné est respecté
        let Command::Calc(o) = parsed("essais auto.stl --sol route --dossier sortie").unwrap() else { panic!() };
        assert!(o.polar.is_none() && o.images == Some("sortie".into()));
        assert!(matches!(parsed("assembler avion.stl a.stl b.stl@1,2,3").unwrap(), Command::Assemble(_, p) if p.len() == 2));
    }

    #[test]
    fn mistakes_are_explained() {
        for (line, part) in [
            ("calc", "manque l'objet"),
            ("calc a.stl --vitesse", "attend une valeur"),
            ("calc a.stl --vitesse vite", "pas un nombre"),
            ("calc a.stl --vitesse -3", "hors limites"),
            ("calc a.stl --sol lune", "Choix"),
            ("calc a.stl --truc", "Option inconnue"),
            ("calc a.stl --polaire 1:2", "DE:À:PAS"),
            ("--truc", "Option inconnue"),
        ] {
            let e = parsed(line).unwrap_err().to_string();
            assert!(e.contains(part), "{line} -> {e}");
        }
    }
}
