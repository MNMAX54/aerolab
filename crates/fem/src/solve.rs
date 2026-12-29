//! Entrées, sorties et résolution.

use crate::Material;
use crate::cells::{Cells, NONE};
use crate::element::Hexa;
use crate::loads::{self, Inertia};
use crate::multigrid::Level;
use crate::recover::{self, Probe};
use crate::shape::Shape;
use crate::system::{self, Nodes, RigidBasis, Stiffness};
use aero_geom::{Bvh, Progress};
use anyhow::ensure;
use glam::{DMat3, DVec3, Vec3};
use rayon::prelude::*;
use std::time::Instant;

/// Résidu relatif auquel le gradient conjugué s'arrête.
const TOLERANCE: f64 = 1e-8;
/// Au-delà, le calcul n'a pas abouti : aucun résultat n'est rendu, un chiffre faux serait pire que rien.
const USABLE: f64 = 1e-4;

/// Comment l'objet est rempli.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Fill {
    Solid,
    /// Peau d'épaisseur `thickness` (m) comptée vers l'intérieur, et cœur rempli à `infill` (0 = creux, 1 = plein).
    Shell {
        thickness: f64,
        infill: f64,
    },
}

/// Force ponctuelle appliquée sur la surface ou dans la matière (N).
#[derive(Clone, Copy, Debug)]
pub struct PointForce {
    pub position: Vec3,
    pub force: Vec3,
}

/// Un chargement élémentaire. Les résultats étant linéaires, l'interface combine ensuite les cas avec des facteurs.
#[derive(Clone, Debug)]
pub struct LoadCase {
    pub name: String,
    /// Efforts de surface (aérodynamique : une force par triangle) ou forces ajoutées à la main.
    pub forces: Vec<PointForce>,
    /// Accélération de masse, m/s² (pesanteur : `(0, 0, -9.80665)`).
    pub body_acceleration: DVec3,
}

#[derive(Clone, Debug, PartialEq)]
pub enum FixedRegion {
    /// Tout nœud de matière à moins de `radius` de `center` est bloqué.
    Sphere { center: Vec3, radius: f32 },
    /// Tout nœud de matière sous la cote `z` est bloqué (objet posé et collé à la plateforme).
    Below { z: f32 },
}

#[derive(Clone, Debug, PartialEq)]
pub enum Supports {
    Fixed(Vec<FixedRegion>),
    /// Aucune attache : l'accélération d'ensemble équilibre les efforts (relief d'inertie), comme un avion en vol.
    FreeFlight,
}

pub struct FemInput<'a> {
    pub bvh: &'a Bvh,
    pub material: Material,
    pub fill: Fill,
    /// Seulement pour `Fill::Shell` : exposant n de la loi `E_cœur = E * infill^n` (2 = remplissage cellulaire).
    pub infill_exponent: f64,
    pub supports: Supports,
    pub cases: Vec<LoadCase>,
    /// Nombre d'éléments le long de la plus grande dimension.
    pub resolution: u32,
    /// Points de surface où l'on veut les résultats (sommets du maillage d'affichage).
    pub samples: &'a [Vec3],
}

#[derive(Clone, Debug)]
pub struct CaseResult {
    pub name: String,
    /// Déplacement en chaque point demandé, m
    pub displacement: Vec<[f32; 3]>,
    /// Contraintes `[xx, yy, zz, xy, yz, zx]` en chaque point demandé, Pa
    pub stress: Vec<[f32; 6]>,
    /// Résultante appliquée (forces + masse) et réaction des appuis ; leur somme doit être nulle.
    pub applied_force: DVec3,
    pub reaction_force: DVec3,
    /// Relief d'inertie : accélération linéaire et angulaire d'ensemble (nulles si l'objet est fixé).
    pub rigid_acceleration: DVec3,
    pub rigid_angular_acceleration: DVec3,
    pub iterations: usize,
    pub relative_residual: f64,
}

#[derive(Clone, Debug)]
pub struct FemResult {
    pub cases: Vec<CaseResult>,
    pub mass: f64,
    pub center_of_mass: DVec3,
    /// Autour du centre de gravité, kg·m²
    pub inertia: DMat3,
    pub elements: usize,
    pub nodes: usize,
    /// Côté d'un élément, m
    pub element_size: f64,
    /// Pour chaque point demandé : trop près d'un appui ou d'une force ponctuelle pour que le maximum soit significatif, ou
    /// situé sur un morceau ignoré. Une force compte comme ponctuelle si, dans son cas, sa cellule reçoit plus de 5 % de la
    /// somme des intensités ou plus de 25 fois la moyenne des cellules chargées ; une pression répartie n'en déclenche pas.
    pub singular: Vec<bool>,
    /// Remarques en français (morceaux non attachés ignorés, épaisseur trop fine pour la grille...).
    pub warnings: Vec<String>,
    pub seconds: f64,
}

/// Résout tous les cas de charge sur la même grille.
pub fn solve(input: &FemInput, progress: &Progress) -> anyhow::Result<FemResult> {
    solve_shape(input.bvh, input, progress)
}

/// Pièce d'une autre matière noyée dans l'objet : longeron, tube, tige. Elle doit aussi faire partie du maillage principal.
/// Les contraintes rendues restent celles de la matière principale.
pub struct Insert<'a> {
    pub bvh: &'a Bvh,
    pub material: &'a Material,
}

/// Comme [`solve`], avec des renforts d'une autre matière, supposés collés.
pub fn solve_with_inserts(input: &FemInput, inserts: &[Insert], progress: &Progress) -> anyhow::Result<FemResult> {
    rayon::scope(|_| run(input.bvh, input, inserts, progress))
}

/// Comme [`solve`], sur une géométrie quelconque ; `input.bvh` n'est pas lu.
pub fn solve_shape(shape: &dyn Shape, input: &FemInput, progress: &Progress) -> anyhow::Result<FemResult> {
    // depuis un fil de rayon, les milliers de petites boucles parallèles du solveur s'enchaînent sans réveil inutile
    rayon::scope(|_| run(shape, input, &[], progress))
}

fn run(shape: &dyn Shape, input: &FemInput, inserts: &[Insert], progress: &Progress) -> anyhow::Result<FemResult> {
    let clock = Instant::now();
    check_input(shape, input)?;
    let mut warnings = Vec::new();

    progress.stage("Découpage de la matière en éléments");
    let base = &input.material;
    let ratio = |i: &Insert| (i.material.young / base.young, i.material.density / base.density);
    let inserts: Vec<(&dyn Shape, f64, f64)> = inserts.iter().map(|i| (i.bvh as &dyn Shape, ratio(i).0, ratio(i).1)).collect();
    let mut cells = Cells::reinforced(shape, &inserts, input.fill, input.infill_exponent, input.resolution, progress)?;
    ensure!(
        cells.len() > 0,
        "Aucune matière trouvée dans l'objet : vérifie que le maillage est fermé, ou augmente la résolution."
    );
    warn_thin(&cells, input.fill, &mut warnings);
    keep_supported(&mut cells, &input.supports, &mut warnings)?;
    let nodes = Nodes::new(&cells);
    let fixed = fixed_nodes(&cells, &nodes, &input.supports);
    let inertia = loads::inertia(&cells, input.material.density);
    progress.set(0.15);
    progress.check()?;

    progress.stage("Assemblage de la raideur");
    let hexa = Hexa::new(input.material.poisson);
    let stiffness = Stiffness::new(hexa, input.material.young, cells.grid.h);
    let mut count = 0;
    let free: Vec<u32> = fixed
        .iter()
        .map(|&f| {
            count += u32::from(!f);
            if f { NONE } else { count - 1 }
        })
        .collect();
    ensure!(count > 0, "Tout l'objet est bloqué par les attaches : réduisez-les.");
    let matrix = system::assemble(&cells, &nodes, &free, &stiffness);
    progress.set(0.3);
    progress.check()?;

    progress.stage("Préparation du solveur");
    let center = cells.grid.to_cells(inertia.center);
    let modes: Vec<_> =
        (0..nodes.len()).filter(|&n| !fixed[n]).map(|n| system::rigid_modes(nodes.position(&cells, n) - center)).collect();
    let rigid = (input.supports == Supports::FreeFlight).then(|| RigidBasis::new(&modes));
    let level = Level::build(matrix, &modes, rigid.is_some());
    log::debug!("{} éléments, niveaux {:?}, {:.2} s", cells.len(), level.sizes(), clock.elapsed().as_secs_f64());

    let model = Model { input, cells, nodes, fixed, free, inertia, hexa, stiffness, level, rigid };
    let probes = recover::probes(&model.cells, input.samples);
    let missed = probes.iter().filter(|p| p.is_none()).count();
    if missed > 0 {
        warnings.push(format!(
            "{missed} points de mesure sur {} sont sur une partie ignorée du calcul : leurs résultats sont nuls.",
            probes.len()
        ));
    }
    let mut concentrated = Vec::new();
    let mut cases = Vec::with_capacity(input.cases.len());
    for (i, case) in input.cases.iter().enumerate() {
        progress.stage(format!("Calcul du cas « {} »", case.name));
        let share = |f: f64| progress.set(0.4 + 0.6 * ((i as f64 + f) / input.cases.len() as f64) as f32);
        share(0.0);
        cases.push(model.solve_case(case, &probes, &mut concentrated, &mut warnings, progress, share)?);
    }
    let singular = model.singular(&probes, &concentrated);
    progress.set(1.0);
    Ok(FemResult {
        cases,
        mass: inertia.mass,
        center_of_mass: inertia.center,
        inertia: inertia.tensor,
        elements: model.cells.len(),
        nodes: model.nodes.len(),
        element_size: model.cells.grid.h,
        singular,
        warnings,
        seconds: clock.elapsed().as_secs_f64(),
    })
}

fn check_input(shape: &dyn Shape, input: &FemInput) -> anyhow::Result<()> {
    let [min, max] = shape.bounds();
    let size = max - min;
    ensure!(
        size.is_finite() && size.min_element() >= 0.0 && size.max_element() > 0.0,
        "L'objet est vide : charge un fichier qui contient au moins un volume fermé."
    );
    let m = &input.material;
    ensure!(
        m.young.is_finite() && m.young > 0.0 && m.density.is_finite() && m.density > 0.0,
        "Matériau « {} » : le module d'Young et la masse volumique doivent être positifs.",
        m.name
    );
    ensure!((0.0..=0.49).contains(&m.poisson), "Matériau « {} » : le coefficient de Poisson doit être entre 0 et 0,49.", m.name);
    if let Fill::Shell { thickness, infill } = input.fill {
        ensure!(thickness.is_finite() && thickness > 0.0, "L'épaisseur de la peau doit être positive.");
        ensure!((0.0..=1.0).contains(&infill), "Le taux de remplissage doit être compris entre 0 et 100 %.");
        ensure!(
            input.infill_exponent.is_finite() && input.infill_exponent >= 0.0,
            "L'exposant de la loi de remplissage doit être positif."
        );
    }
    for case in &input.cases {
        ensure!(case.body_acceleration.is_finite(), "Cas « {} » : l'accélération n'est pas un nombre valide.", case.name);
    }
    ensure!(input.resolution >= 2, "La résolution doit être d'au moins 2 éléments sur la plus grande dimension.");
    Ok(())
}

fn warn_thin(cells: &Cells, fill: Fill, warnings: &mut Vec<String>) {
    let thin = cells.thickness.iter().filter(|&&t| t < 1.5).count();
    let share = 100.0 * thin as f64 / cells.len() as f64;
    if share > 5.0 {
        warnings.push(format!(
            "Parois fines : {share:.0} % des éléments traversent une épaisseur de moins de 1,5 élément ({:.2} mm). \
             Les contraintes y sont approchées ; augmente la résolution pour les affiner.",
            1.5e3 * cells.grid.h
        ));
    }
    if let Fill::Shell { thickness, infill } = fill
        && infill < 1.0
        && thickness < 0.25 * cells.grid.h
    {
        warnings.push(format!(
            "La peau ({:.2} mm) est très mince devant un élément ({:.2} mm) : augmente la résolution pour des contraintes fiables.",
            1e3 * thickness,
            1e3 * cells.grid.h
        ));
    }
}

/// Retire la matière que rien ne tient ; en vol libre, tout sauf le plus gros morceau.
fn keep_supported(cells: &mut Cells, supports: &Supports, warnings: &mut Vec<String>) -> anyhow::Result<()> {
    let (piece, count) = cells.pieces();
    let mut mass = vec![0.0; count];
    piece.iter().enumerate().for_each(|(c, &p)| mass[p as usize] += cells.moments_of(c).mass[0]);
    let kept: Vec<bool> = match supports {
        Supports::FreeFlight => {
            let largest = (0..count).rev().max_by(|&a, &b| mass[a].total_cmp(&mass[b]));
            (0..count).map(|p| Some(p) == largest).collect()
        }
        Supports::Fixed(regions) => {
            let nodes = Nodes::new(cells);
            for (i, region) in regions.iter().enumerate() {
                if !region_nodes(cells, &nodes, region).contains(&true) {
                    warnings.push(format!("L'attache n° {} ne touche pas l'objet : elle est ignorée.", i + 1));
                }
            }
            let fixed = fixed_nodes(cells, &nodes, supports);
            ensure!(
                fixed.contains(&true),
                "Aucune attache ne touche l'objet : déplace ou agrandis une attache, ou choisis le vol libre."
            );
            let held = held_pieces(cells, &nodes, &fixed, &piece, count);
            ensure!(
                held.contains(&true),
                "Les attaches ne bloquent pas la rotation de l'objet : agrandissez-les ou ajoutez-en une à l'écart."
            );
            held
        }
    };
    let dropped = kept.iter().filter(|k| !**k).count();
    if dropped > 0 {
        let lost: f64 = (0..count).filter(|&p| !kept[p]).map(|p| mass[p]).sum();
        let share = 100.0 * lost / mass.iter().sum::<f64>();
        let amount = if share < 0.1 { "moins de 0,1".to_string() } else { format!("{share:.1}").replace('.', ",") };
        let reason =
            if *supports == Supports::FreeFlight { "détaché(s) du corps principal" } else { "sans attache suffisante" };
        warnings.push(format!("{dropped} morceau(x) {reason} ignoré(s), soit {amount} % de la masse."));
        cells.retain(&piece.iter().map(|&p| kept[p as usize]).collect::<Vec<_>>());
    }
    Ok(())
}

/// Un morceau est tenu si trois de ses nœuds bloqués ne sont pas alignés.
fn held_pieces(cells: &Cells, nodes: &Nodes, fixed: &[bool], piece: &[u32], count: usize) -> Vec<bool> {
    let mut anchors: Vec<Vec<DVec3>> = vec![Vec::new(); count];
    for (c, &p) in piece.iter().enumerate() {
        anchors[p as usize].extend(nodes.of(cells, c).into_iter().filter(|&n| fixed[n]).map(|n| nodes.position(cells, n)));
    }
    let held = |points: &Vec<DVec3>| {
        let Some(&first) = points.first() else { return false };
        let arm = points.iter().map(|&p| p - first).max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()));
        arm.is_some_and(|arm| points.iter().any(|&p| arm.cross(p - first).length() > 0.5 * arm.length()))
    };
    anchors.iter().map(held).collect()
}

fn fixed_nodes(cells: &Cells, nodes: &Nodes, supports: &Supports) -> Vec<bool> {
    let mut fixed = vec![false; nodes.len()];
    if let Supports::Fixed(regions) = supports {
        for region in regions {
            fixed.iter_mut().zip(region_nodes(cells, nodes, region)).for_each(|(f, r)| *f |= r);
        }
    }
    fixed
}

/// Nœuds bloqués par une attache. Une sphère plus petite qu'un élément bloque au moins l'élément qui contient son centre.
fn region_nodes(cells: &Cells, nodes: &Nodes, region: &FixedRegion) -> Vec<bool> {
    let grid = &cells.grid;
    // les cotes viennent de nombres f32 : tolérance d'un millième d'élément
    const SLACK: f64 = 1e-3;
    match *region {
        FixedRegion::Below { z } => {
            let limit = (f64::from(z) - grid.origin.z) / grid.h + SLACK;
            (0..nodes.len()).map(|n| nodes.position(cells, n).z <= limit).collect()
        }
        FixedRegion::Sphere { center, radius } => {
            let center = grid.to_cells(center.as_dvec3());
            let radius = f64::from(radius) / grid.h + SLACK;
            let mut held: Vec<bool> = (0..nodes.len()).map(|n| nodes.position(cells, n).distance(center) <= radius).collect();
            if radius < 1.0
                && let Some(cell) = loads::locate(cells, center, 1)
            {
                nodes.of(cells, cell).into_iter().for_each(|n| held[n] = true);
            }
            held
        }
    }
}

/// Tout ce que les cas de charge partagent.
struct Model<'a> {
    input: &'a FemInput<'a>,
    cells: Cells,
    nodes: Nodes,
    fixed: Vec<bool>,
    /// Inconnue de chaque nœud, ou `NONE` s'il est bloqué
    free: Vec<u32>,
    inertia: Inertia,
    hexa: Hexa,
    stiffness: Stiffness,
    level: Level<3>,
    /// En vol libre seulement
    rigid: Option<RigidBasis>,
}

impl Model<'_> {
    fn solve_case(
        &self,
        case: &LoadCase,
        probes: &[Option<Probe>],
        concentrated: &mut Vec<DVec3>,
        warnings: &mut Vec<String>,
        progress: &Progress,
        share: impl Fn(f64),
    ) -> anyhow::Result<CaseResult> {
        let (cells, nodes) = (&self.cells, &self.nodes);
        let density = self.input.material.density;
        let mut load = vec![[0.0; 3]; nodes.len()];
        let points = loads::point_forces(cells, nodes, &case.forces, &mut load);
        if points.ignored > 0 {
            warnings.push(format!(
                "Cas « {} » : {} force(s) trop loin de la matière calculée ignorée(s), soit {:.3} N au total.",
                case.name,
                points.ignored,
                points.ignored_sum.length()
            ));
        }
        concentrated.extend(points.concentrated);
        loads::body_force(cells, nodes, density, case.body_acceleration, DVec3::ZERO, self.inertia.center, &mut load);
        let (applied_force, applied_moment) = loads::resultant(cells, nodes, &load, self.inertia.center);

        let (mut linear, mut angular, mut reaction_force) = (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
        if self.rigid.is_some() {
            linear = applied_force / self.inertia.mass;
            angular = self.inertia.tensor.inverse() * applied_moment;
            let mut relief = vec![[0.0; 3]; nodes.len()];
            loads::body_force(cells, nodes, density, -linear, -angular, self.inertia.center, &mut relief);
            reaction_force = loads::resultant(cells, nodes, &relief, self.inertia.center).0;
            let before = load.as_flattened().iter().fold(0.0f64, |m, f| m.max(f.abs()));
            load.as_flattened_mut().iter_mut().zip(relief.as_flattened()).for_each(|(f, r)| *f += r);
            // chute libre : il ne reste que de l'arrondi
            if load.as_flattened().iter().all(|f| f.abs() <= 1e-10 * before) {
                load.fill([0.0; 3]);
            }
        }
        let rhs = load.iter().zip(&self.fixed).filter(|(_, f)| !**f).map(|(l, _)| *l).collect();
        let on_residual = |r: f64| share((r.log10() / TOLERANCE.log10()).clamp(0.0, 1.0));
        let solution = system::conjugate_gradient(&self.level, rhs, self.rigid.as_ref(), TOLERANCE, progress, on_residual)?;
        ensure!(
            solution.relative_residual <= USABLE,
            "Le calcul du cas « {} » n'a pas abouti (erreur restante {:.0e}) : aucun résultat à en tirer. Essaie une autre précision, une \
             peau plus épaisse, ou vérifie que le maillage est fermé.",
            case.name,
            solution.relative_residual
        );
        if solution.relative_residual > TOLERANCE {
            warnings.push(format!(
                "Cas « {} » : précision de calcul réduite (erreur restante {:.0e} au lieu de {TOLERANCE:.0e}).",
                case.name, solution.relative_residual
            ));
        }
        let at = |n: usize| if self.fixed[n] { [0.0; 3] } else { solution.u[self.free[n] as usize] };
        let mut u: Vec<[f64; 3]> = (0..nodes.len()).map(at).collect();
        if self.rigid.is_some() {
            self.remove_mean_motion(&mut u);
        } else {
            reaction_force = self.reaction(&u, &load);
        }

        let displacement: Vec<[f32; 3]> =
            probes.par_iter().map(|p| p.map_or([0.0; 3], |p| p.displacement(cells, nodes, &u).map(|x| x as f32))).collect();
        self.warn_large_displacement(case, &displacement, warnings);
        let stresses = recover::cell_stresses(cells, nodes, &self.hexa, &u);
        let young = self.input.material.young;
        let stress =
            probes.par_iter().map(|p| p.map_or([0.0; 6], |p| p.stress(cells, &stresses).map(|s| (young * s) as f32))).collect();
        Ok(CaseResult {
            name: case.name.clone(),
            displacement,
            stress,
            applied_force,
            reaction_force,
            rigid_acceleration: linear,
            rigid_angular_acceleration: angular,
            iterations: solution.iterations,
            relative_residual: solution.relative_residual,
        })
    }

    /// Réaction des appuis : efforts internes aux nœuds bloqués, moins ce qui y est appliqué.
    fn reaction(&self, u: &[[f64; 3]], load: &[[f64; 3]]) -> DVec3 {
        let mut sum = DVec3::ZERO;
        for c in 0..self.cells.len() {
            let nodes = self.nodes.of(&self.cells, c);
            if !nodes.iter().any(|&n| self.fixed[n]) {
                continue;
            }
            let k = self.stiffness.of(&self.cells, c);
            let local = nodes.map(|n| u[n]);
            for a in (0..8).filter(|&a| self.fixed[nodes[a]]) {
                (0..3).for_each(|i| sum[i] += k[3 * a + i].iter().zip(local.as_flattened()).map(|(k, u)| k * u).sum::<f64>());
            }
        }
        load.iter().zip(&self.fixed).filter(|(_, f)| **f).fold(sum, |s, (l, _)| s - DVec3::from_array(*l))
    }

    /// Retire de `u` le mouvement d'ensemble moyen, pondéré par la masse : il ne reste que la déformation.
    fn remove_mean_motion(&self, u: &mut [[f64; 3]]) {
        let (cells, nodes) = (&self.cells, &self.nodes);
        let mut mass = vec![[0.0; 3]; nodes.len()];
        loads::body_force(cells, nodes, 1.0, DVec3::X, DVec3::ZERO, DVec3::ZERO, &mut mass);
        let center = cells.grid.to_cells(self.inertia.center);
        let arm = |n: usize| nodes.position(cells, n) - center;
        let total: f64 = mass.iter().map(|m| m[0]).sum();
        let mean = u.iter().zip(&mass).map(|(u, m)| m[0] * DVec3::from_array(*u)).sum::<DVec3>() / total;
        let (mut spin, mut tensor) = (DVec3::ZERO, DMat3::ZERO);
        for (n, (u, m)) in u.iter().zip(&mass).enumerate() {
            let r = arm(n);
            spin += m[0] * r.cross(DVec3::from_array(*u) - mean);
            tensor +=
                m[0] * (DMat3::from_diagonal(DVec3::splat(r.length_squared())) - DMat3::from_cols(r * r.x, r * r.y, r * r.z));
        }
        let rotation = tensor.inverse() * spin;
        for (n, u) in u.iter_mut().enumerate() {
            *u = (DVec3::from_array(*u) - mean - rotation.cross(arm(n))).to_array();
        }
    }

    fn warn_large_displacement(&self, case: &LoadCase, displacement: &[[f32; 3]], warnings: &mut Vec<String>) {
        let largest = displacement.iter().map(|&d| Vec3::from_array(d).length()).fold(0.0, f32::max);
        let length = self.cells.grid.h * f64::from(self.input.resolution);
        let share = 100.0 * f64::from(largest) / length;
        if share > 5.0 {
            warnings.push(format!(
                "Cas « {} » : déplacement de {share:.0} % de la longueur de l'objet. Le calcul suppose de petits déplacements ; \
                 au-delà de 5 % il n'est plus qu'indicatif.",
                case.name
            ));
        }
    }

    /// Points trop près d'un nœud bloqué ou d'une force concentrée (deux éléments) pour que la contrainte y ait un sens, et
    /// points hors du calcul.
    fn singular(&self, probes: &[Option<Probe>], concentrated: &[DVec3]) -> Vec<bool> {
        let near = |p: &Option<Probe>| {
            p.is_none_or(|p| {
                let at = p.position();
                concentrated.iter().any(|c| c.distance_squared(at) <= 4.0)
                    || recover::near_fixed(&self.cells, &self.nodes, &self.fixed, at)
            })
        };
        probes.par_iter().map(near).collect()
    }
}
