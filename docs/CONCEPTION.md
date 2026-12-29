# AéroLab : conception

Application de bureau en Rust : on dépose un fichier STL sur une plateforme en 3D, on le positionne, et le programme
simule l'écoulement de l'air autour de l'objet (soufflerie numérique) puis les contraintes mécaniques qui en résultent.

## Repère et unités

- SI partout dans les API : m, s, kg, N, Pa. Le STL n'a pas d'unité : elle est choisie à l'import, puis convertie en mètres.
- Repère monde = soufflerie, direct. **X** : sens du vent (le vent va vers +X). **Z** : vertical, vers le haut. **Y** : latéral.
- L'objet est présenté **nez vers -X**. Traînée = force selon +X, portance = +Z, force latérale = +Y.
- Moment de tangage autour de +Y, positif à cabrer (nez vers le haut). Incidence positive = rotation positive autour de +Y.
- On incline l'objet, jamais le vent (comme dans une vraie soufflerie).
- La plateforme et le sol éventuel sont le plan `z = 0`.

## Modules (`crates/`)

| Crate | Rôle | Dépend de |
|---|---|---|
| `aero_geom` | STL/OBJ, nettoyage, BVH, voxelisation, raffinement d'affichage, modèles d'exemple | |
| `aero_cfd` | Lattice Boltzmann D3Q27 sur GPU, grilles emboîtées, loi de paroi, efforts, champs publiés | geom |
| `aero_fem` | Éléments finis linéaires sur voxels (CPU, f64), attaches, vol libre, cas de charge | geom |
| `aero_render` | Rendu 3D hors écran (wgpu) : objet, plateforme, fumée, lignes de courant, coupes, tourbillons | geom, cfd |
| `aerolab` (`app`) | Interface egui, ligne de commande, assemblage de pièces, rapport | tous |

## Circulation des données

1. `load_mesh` lit et nettoie le fichier. L'application met à l'échelle et place l'objet.
2. `refine_for_display` produit le maillage d'affichage : ses sommets portent les couleurs, servent de sondes de pression
   au solveur d'écoulement et de points de mesure au calcul de structure.
3. `aero_cfd::prepare` voxelise (fil de fond), `SimHandle::spawn` lance le calcul GPU. Le rendu lit les champs directement
   sur le GPU (`VisFields`, `VIS_WGSL`), sans copie.
4. Les sondes donnent pression et frottement moyens sur la surface ; l'application en fait une force par triangle et la passe
   à `aero_fem::solve` comme cas de charge. Les cas (air, pesanteur, forces ajoutées) sont résolus séparément puis combinés.

## Règles de code

- Identifiants en anglais ; commentaires de documentation et textes affichés en français, courts et factuels.
- Aucun `unwrap`/`panic` atteignable par un fichier ou un réglage de l'utilisateur : erreurs `anyhow` avec un message en français
  qui dit quoi faire.
- Un résultat douteux est signalé (`warnings`), jamais maquillé.
- `cargo fmt` et `cargo clippy` propres. Tests : comparer à une solution analytique ou à une référence, pas à une valeur recopiée.

## Banc d'essai de pièce, diagnostic, renforts

- **Banc d'essai** (`workshop.rs`, onglet « Pièce », commande `aerolab piece`) : quatre calculs base collée (appui, deux poussées, torsion), étendus
  par proportion jusqu'à la rupture. Une pièce en filament a 45 % de sa résistance entre couches, 90 % en poudre ou résine
  (`Material::layer_strength`, seule règle, partagée avec le diagnostic). Soleil : bilan thermique. Bascule : centre de gravité et contour des appuis.
- **Diagnostic** (`diagnostic.rs`) : efforts maximaux, défauts, améliorations. Ses conseils sont généraux : ils se vérifient en refaisant l'essai.
- **Renforts** (`--renfort`, bouton « Ajouter un renfort… ») : tube ou longeron d'une autre matière, supposé collé. Il doit faire partie du maillage
  principal ; il y remplace la matière (raideur et masse). La contrainte affichée sur le renfort est ramenée à la limite de la matière principale,
  pour que le coefficient de sécurité tienne compte de la sienne. Un tube noyé dans une pièce creuse sans trou modélisé reçoit autour de lui
  une gaine pleine d'environ un élément : masse un peu surestimée.
- **Affichage** : les pièces longues et simples d'un maillage déjà fin sont découpées elles aussi (`display_mesh`), sinon elles restent droites.
- **Peau très mince** : la peau et le cœur d'un élément sont intégrés séparément puis additionnés. Par différence (tout moins le cœur), une peau de
  5 % de l'élément pouvait donner une raideur négative et empêcher le calcul d'aboutir (essai `a_very_thin_skin_never_gives_a_negative_stiffness`).
- **Calcul non abouti** : au-delà d'une erreur restante de 1e-4, le solveur rend une erreur et aucun chiffre. `essais` et `calc` gardent la
  soufflerie, écrivent « Solidité inconnue » en premier défaut et se terminent avec un code d'erreur.
- **Pièces fines séparées par un petit jeu** (lamelles, volets) : sous la taille d'un élément, le jeu disparaît et les pièces sont comme collées. Leur
  contrainte est un signal d'alerte, pas une mesure : il faut calculer la pièce seule.
- **Verdict prudent** : si des parois sont plus fines que les éléments, l'application dit « Ça semble tenir, mais ce n'est qu'un ordre de grandeur », en
  orange, et ne conseille plus d'alléger. Sur l'avion ÉLANION, le coefficient passe de 73 à 19 pour le même vol entre les précisions Normal et Fin.
