# AéroLab : guide pour les agents IA

Application de bureau en Rust (macOS, Apple Silicon) : soufflerie numérique et calcul de contraintes sur un fichier STL ou OBJ.
Interface, messages et docs en français ; identifiants du code en anglais.

## À lire selon la question

- Utilisation, limites : `README.md`
- Architecture, repère, unités, règles de code : `docs/CONCEPTION.md`
- Précision mesurée, sources : `docs/VALIDATION.md`
- Options de la ligne de commande : `crates/app/src/cli.rs` ou `aerolab --help`

## Modules

`aero_geom` (géométrie) ← `aero_cfd` (Lattice Boltzmann D3Q27, GPU) ; `aero_geom` ← `aero_fem` (éléments finis, CPU) ;
`aero_geom` + `aero_cfd` ← `aero_render` (wgpu) ; tous ← `aerolab` (`crates/app`).

Points d'entrée : `crates/app/src/main.rs`, `cli.rs`, `engine.rs` (enchaîne les calculs), `workshop.rs` (banc d'essai d'une pièce).

## Conventions à ne pas casser

- SI partout (m, s, kg, N, Pa). Le STL n'a pas d'unité : convertie à l'import.
- Vent vers +X, Z vers le haut, objet nez vers -X. On incline l'objet, jamais le vent.
- Aucun `unwrap` ou `panic` atteignable par un fichier ou un réglage : erreur `anyhow` en français, qui dit quoi faire.
- Un résultat douteux est signalé dans `warnings`, jamais caché.

## Vérifier

```bash
cargo fmt --check
cargo clippy --workspace
cargo test --release --workspace                       # GPU nécessaire pour une partie
cargo test --release -p aero_geom -p aero_fem          # sans GPU
cargo run --release -p aerolab -- calc avion --qualite apercu --silencieux   # essai rapide
```

`stopping_the_wind_freezes_the_picture` (crate render) compare deux images au bit près : il a échoué une fois sur une machine très chargée et
passe quand on le relance seul.

## Ne pas en conclure trop

La traînée des corps ronds et lisses à grand Reynolds est fausse, le mode Aperçu décroche trop tôt, et une paroi plus fine qu'un élément ne donne
qu'un ordre de grandeur. Détails dans `docs/VALIDATION.md`.
