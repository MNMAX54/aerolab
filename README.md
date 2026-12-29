# AéroLab

**Une soufflerie et un banc d'essai pour tes objets 3D, sur ton Mac.** Dépose un fichier STL : AéroLab souffle de l'air dessus, montre où ça
freine, où ça porte et où ça casse, puis dit quoi améliorer. Tout est calculé sur place, en Rust, sur la carte graphique.

![Démonstration](docs/img/demo.gif)

> **In English:** AéroLab is a desktop wind tunnel and stress-analysis app for any 3D model (STL/OBJ), written in Rust. It runs a GPU
> Lattice Boltzmann flow solver (D3Q27) and a finite-element solver, with no meshing step. macOS on Apple Silicon. The interface and docs are
> in French. MIT or Apache-2.0.

[Télécharger](https://github.com/MNMAX54/aerolab/releases/latest) ·
[Vidéo (57 s)](docs/video/AEROLAB-presentation.mp4) ·
[Document technique (PDF)](docs/AEROLAB-document-technique.pdf) ·
[Mesures de fiabilité](docs/VALIDATION.md)

## Essayer en 2 minutes

Il faut un Mac Apple Silicon (M1 ou plus récent), macOS 12 ou plus.

1. Télécharge `AeroLab-mac.zip` dans la [dernière version](https://github.com/MNMAX54/aerolab/releases/latest) et ouvre-le.
2. Range `AeroLab.app` dans `Applications`, puis double-clique dessus.
3. macOS bloque le premier lancement, car l'application n'est pas signée par un compte développeur Apple. Va dans *Réglages Système >
   Confidentialité et sécurité*, puis clique sur *Ouvrir quand même*. Tu préfères ne pas faire confiance au fichier ? [Compile-la toi-même](#compiler).
4. Choisis l'avion fourni, puis *Lancer la soufflerie*.

Ou dans le Terminal, sans fenêtre (environ 20 secondes sur un M2) :

```bash
/Applications/AeroLab.app/Contents/MacOS/aerolab calc avion --qualite apercu --vitesse 20 --incidence 3 --images images --rapport rapport.html
```

```text
Traînée                 11,2 ± < 0,1 N
Portance                36,9 ± < 0,1 N
Finesse                 3,30
```

Modèles fournis : `avion`, `aile`, `voiture`, `fusee`, `drone`, `sphere`, `cube`.

## Ce que ça montre

| L'air qui passe | La pression | Les tourbillons | Là où ça force |
|---|---|---|---|
| ![Fumée](docs/img/voiture-fumee.jpg) | ![Pression](docs/img/drone-pression.jpg) | ![Tourbillons](docs/img/aile-tourbillons.jpg) | ![Contraintes](docs/img/aile-contraintes.jpg) |
| Des filets de fumée, comme en soufflerie | Orange : l'air appuie. Bleu : il aspire | Ce qui freine devient visible | Avant d'imprimer, et avant que ça casse |

## Utiliser

1. **Objet** : dépose un `.stl` ou un `.obj` (plusieurs fichiers à la fois = un assemblage). Vérifie l'unité et la taille, puis place-le,
   nez face à la flèche du vent.
2. **Air** : vitesse, altitude ou eau, sol, précision. Traînée, portance et courbes s'affichent pendant le calcul.
3. **Structure** : matière, plein ou creux, fixations, forces ajoutées. Les curseurs « Et si » changent la vitesse sans refaire le calcul.
4. **Polaire** : balaie l'incidence et conclut sur la finesse, le décrochage et la stabilité.
5. **Pièce** : appui, poussée, torsion, chute, bascule, soleil et contrôle avant impression 3D.
6. *Exporter le rapport* : une page HTML autonome, plus CSV, image et champ 3D pour ParaView.

Souris : glisser = tourner, clic droit ou Maj = déplacer, molette = zoomer, double-clic = cadrer. Espace = pause.

### En ligne de commande

```bash
aerolab piece equerre.stl --unite mm --materiau PETG --force 50
aerolab essais avion.stl --vitesse 20 --incidence 3 --materiau PLA
aerolab assembler avion.stl aile.stl@120,0,0 aile.stl@120,0,0~y fuselage.stl
```

- `piece` : le banc d'essai d'une pièce, en quelques secondes.
- `essais` : tout d'un coup (air, polaire, contraintes, images, rapport). Compte plus de 10 minutes sur un M2.
- `--renfort longeron.stl` ajoute un tube carbone noyé dans la pièce. `aerolab --help` liste le reste.

`aerolab` est ici le programme `AeroLab.app/Contents/MacOS/aerolab`.

### Avec Claude

Le skill `/aerolab` (dossier [`skill/aerolab`](skill/aerolab), ou `aerolab-skill.zip` dans la dernière version) se copie dans `~/.claude/skills`. Tu
donnes un projet, une description ou des photos ; il demande quels essais faire, les lance et rend le bilan. La création depuis des photos n'a
pas encore été essayée sur de vraies photos.

## Fiabilité, en bref

Chiffres mesurés, détail et sources dans [docs/VALIDATION.md](docs/VALIDATION.md).

| Ce que tu lis | Confiance |
|---|---|
| Portance d'une aile, d'un avion | bonne : 5 % en « Normal », 10 % en « Aperçu » (où le décrochage arrive trop tôt) |
| Traînée d'une voiture, d'un objet à arêtes | bonne en « Normal » (5 à 10 %), ordre de grandeur en « Aperçu » (10 à 35 %) |
| Traînée d'un avion fin | surestimée en « Aperçu » ; en « Normal », juste si l'aile fait au moins 8 cellules d'épaisseur, trop forte sinon |
| Traînée d'une balle lisse à grande vitesse | fausse : elle dépend de l'état de surface, que la grille ne voit pas |
| Contraintes et flèches | bonnes pour un matériau homogène et des parois d'au moins 2 éléments |

Hors domaine : au-delà de Mach 0,3, hélices en rotation, vibrations, fatigue, rupture entre couches d'une impression 3D.
C'est une aide à la conception, pas une certification.

## Comment ça marche

- **Air** : méthode Lattice Boltzmann D3Q27 à cumulants, sur le GPU (Metal), 4 à 6 grilles emboîtées de plus en plus fines vers l'objet, parois
  interpolées, loi de paroi de Reichardt. Environ 200 millions de cellules mises à jour par seconde sur un M2.
- **Matière** : éléments finis sur grille cartésienne avec cellules coupées intégrées sur la vraie géométrie, donc sans maillage à préparer.
  En vol libre, l'accélération de l'avion équilibre les efforts.
- **Géométrie** : fichiers imparfaits acceptés (trous, faces retournées, pièces qui se chevauchent, parois plus fines qu'une cellule).

Le code est découpé en cinq modules (`crates/`), décrits dans [docs/CONCEPTION.md](docs/CONCEPTION.md).

## Compiler

Rust 1.95 ou plus ([rustup.rs](https://rustup.rs)).

```bash
git clone https://github.com/MNMAX54/aerolab.git
cd aerolab
cargo run --release -p aerolab
```

- `scripts/empaqueter.sh` fabrique `dist/AeroLab.app`.
- `cargo test --release --workspace` lance les tests (certains demandent un GPU).
- `cargo run --release -p aero_cfd --example validate -- 1` refait la validation physique.

Linux et Windows : le moteur graphique (wgpu) les prend en charge, mais AéroLab n'y a jamais été essayé.

## S'y retrouver dans le code

| Dossier | Contenu |
|---|---|
| `crates/geom` | lecture STL/OBJ, réparation, voxels |
| `crates/cfd` | soufflerie sur GPU |
| `crates/fem` | calcul de résistance |
| `crates/render` | rendu 3D |
| `crates/app` | fenêtre, ligne de commande, rapports |
| `docs/` | [conception](docs/CONCEPTION.md), [validation](docs/VALIDATION.md), PDF, vidéos |
| `samples/` | modèles d'exemple |

Tu utilises une IA pour lire ou modifier le code ? Donne-lui [`AGENTS.md`](AGENTS.md).

L'aile volante des images est [ÉLANION](https://github.com/MNMAX54/elanion-avion-vtol), un avion à décollage vertical imprimé en 3D.

## Licence

[MIT](LICENSE-MIT) ou [Apache-2.0](LICENSE-APACHE), au choix.
