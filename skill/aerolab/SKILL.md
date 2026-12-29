---
name: aerolab
description: Créer, assembler et tester un objet 3D avec AéroLab (application Rust installée sur ce Mac). Part d'un projet, d'un fichier 3D, de photos ou d'une simple description ; demande quels essais faire (résistance, compression, chute, chaleur et soleil, équilibre et bascule, impression 3D, soufflerie) ; lance-les dans l'application, montre les images et rend un bilan (efforts maximaux, contraintes, où ça casse, défauts, améliorations) puis corrige la pièce. Utiliser pour /aerolab ou « crée-moi une pièce », « voilà des photos, refais la pièce », « est-ce que ça tient / ça casse où », « au soleil », « teste l'aéro », « passe-le en soufflerie », « assemble et teste ».
---

# AéroLab : un objet, des essais, un bilan

L'application fait tous les calculs. Ton travail : obtenir le modèle, demander quoi tester, lancer **une** commande par famille d'essais,
expliquer. Reste économe : ne relis ni JSON ni HTML (la sortie texte suffit), au plus deux images par passage, pas de script de calcul maison.

Installer ou mettre à jour (rapide, à faire à chaque fois) : `~/.claude/skills/aerolab/scripts/installer.sh`
Puis `A=~/Applications/AeroLab.app/Contents/MacOS/aerolab` (`$A --help`, `$A materiaux`). Écris dans `essais-aerolab/` à côté du modèle,
jamais dans les fichiers du projet.

## 1. Regarder ce qu'il y a

Dossier : lis le README et la liste des fichiers. Fichier : `$A piece F --unite mm` donne taille et masse. Photos : regarde-les toutes.
Annonce en une phrase ce que tu as compris (« une équerre murale de 60 mm », « un avion en 40 pièces à remonter »).

## 2. Demander, toujours, une seule fois

Un seul appel à AskUserQuestion, avec seulement ce que tu ne sais pas déjà (1 à 4 questions) :
1. **Quels essais ?** (`multiSelect: true`, le plus utile pour cet objet en premier, marqué « Recommandé ») :
   - *Résistance* : appui, compression, poussée, torsion, chute, et l'endroit où ça casse
   - *Chaleur et soleil* : dehors l'été, voiture fermée, dilatation
   - *Équilibre et impression 3D* : centre de gravité, point de bascule, supports, parois, durée, prix
   - *Air* : soufflerie, traînée, portance, stabilité, efforts en vol
2. **Quel effort doit-elle tenir ?** (résistance) : 10 N (1 kg), 50 N (5 kg), 200 N (20 kg)...
3. **Quelle matière ?** PLA, PETG, ABS, LW-PLA, alu...
4. Selon le cas : vitesse, ou **une mesure réelle** (indispensable avec des photos : elles ne donnent pas l'échelle).

## 3. Obtenir le modèle (un seul STL)

**Projet en plusieurs pièces.** Dans l'ordre : fichier déjà assemblé ; script d'assemblage du projet (`assembler.py`, `scene.py`..., lancé avec
`uv run --offline --no-project --python 3.11 --with ...`, sortie dans `essais-aerolab/`) ; CAO source (OpenSCAD, `Blender -b`) ; pièces dans un
même repère : `$A assembler tout.stl *.stl` ; pièces orientées pour l'impression (l'outil le signale) : donne leur place,
`p.stl@x,y,z,rx,ry,rz~y`. `scripts/vers_stl.py` convertit pkl, glb, 3mf. Écarte électronique, moteurs et hélices.
Longerons et tubes en carbone : garde-les dans le modèle, sors aussi chacun dans son propre STL (même place), et ajoute
`--renfort longeron.stl` à toutes les commandes (tube carbone par défaut, sinon `--materiau-renfort NOM`).

**Description, ou photos d'une pièce mécanique** (plaques, trous, équerres, boîtiers). Écris un petit script avec `scripts/atelier.py`
(`plaque`, `cylindre`, `trou`, `tube`, `profil`, `nervure`, `conge`, `ecrire`) : toutes les cotes en variables nommées en haut du fichier.
```bash
PYTHONPATH=~/.claude/skills/aerolab/scripts uv run --offline --no-project --python 3.11 --with manifold3d --with numpy python piece.py
```
Depuis des photos : déduis les proportions, cale-les sur la mesure donnée, puis compare une image du modèle aux photos et corrige.
Règles d'impression : parois 1,2 mm au moins, trous + 0,2 mm, congés dans les angles sollicités, pentes à 45° plutôt que des dessous plats.

**Photos d'un objet aux formes libres** (figurine, poignée usée) : il faut 30 photos nettes ou plus, prises tout autour. Reconstruction locale :
```bash
swiftc -O -parse-as-library ~/.claude/skills/aerolab/scripts/photos_vers_modele.swift -o /tmp/pvm && /tmp/pvm PHOTOS SORTIE medium
```
puis ouvre le `.obj` obtenu en imposant la taille : `--longueur M` (plus grande dimension, en mètres). Moins de photos : passe par `atelier.py`.

## 4. Lancer les essais choisis

**Résistance, chaleur, équilibre, impression** (une commande, quelques secondes, tout est calculé d'un coup) :
```bash
$A piece M.stl --unite mm --materiau PETG --force 50 --couleur sombre --couches z --dossier essais-aerolab
```
Objet creux imprimé : `--peau 1.2 --remplissage 20`. Couché : `--tourner x` ou `y`. Images `essai-1.png` (appui) à `essai-5.png` (torsion).

**Air** : nez vers -X, Z en haut (sinon `--tourner zz`...). D'abord un passage `calc ... --qualite apercu --images D`, regarde `pression.png`, puis :
```bash
$A essais M.stl --unite mm --vitesse V --incidence I --cg D --masse KG --vitesse-max VM --qualite normal --materiau LW-PLA \
   --peau 1 --remplissage 5 --polaire -4:12:4 --dossier essais-aerolab
```
en arrière-plan (10 à 15 min ; `apercu` : 3 min). `--cg` : distance du centre de gravité au nez, en mm. Voiture : `--sol route`.

## 5. Montrer et rendre le bilan

Envoie `rapport.html` et l'image la plus parlante (SendUserFile, `render`). Ouvre l'application réglée :
`open -n -a ~/Applications/AeroLab.app --args "$PWD/M.stl" --unite mm ... --contraintes --lancer`.
Puis, uniquement pour les essais demandés (mais signale toujours un « Défaut » trouvé ailleurs), dans cet ordre :
**Verdict** (une ou deux phrases) · **Efforts maximaux** (tableau) · **Contraintes et où ça casse** (nomme l'endroit, pas des coordonnées) ·
**Chaleur, équilibre, impression** si demandé · **Défauts**, du plus grave au moins grave · **Améliorations** chiffrées (quoi, combien, effet attendu).

## 6. Améliorer

Pièce créée par toi : applique les améliorations dans le script et refais l'essai, jusqu'à ne plus avoir de « Défaut » (3 tours au plus). Montre
avant et après : effort de rupture, masse, durée d'impression. Projet de l'utilisateur : propose, ne modifie rien sans accord. Les conseils du
diagnostic sont généraux : avant d'en annoncer le gain, refais l'essai, et si le projet a ses propres tests ou simulateur, lance-les sur la copie.

## 7. Ce qu'on peut affirmer

- **Calcul non abouti** : « Solidité inconnue » en premier défaut et code de sortie 1. N'annonce alors aucun chiffre de résistance ; réessaie avec une
  autre `--finesse` ou une peau plus épaisse.
- **Pièce fine montrée comme point faible** (lamelle, volet, jeu de moins d'un élément) : confirme en testant cette pièce seule.
- **Résistance** : calcul élastique, à quelques % sur des cas d'école, mais une impression réelle varie facilement de 30 % : garde une marge de 2 à 3.
  La chute et la tenue à chaud sont des ordres de grandeur. Pas de fatigue, de fluage ni de vieillissement au soleil.
- **Air** : portance à 5 ou 10 % ; traînée d'un avion surestimée ; balle lisse à grande vitesse fausse ; pas au-delà de 100 m/s.
- Reprends les avertissements affichés. Ne conclus jamais qu'un engin ou une pièce de sécurité est sûr pour des personnes.
