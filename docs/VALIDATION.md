# Validation

Ce qui suit est mesuré avec le programme livré, sur un Mac M2. Chaque cas passe par le même chemin que l'application : maillage STL,
voxelisation, soufflerie, moyenne, arrêt automatique.

## Soufflerie

Refaire : `cargo run --release -p aero_cfd --example validate -- 0` (0 = Aperçu, 1 = Normal), avec un filtre au besoin (`-- 1 ahmed`).
Aperçu : 10 à 40 s par cas. Normal : 2 à 8 min. Case vide : non calculé.

### Traînée des corps simples

| Cas | Publié | Aperçu | Normal |
|---|---|---|---|
| Sphère, Re 100 | 1,08 à 1,10 | 1,15 | |
| Sphère, Re 1 000 | 0,46 à 0,48 | 0,47 | |
| Sphère, Re 10 000 (couche limite laminaire) | 0,39 à 0,42 | 0,43 |  |
| Sphère, Re 100 000 (laminaire) | 0,47 à 0,51 | 0,41 | |
| **Sphère lisse, Re 1 000 000 (turbulente)** | **0,10 à 0,20** | **0,04, faux** | **0,02, faux** |
| Cube, face au vent | 1,05 | 1,07 | 1,13 ± 9 % |
| Plaque carrée face au vent | 1,12 à 1,18 | 1,03 | |
| Corps d'Ahmed, lunette 0° | 0,25 | 0,33 |  |
| Corps d'Ahmed, lunette 25° | 0,285 à 0,299 | 0,34 | **0,291** |
| Corps d'Ahmed, lunette 35° | 0,26 à 0,28 | 0,32 | 0,29 |

### Aile rectangulaire NACA 0012, allongement 6, Re 3 millions

| Incidence | Cz publié | Cz Aperçu | Cz Normal | Cx publié | Cx Aperçu | Cx Normal |
|---|---|---|---|---|---|---|
| 0° | 0 | 0,000 | 0,000 | 0,007 à 0,011 | 0,024 | **0,009** |
| 4° | 0,296 à 0,312 | 0,279 | **0,321** | 0,012 à 0,017 | 0,024 | **0,017** |
| 8° | 0,592 à 0,624 | 0,588 | **0,619** | 0,028 à 0,034 | 0,044 | 0,035 |
| 12° | 0,888 à 0,936 | 0,559 (décroche trop tôt) | **0,939** | 0,053 à 0,063 | 0,122 | 0,067 |

Contrôle croisé sur un vrai projet (aile volante ÉLANION, 1,24 m, 15,6 m/s) : Cz = 0,322 à 6° contre 0,310 pour le calcul par
tourbillons du projet lui-même.

### D'où viennent les valeurs publiées

Sphère : courbe standard (Clift, Grace et Weber), simulations et mesures reprises dans la littérature (Achenbach, Constantinescu et Squires).
Cube et plaque : Hoerner. Corps d'Ahmed : Ahmed, Ramm et Faltin (1984) et Meile et al. (2011). Aile : pente de portance et traînée des
rapports NACA, plus traînée induite. Elles ont été relevées en grande partie dans des articles et fiches qui les citent, pas toutes dans les
documents d'origine.

### Limites connues

- **Corps ronds et lisses à grand Reynolds.** L'air reste collé trop longtemps et la traînée sort beaucoup trop faible. Le point de décollement
  dépend d'une couche limite plus fine que les cellules. En mode Auto, le programme traite ces corps comme laminaires sous Re 250 000 (là où
  c'est juste) et avertit au-delà.
- **Traînée des formes fines.** L'aspiration au nez d'une aile de moins de 5 cellules d'épaisseur est mal rendue : la traînée sort trop forte.
- **Décrochage** : trop précoce en Aperçu. Le confirmer en Normal ou en Fin.
- **Compressibilité** ignorée : ne pas dépasser Mach 0,3.
- L'incertitude « ± » affichée est celle de la moyenne dans le temps, pas l'erreur du modèle.

## Structure

`cargo test --release -p aero_fem` rejoue ces cas.

| Cas | Référence | Écart |
|---|---|---|
| Champ de déformation uniforme dans une cellule coupée | exact | 1e-12 |
| Poutre encastrée, 1 / 2 / 4 cellules d'épaisseur | Timoshenko | flèche −0,7 / −0,6 / −0,5 %, contrainte +0,5 / +0,4 / +0,1 % |
| Plaque de 0,4 cellule d'épaisseur | Timoshenko | −0,1 % et −0,4 % |
| Poutre tournée de 30° par rapport à la grille, 4 cellules | Timoshenko | flèche −4,9 %, contrainte −4,4 % |
| Plaque percée (concentration de contrainte) | Heywood | −5,9 % à −0,8 % selon la finesse |
| Sphère creuse sous pression | Lamé | −1,5 % |
| Poutre-caisson à peau mince, avec ou sans remplissage | parois minces | flèche −1,4 à −2,3 %, contrainte 0,2 % |
| Même caisson, peau de 4 à 5 % d'un élément seulement | parois minces | flèche −1,7 à −3,9 %, contrainte −1,3 à −2,1 % |
| Poutre libre avec portance répartie et masse centrale | résistance des matériaux | −0,9 % |

Quand un autre programme occupe la carte graphique, les essais de soufflerie et d'interface manquent de temps : `AEROLAB_PATIENCE=6 cargo test --release`.

Limites : élasticité linéaire, matériau homogène et isotrope. Une impression 3D rompt entre ses couches bien avant la limite affichée. Une paroi
oblique de moins de 3 éléments est vue trop raide (−9 % de flèche à 2,8 éléments). Les valeurs des matériaux sont des ordres de grandeur de
fiches techniques, à remplacer par les tiennes si tu les connais.

## Défauts trouvés et corrigés pendant la validation

Chacun se verrait aujourd'hui dans un test automatique ou dans un cas ci-dessus.

- Air figé derrière chaque marche de la grille : l'aile perdait les deux tiers de sa portance.
- Bord de fuite plus fin qu'une cellule traité comme un puits : portance et traînée fausses.
- Normales en biais au droit des arêtes : une plaque parallèle au vent portait.
- Lunette arrière à 35° sur laquelle l'air restait collé (0,44 au lieu de 0,27) : seuil des arêtes vives ramené à l'angle critique de 30°.
- Fentes plus étroites que deux cellules (volets d'un avion réel) : le calcul divergeait.
