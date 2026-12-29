#!/usr/bin/env python3
"""Refait le document PDF et les deux vidéos.  python3 docs/source/presentation.py [pdf|public|technique]"""
import sys, pathlib
from pdf import *
import video
R=pathlib.Path(__file__).resolve().parents[2]; A='#1f6fb8'; AV=(88,166,255)
def g(n): return f'docs/img/{n}.jpg'
def pdf():
    C=[
('AéroLab en une page','Une soufflerie numérique et un calcul de solidité pour n’importe quel objet 3D, sur Mac.',
 p('On dépose un fichier STL ou OBJ sur la plateforme, on le place face au vent, et le programme souffle de l’air dessus puis calcule ce que la matière encaisse.')
 +flux(('1. Objet','un fichier 3D'),('2. Air','vitesse, altitude, sol'),('3. Structure','matière, fixations'),('4. Bilan','défauts et améliorations'))
 +fig(g('voiture-fumee'),'La voiture fournie en exemple, dans la fumée.')
 +note('C’est une <b>aide à la conception</b>, pas une certification.')),
('Voir l’air','Pression, fumée, lignes d’écoulement et tourbillons.',
 ''.join(fig(g(n),t) for n,t in [('aile-pression','L’avion ÉLANION : pression sur la peau.'),('aile-fumee','Le même, avec la fumée.'),('aile-tourbillons','Tourbillons.'),('voiture-pression','Pression sur une voiture.'),('drone-fumee','Un drone.'),('fusee-ecoulement','Écoulement autour d’une fusée.')])),
('Voir la matière','Où ça force, et où ça casserait.',
 p('La pression et le frottement calculés par la soufflerie deviennent des forces sur chaque triangle, appliquées à la pièce. L’application donne la contrainte maximale, la flèche et le coefficient de sécurité.')
 +fig(g('aile-contraintes'),'Contraintes sur l’avion ÉLANION.')+fig(g('drone-contraintes'),'Contraintes sur le drone.')
 +p('Le banc d’essai d’une pièce ajoute appui, poussée, torsion, chute, bascule, échauffement au soleil et contrôle d’impression.')),
('Utiliser l’application','Quatre étapes, puis un rapport.',
 tab(['Étape','Ce qu’on fait'],[['Objet','déposer le fichier, vérifier l’unité et la taille, orienter le nez face au vent'],['Air','vitesse, altitude ou eau, sol, précision, lancer la soufflerie'],['Structure','matière, plein ou creux, fixations, forces ajoutées'],['Polaire','balayer l’incidence : finesse, décrochage, stabilité'],['Rapport','page HTML, CSV, image et champ 3D pour ParaView']])
 +h2('En ligne de commande')+p('<code>aerolab essais avion.stl --vitesse 20 --incidence 3 --materiau PLA</code> fait tout d’un coup. <code>aerolab --help</code> liste les options.')
 +h2('Depuis Claude')+p('Le skill <code>/aerolab</code> (dossier <code>skill/aerolab</code>) assemble les pièces, lance les essais et commente les résultats.')),
('Comment ça marche : l’air','Méthode Lattice Boltzmann sur la puce graphique.',
 p('L’air est découpé en petites cellules. La méthode D3Q27 à cumulants calcule, sur le GPU avec Metal, comment il se déplace d’une cellule à l’autre. De 4 à 6 grilles emboîtées sont de plus en plus fines près de l’objet. Les parois sont interpolées et une loi de paroi de Reichardt représente la couche limite. Environ 200 millions de cellules sont mises à jour par seconde sur un M2.')
 +h2('Matière')+p('Éléments finis sur une grille cartésienne avec cellules coupées, intégrées sur la vraie géométrie : aucun maillage à préparer. En vol libre, l’accélération de l’avion équilibre les efforts.')
 +h2('Géométrie')+p('Les fichiers imparfaits sont acceptés : trous, faces retournées, pièces qui se chevauchent, parois plus fines qu’une cellule.')),
('L’architecture du code','Environ 17 700 lignes de Rust en cinq modules.',
 flux(('aero_geom','lecture et nettoyage'),('aero_cfd','soufflerie GPU'),('aero_fem','contraintes'),('aero_render','image 3D'),('aerolab','interface et commandes'))
 +tab(['Module','Rôle'],[['aero_geom','STL et OBJ, nettoyage, découpage en cellules, modèles d’exemple'],['aero_cfd','Lattice Boltzmann, grilles emboîtées, efforts'],['aero_fem','éléments finis, attaches, cas de charge'],['aero_render','rendu 3D : fumée, lignes, coupes, tourbillons'],['aerolab','interface, ligne de commande, assemblage, rapport']])
 +p('Repère : X dans le sens du vent, Z vers le haut. On incline l’objet, jamais le vent, comme dans une vraie soufflerie.')),
('Ce qu’on peut croire','Mesuré avec le programme livré sur un Mac M2.',
 tab(['Cas','Publié','Aperçu','Normal'],[['Sphère, Re 1 000','0,46 à 0,48','0,47','—'],['Cube face au vent','1,05','1,07','1,13'],['Corps d’Ahmed, 25°','0,285 à 0,299','0,34','0,291'],['Aile NACA 0012, portance à 4°','0,296 à 0,312','0,279','0,321'],['Aile NACA 0012, portance à 12°','0,888 à 0,936','0,559','0,939'],['Sphère lisse, Re 1 000 000','0,10 à 0,20','0,04 (faux)','0,02 (faux)']])
 +tab(['Cas de structure','Écart à la théorie'],[['Poutre encastrée','moins de 1 %'],['Poutre tournée de 30°','environ 5 %'],['Plaque percée','1 à 6 %'],['Sphère creuse sous pression','1,5 %']])
 +h2('Limites')+ul('Corps ronds et lisses à grande vitesse : traînée fausse.','Formes très fines : traînée trop forte.','Pas au-delà de Mach 0,3 ; pas d’hélices en rotation, de vibrations ni de fatigue.','Une impression 3D rompt entre ses couches bien avant la limite d’un matériau homogène.')
 +p('Détail et sources dans <code>docs/VALIDATION.md</code>.')),
('Installer et recompiler','Sur un Mac à puce Apple.',
 p('L’application prête à l’emploi est jointe à la version publiée du dépôt (onglet <b>Releases</b>). Pour la refaire : <code>scripts/empaqueter.sh</code>, avec Rust 1.95 ou plus. Tests : <code>cargo test --release --workspace</code>.')),
    ]
    construire(R/'docs/AEROLAB-document-technique.pdf',R,'AéroLab','Soufflerie numérique et calcul de contraintes sur Mac',g('aile-fumee'),'AéroLab · décembre 2026',A,C)
I=lambda n:str(R/f'docs/img/{n}.jpg'); T='/private/tmp/claude-501/s/149755549618/scratchpad/'
def img(n,t,sous,d=7): return dict(type='image',duree=d,image=I(n),titre=t,sous=sous)
def public():
    S=[dict(type='titre',duree=6,titre='AéroLab',sous='Une soufflerie sur ton Mac',image=I('aile-fumee')),
    img('voiture-fumee','Dépose un objet 3D','Une voiture, un avion, un drone, une pièce.'),
    img('voiture-pression','Regarde l’air pousser','En orange il appuie, en bleu il aspire.'),
    img('drone-fumee','Suis la fumée','Comme dans une vraie soufflerie.'),
    img('aile-tourbillons','Vois les tourbillons','Ce qui freine devient visible.'),
    img('aile-contraintes','Trouve où ça force','Avant d’imprimer, et avant que ça casse.',8),
    dict(type='flux',duree=9,titre='En quatre étapes',blocs=[('Objet','dépose ton fichier'),('Air','choisis la vitesse'),('Matière','PLA, PETG, bois…'),('Bilan','défauts et idées')]),
    dict(type='titre',duree=6,titre='AéroLab',sous='Une aide pour concevoir, pas une certification.',image=I('fusee-ecoulement'))]
    video.construire(R/'docs/video/AEROLAB-presentation.mp4',S,AV,controle=T+'ae_v1.jpg')
def technique():
    S=[dict(type='titre',duree=6,titre='AéroLab',sous='La technique : Lattice Boltzmann sur GPU et éléments finis, en Rust',image=I('aile-pression')),
    dict(type='flux',duree=10,titre='La chaîne de calcul',sous='Du fichier au bilan',blocs=[('aero_geom','lecture, nettoyage, voxels'),('aero_cfd','écoulement sur le GPU'),('Sondes','pression et frottement par triangle'),('aero_fem','contraintes et flèches'),('aero_render','image 3D'),('Rapport','HTML, CSV, ParaView')]),
    dict(type='fiche',duree=10,titre='L’air',image=I('aile-ecoulement'),lignes=[('Méthode','Lattice Boltzmann D3Q27 à cumulants'),('Grilles','4 à 6 niveaux emboîtés'),('Parois','interpolées, loi de Reichardt'),('Vitesse (M2)','environ 200 millions de cellules par seconde')]),
    dict(type='fiche',duree=10,titre='La matière',image=I('drone-contraintes'),lignes=[('Méthode','éléments finis, cellules coupées'),('Maillage','aucun à préparer'),('Vol libre','l’accélération équilibre les efforts'),('Impression 3D','45 % de résistance entre couches')]),
    dict(type='chiffres',duree=10,titre='Validation',image=I('aile-fumee'),valeurs=[('0,291','Cx du corps d’Ahmed à 25° (publié : 0,285 à 0,299)'),('0,321','portance NACA 0012 à 4° (publié : 0,296 à 0,312)'),('< 1 %','d’écart sur une poutre encastrée'),('1,5 %','sur une sphère sous pression'),('17 700','lignes de Rust'),('5','modules')]),
    dict(type='fiche',duree=10,titre='Les limites',image=I('voiture-tourbillons'),lignes=[('Sphère lisse à grande vitesse','traînée fausse'),('Formes très fines','traînée trop forte'),('Hors domaine','au-delà de Mach 0,3, hélices en rotation'),('Matière','élastique, homogène : pas les couches')]),
    dict(type='titre',duree=6,titre='Vérifier avant de croire',taille=80,sous='Détail et sources dans docs/VALIDATION.md',image=I('aile-contraintes'))]
    video.construire(R/'docs/video/AEROLAB-technique.mp4',S,AV,controle=T+'ae_v2.jpg')
if __name__=='__main__':
    for q in sys.argv[1:] or ['pdf','public','technique']: globals()[q]()
