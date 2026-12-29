"""Petite boîte à outils pour dessiner une pièce en Python (mm, Z vers le haut) et l'écrire en STL étanche.

    from atelier import *
    p = plaque(80, 40, 4, r=6) + nervure((0, 0, 4), 30, 30, 4) - trou(5, 10, (20, 10, -1))
    ecrire("piece.stl", p)

Lancer : uv run --offline --no-project --python 3.11 --with manifold3d --with numpy python piece.py
"""
import numpy as np
from manifold3d import CrossSection, JoinType, Manifold

FACETTES = 64  # par tour, pour les ronds


def _contour(points):
    p = [np.asarray(points, float)]
    return CrossSection.even_odd(p) if hasattr(CrossSection, "even_odd") else CrossSection(p)


def plaque(x, y, z, r=0.0, centre=(0, 0, 0)):
    """Pavé à coins verticaux arrondis (rayon r), posé sur centre[2]."""
    s = CrossSection.square((x - 2 * r, y - 2 * r), True)
    return Manifold.extrude(s.offset(r, JoinType.Round, 2.0, FACETTES) if r else s, z).translate(centre)


def cylindre(d, h, centre=(0, 0, 0), axe="z"):
    m = Manifold.cylinder(h, d / 2, d / 2, FACETTES)
    m = {"x": m.rotate((0, 90, 0)), "y": m.rotate((-90, 0, 0)), "z": m}[axe]
    return m.translate(centre)


trou = cylindre


def tube(d, epaisseur, h, centre=(0, 0, 0)):
    return cylindre(d, h, centre) - cylindre(d - 2 * epaisseur, h + 2, (centre[0], centre[1], centre[2] - 1))


def profil(points, epaisseur, plan="xz", centre=(0, 0, 0)):
    """Extrude un contour 2D : plan "xy" (vers Z), "xz" (vers Y, centré)."""
    m = Manifold.extrude(_contour(points), epaisseur)
    if plan == "xz":
        m = m.rotate((90, 0, 0)).translate((0, epaisseur / 2, 0))
    return m.translate(centre)


def nervure(coin, longueur, hauteur, epaisseur):
    """Triangle de renfort dans le plan XZ, angle droit en `coin`."""
    return profil([(0, 0), (longueur, 0), (0, hauteur)], epaisseur, centre=coin)


def conge(rayon, longueur, centre=(0, 0, 0)):
    """Quart de rond concave le long de Y, à ajouter dans un angle entre un sol (Z) et un mur (X), angle en `centre`."""
    m = plaque(rayon, longueur, rayon, centre=(rayon / 2, 0, 0)) - cylindre(2 * rayon, longueur + 2, (rayon, -longueur / 2 - 1, rayon), "y")
    return m.translate(centre)


def ecrire(chemin, m):
    parts = m.decompose()
    g = m.to_mesh()
    t = np.asarray(g.vert_properties)[:, :3][np.asarray(g.tri_verts)].astype("<f4")
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-30)
    d = np.zeros(len(t), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    d["n"], d["v"] = n, t
    with open(chemin, "wb") as f:
        f.write(b"atelier".ljust(80) + np.uint32(len(d)).tobytes() + d.tobytes())
    b = m.bounding_box()
    print(f"{chemin} : {b[3]-b[0]:.1f} x {b[4]-b[1]:.1f} x {b[5]-b[2]:.1f} mm, {m.volume()/1000:.1f} cm3, {len(parts)} morceau(x)")
