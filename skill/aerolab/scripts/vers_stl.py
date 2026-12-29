#!/usr/bin/env python3
"""Réunit des maillages en un seul STL binaire, sans changer leur position.

  vers_stl.py SORTIE.stl ENTREE...            fichiers lus par trimesh (glb, 3mf, obj, ply, off, stl...)
  vers_stl.py SORTIE.stl modele.pkl [--sauf CLE=VALEUR ...] [--que MOTIF]

Un .pkl doit contenir un dictionnaire {nom: {"v": sommets (n, 3), "t": triangles (m, 3), ...}}.
--sauf écarte les pièces dont le champ CLE vaut VALEUR (ex. --sauf achat=True --sauf grp=elec) ; --que garde les noms qui
correspondent au motif (expression régulière). N'ouvrir que des .pkl produits par le projet lui-même : en lire un exécute du code.
"""
import argparse, pickle, re, sys
import numpy as np


def charger(chemin, sauf, que):
    if chemin.endswith(".pkl"):
        with open(chemin, "rb") as f:
            pieces = pickle.load(f)
        for nom, p in pieces.items():
            if que and not re.search(que, nom):
                continue
            if any(str(p.get(k)) == v for k, v in sauf):
                continue
            yield nom, np.asarray(p["v"], float), np.asarray(p["t"], int)
    else:
        import trimesh
        scene = trimesh.load(chemin, force="scene")
        for m in scene.dump():
            if isinstance(m, trimesh.Trimesh):
                yield chemin, np.asarray(m.vertices, float), np.asarray(m.faces, int)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("sortie")
    a.add_argument("entrees", nargs="+")
    a.add_argument("--sauf", action="append", default=[], metavar="CLE=VALEUR")
    a.add_argument("--que", metavar="MOTIF")
    o = a.parse_args()
    sauf = [tuple(s.split("=", 1)) for s in o.sauf]
    pieces = [p for e in o.entrees for p in charger(e, sauf, o.que)]
    if not pieces:
        sys.exit("Aucune pièce retenue.")
    tri = np.concatenate([v[t] for _, v, t in pieces]).astype("<f4")
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-30)
    d = np.zeros(len(tri), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    d["n"], d["v"] = n, tri
    with open(o.sortie, "wb") as f:
        f.write(b"aerolab".ljust(80, b" ") + np.uint32(len(d)).tobytes() + d.tobytes())
    lo, hi = tri.min((0, 1)), tri.max((0, 1))
    print(f"{len(pieces)} pièces, {len(d)} triangles -> {o.sortie}")
    print("dimensions", (hi - lo).round(2).tolist(), "de", lo.round(1).tolist(), "à", hi.round(1).tolist())


if __name__ == "__main__":
    main()
