# -*- coding: utf-8 -*-
"""Angles des 3 servos pour une inclinaison du plateau (data.txt de solveEquation.py).

data.txt : une ligne "alpha|beta#angleA|angleB|angleC" par inclinaison, grille au pas
de 0,2°. Interpolation bilinéaire (pas de marches de 0,2°) quand la grille est
complète, sinon arrondi au pas de la grille.
"""
import numpy as np

from . import config

SERVO_MIN = 20.0          # position basse des moteurs (butée mécanique), °


class Cinematique:
    def __init__(self, chemin=None):
        chemin = chemin or config.chemin("data")
        with open(chemin, "r", encoding="utf-8") as f:
            lignes = f.read().splitlines()
        lignes = lignes[1:-11]
        self.table = {}
        for l in lignes:
            cle, val = l.split("#")
            a, b = cle.split("|")
            self.table[(float(a), float(b))] = tuple(float(v) for v in val.split("|"))

        # Inclinaison max = celle de data.txt (30° au plus). Un data.txt dont des
        # angles passent sous SERVO_MIN est écrêté, et l'inclinaison max réduite.
        bas = [k for k, v in self.table.items() if min(v) < SERVO_MIN]
        if bas:
            print(f"⚠ data.txt contient {len(bas)} positions avec un moteur < {SERVO_MIN:g}° : "
                  "écrêtées. Régénérer data.txt avec solveEquation.py (SERVO_MIN = 20).")
            for k in bas:
                self.table[k] = tuple(max(v, SERVO_MIN) for v in self.table[k])
            amax = min(a for (a, b) in bas) - 0.2
            self.alphaMax = min(max(a for (a, b) in self.table), 30.0, amax)
        else:
            self.alphaMax = min(max(a for (a, b) in self.table), 30.0)
        print(f"Inclinaison max du plateau : {self.alphaMax:.1f}°")

        self.interpolation = False
        try:
            self._gA = sorted({a for (a, b) in self.table})
            self._gB = sorted({b for (a, b) in self.table})
            self._pasA = round(self._gA[1] - self._gA[0], 6)
            self._pasB = round(self._gB[1] - self._gB[0], 6)
            g = np.empty((len(self._gA), len(self._gB), 3))
            for i, a in enumerate(self._gA):
                for j, b in enumerate(self._gB):
                    g[i, j] = self.table[(a, b)]
            self._grille = g
            self._nB360 = int(round(360 / self._pasB))
            self.interpolation = self._gA[0] == 0 and self._gB[0] == 0 and len(self._gB) > self._nB360
            print(f"Interpolation data.txt : {'ACTIVE' if self.interpolation else 'inactive'} "
                  f"(grille {len(self._gA)} × {len(self._gB)}, pas {self._pasA:g}° × {self._pasB:g}°)")
        except Exception as e:
            print("Interpolation data.txt impossible, arrondi au pas de la grille :", e)

    @property
    def plat(self):
        """Angles servo du plateau à plat (alpha = 0)."""
        return self.table[(0.0, 0.0)]

    def angles(self, alpha, beta):
        """Angles servo (A, B, C) pour une inclinaison alpha (°) dans la direction beta (°)."""
        if not self.interpolation:
            a = round(round(alpha / 0.2) * 0.2, 1)
            b = round(round((beta % 360) / 0.2) * 0.2, 1)
            return self.table[(a, b)]
        a = min(max(float(alpha), 0.0), self.alphaMax) / self._pasA
        b = (float(beta) % 360.0) / self._pasB
        ia, ib = int(a), int(b)
        if ia >= len(self._gA) - 1:
            ia, fa = len(self._gA) - 2, 1.0
        else:
            fa = a - ia
        if ib >= self._nB360:
            ib, fb = self._nB360 - 1, 1.0
        else:
            fb = b - ib
        g = self._grille
        v = ((1 - fa) * (1 - fb) * g[ia, ib] + fa * (1 - fb) * g[ia + 1, ib]
             + (1 - fa) * fb * g[ia, ib + 1] + fa * fb * g[ia + 1, ib + 1])
        return (round(float(v[0]), 2), round(float(v[1]), 2), round(float(v[2]), 2))
