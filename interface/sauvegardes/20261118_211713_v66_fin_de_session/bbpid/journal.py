# -*- coding: utf-8 -*-
"""Enregistrement CSV d'un essai (mêmes colonnes qu'interface.py : les analyses
existantes relisent ces fichiers)."""
import csv
import os
import time
from math import sqrt

import numpy as np

from . import config

COLONNES = ["t", "detected", "x", "y", "consigneX", "consigneY", "error", "alpha", "beta",
            "Kp", "Ki", "Kd", "dt", "startBalanceBall", "offA", "offB", "offC", "axeS", "phi0",
            "servoA", "servoB", "servoC", "iA_mA", "iB_mA", "iC_mA",
            "comp", "remp", "solid", "r_px", "periode_ms", "lum", "masque_pct",
            "acc_alpha", "acc_beta"]           # v65 : inclinaison mesurée (ADXL335), vide sinon


class JournalCSV:
    def __init__(self):
        self.f = None
        self.w = None
        self.t0 = 0.0
        self.n = 0
        self._tFlush = 0.0

    @property
    def actif(self):
        return self.w is not None

    def demarrer(self):
        os.makedirs(config.LOGS, exist_ok=True)
        chemin = os.path.join(config.LOGS, "pid_log_" + time.strftime("%Y%m%d_%H%M%S") + ".csv")
        self.f = open(chemin, "w", newline="", encoding="utf-8")
        self.w = csv.writer(self.f)
        self.w.writerow(COLONNES)
        self.t0 = time.time()
        self.n = 0
        print("Enregistrement CSV démarré :", chemin)
        return chemin

    def arreter(self):
        """Ferme le fichier ; renvoie son chemin (ou None)."""
        if self.f is None:
            return None
        chemin = self.f.name
        self.f.close()
        print(f"Enregistrement CSV arrêté ({self.n} lignes) :", chemin)
        self.f = self.w = None
        return chemin

    def echantillon(self, b, detecte):
        """b : la Boucle (position, consigne, régulateur, servos, détecteur)."""
        if self.w is None:
            return
        r, s, q = b.reg, b.servos, b.det.qual
        x, y = b.x, b.y
        self.w.writerow([
            round(time.time() - self.t0, 4), int(detecte), int(x), int(y),
            int(r.cx), int(r.cy), round(sqrt((x - r.cx) ** 2 + (y - r.cy) ** 2), 2),
            r.alpha, r.beta, r.kp, r.ki, r.kd, round(b.dt, 4), int(b.enMarche),
            s.offsets[0], s.offsets[1], s.offsets[2], r.axes.S, round(r.axes.phi0, 1),
            s.cmd[0], s.cmd[1], s.cmd[2],
            *["" if np.isnan(v) else round(v) for v in s.courants],
            round(r.compActuelle, 2),
            *["" if q.get(k) is None else round(q[k], 3)
              for k in ("remp", "solid", "r", "periode", "lum", "masque")],
            *(("", "") if not (b.accel.present and np.isfinite(b.accel.alpha))
              else (round(b.accel.alpha, 3), round(b.accel.beta, 1))),
        ])
        self.n += 1
        if time.time() - self._tFlush >= 0.5:
            self.f.flush()
            self._tFlush = time.time()
