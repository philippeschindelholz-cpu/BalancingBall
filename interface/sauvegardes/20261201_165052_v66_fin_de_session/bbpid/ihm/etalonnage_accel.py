# -*- coding: utf-8 -*-
"""Étalonnage 6 faces de l'ADXL335 (v65) : poser le module (ou le plateau retourné…)
successivement X vers le haut, X vers le bas, puis Y, puis Z, immobile, et
« Capturer » à chaque fois (moyenne 1 s). zero = (max+min)/2, sens = (max-min)/2
par axe. Le plus simple : AVANT de coller le module sous le plateau, sur une table,
câble branché."""
import tkinter as tk
from tkinter import ttk

import numpy as np

from ..accel import etalonnage6Faces
from .theme import UI, Bouton, Texte

FACES = ("+X (X vers le haut)", "−X", "+Y", "−Y", "+Z (composants vers le haut)", "−Z")


class FenetreEtalonnageAccel:
    def __init__(self, app):
        self.app = app
        self.acc = app.b.accel
        self.mesures = []
        w = self.win = tk.Toplevel(app.root)
        w.title("Accéléromètre — étalonnage 6 faces")
        w.transient(app.root)
        w.protocol("WM_DELETE_WINDOW", self.fermer)
        f = ttk.Frame(w, padding=10)
        f.pack(fill="both", expand=True)
        Texte(f, justify="left", wraplength=420, text=(
            "Poser le module immobile, chaque axe vers le haut puis vers le bas (6 positions, "
            "ordre libre), et cliquer « Capturer » à chaque fois. Les flèches X / Y sont "
            "imprimées sur le module ; Z sort du circuit, côté composants.")).pack(anchor="w")
        self.lblVal = Texte(f, "", font=("Consolas", 11, "bold"), justify="left")
        self.lblVal.pack(anchor="w", pady=(8, 2))
        self.lblListe = Texte(f, "", font=("Consolas", 9), justify="left", fg=UI["muted"])
        self.lblListe.pack(anchor="w")
        fb = ttk.Frame(f)
        fb.pack(fill="x", pady=(8, 0))
        Bouton(fb, text="Capturer", command=self.capturer, style="success", width=10).pack(side="left")
        Bouton(fb, text="Effacer", command=self.effacer, style="light-outline").pack(side="left", padx=6)
        self.BCalc = Bouton(fb, text="Calculer et enregistrer", command=self.calculer, style="primary")
        self.BCalc.pack(side="left", padx=6)
        Bouton(fb, text="Fermer", command=self.fermer, style="secondary").pack(side="right")
        self.lblRes = Texte(f, "", justify="left", wraplength=420, font=("Consolas", 9))
        self.lblRes.pack(anchor="w", pady=(8, 0))
        self.actif = True
        self.maj()

    def maj(self):
        if not self.actif:
            return
        acc = self.acc
        if acc.present:
            m = acc.moyenne(0.2)
            g = (m - acc.zero) / acc.sens
            self.lblVal.config(text=f"brut  X {m[0]:6.1f}  Y {m[1]:6.1f}  Z {m[2]:6.1f}\n"
                                    f"g     X {g[0]:+5.2f}  Y {g[1]:+5.2f}  Z {g[2]:+5.2f}",
                               fg=UI["fg"])
        else:
            self.lblVal.config(text=acc.texte(), fg=UI["warning"])
        lignes = [f"{i + 1}. X {v[0]:6.1f}  Y {v[1]:6.1f}  Z {v[2]:6.1f}" for i, v in enumerate(self.mesures)]
        self.lblListe.config(text="\n".join(lignes) or "aucune position capturée")
        self.BCalc.config(state="normal" if len(self.mesures) >= 6 else "disabled")
        self.win.after(150, self.maj)

    def capturer(self):
        m = self.acc.moyenne(1.0)
        if m is None or not self.acc.present:
            self.lblRes.config(text="pas de mesure (Arduino connecté ? firmware v3 ?)", fg=UI["danger"])
            return
        self.mesures.append(m)
        self.lblRes.config(text=f"position {len(self.mesures)} capturée", fg=UI["muted"])

    def effacer(self):
        self.mesures.clear()
        self.lblRes.config(text="", fg=UI["muted"])

    def calculer(self):
        try:
            zero, sens = etalonnage6Faces(self.mesures)
        except ValueError as e:
            self.lblRes.config(text=f"incomplet : {e}", fg=UI["danger"])
            return
        acc = self.acc
        acc.zero, acc.sens, acc.etalonne = np.array(zero), np.array(sens), True
        acc.sauver()
        self.lblRes.config(text=(
            "✔ enregistré (reglage_accel.json)\n"
            f"zéro  X {zero[0]:6.1f}  Y {zero[1]:6.1f}  Z {zero[2]:6.1f}  (511,5 théorique)\n"
            f"sens  X {sens[0]:6.1f}  Y {sens[1]:6.1f}  Z {sens[2]:6.1f}  pas/g (102,3 théorique)"),
            fg=UI["success"])

    def fermer(self):
        self.actif = False
        try:
            self.win.destroy()
        except Exception:
            pass
        self.app.etalAccel = None
