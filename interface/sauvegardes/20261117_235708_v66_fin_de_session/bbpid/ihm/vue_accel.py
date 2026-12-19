# -*- coding: utf-8 -*-
"""Fenêtre « Accéléromètre en direct » (v65b) — reprise de test_accel.py, intégrée :
les mesures arrivent par la liaison série de l'interface (pas de port à libérer).

Brut X, Y, Z (pas ADC), tension (V, AREF 3,3 V), accélération (g, avec l'étalonnage
6 faces s'il existe), |g|, inclinaison du plateau, débit des mesures, courbe des
10 dernières secondes et diagnostic automatique."""
import time
import tkinter as tk
from math import sqrt

import numpy as np

from .theme import UI, Bouton

AREF = 3.3
HIST_S = 10.0
COUL = ("#ff6b6b", "#51cf66", "#4dabf7")


class FenetreAccel:
    def __init__(self, app):
        self.app = app
        self.acc = app.b.accel
        self.actif = True
        self.n0, self.t0, self.hz = self.acc.n, time.time(), 0.0
        w = self.win = tk.Toplevel(app.root)
        w.title("Accéléromètre ADXL335 — valeurs en direct")
        w.configure(bg=UI["bg"])
        w.transient(app.root)
        w.protocol("WM_DELETE_WINDOW", self.fermer)
        g = tk.Frame(w, bg=UI["bg"], padx=12, pady=10)
        g.pack(fill="x")
        for c, t in enumerate(("", "brut (pas)", "tension (V)", "accél. (g)")):
            tk.Label(g, text=t, font=("Segoe UI", 9), fg=UI["muted"], bg=UI["bg"], width=12).grid(row=0, column=c)
        self.lbl = []
        for i, axe in enumerate("XYZ"):
            tk.Label(g, text=axe, font=("Consolas", 13, "bold"), fg=COUL[i], bg=UI["bg"]).grid(row=i + 1, column=0)
            ligne = [tk.Label(g, text="—", font=("Consolas", 13), fg=UI["fg"], bg=UI["bg"], width=12)
                     for _ in range(3)]
            for c, l in enumerate(ligne):
                l.grid(row=i + 1, column=c + 1)
            self.lbl.append(ligne)
        self.lblBilan = tk.Label(w, text="", font=("Consolas", 12, "bold"), fg=UI["fg"], bg=UI["bg"])
        self.lblBilan.pack(pady=(2, 0))
        self.lblPlateau = tk.Label(w, text="", font=("Consolas", 10), fg=UI["info"], bg=UI["bg"])
        self.lblPlateau.pack()
        self.cv = tk.Canvas(w, width=640, height=220, bg="#1a1d20", highlightthickness=0)
        self.cv.pack(padx=12, pady=8)
        self.lblDiag = tk.Label(w, text="", font=("Segoe UI", 10), fg=UI["warning"], bg=UI["bg"],
                                wraplength=640, justify="left")
        self.lblDiag.pack(fill="x", padx=12)
        fb = tk.Frame(w, bg=UI["bg"])
        fb.pack(pady=8)
        Bouton(fb, text="Relancer l'envoi (a 1)", command=app.b.servos.envoyerAccel,
               style="light-outline").pack(side="left", padx=4)
        Bouton(fb, text="Fermer", command=self.fermer, style="secondary").pack(side="left", padx=4)
        self.maj()

    # -------------------------------------------------------------------------------------
    def maj(self):
        if not self.actif:
            return
        acc, now = self.acc, time.time()
        if now - self.t0 >= 1.0:
            self.hz, self.n0, self.t0 = (acc.n - self.n0) / (now - self.t0), acc.n, now
        if not acc.actif:
            self.lblDiag.config(text="Accéléromètre désactivé : cocher « Actif » dans la page Niveau.",
                                fg=UI["warning"])
        elif acc.firmware is False:
            self.lblDiag.config(text="Le firmware ne connaît pas la commande « a » : téléverser "
                                     "arduino3servoTest_v3.ino.", fg=UI["danger"])
        elif not self.app.b.servos.connecte:
            self.lblDiag.config(text="Arduino non connecté.", fg=UI["warning"])
        elif not acc.present:
            self.lblDiag.config(text="Aucune mesure reçue : « Relancer l'envoi », ou débrancher / "
                                     "rebrancher l'USB puis reconnecter.", fg=UI["warning"])
        else:
            m = acc.moyenne(0.3)
            volts = m * AREF / 1023
            gs = (m - acc.zero) / acc.sens
            for i in range(3):
                self.lbl[i][0].config(text=f"{m[i]:7.1f}")
                self.lbl[i][1].config(text=f"{volts[i]:6.3f}")
                self.lbl[i][2].config(text=f"{gs[i]:+6.3f}")
            n = float(sqrt(gs @ gs))
            self.lblBilan.config(text=f"|g| = {n:5.3f}   ·   {self.hz:4.0f} mesures/s   ·   "
                                      + ("étalonné" if acc.etalonne else "valeurs nominales"))
            self.lblPlateau.config(text=f"plateau : {acc.alpha:5.2f}° vers β {acc.beta:5.1f}°"
                                        + ("" if acc.oriente else " (non orienté)")
                                        + ("" if acc.ref is not None else " · zéro théorique"))
            self.lblDiag.config(**self._diagnostic(m, n))
            self._courbe()
        self.win.after(100, self.maj)

    def _diagnostic(self, m, n):
        if max(m) < 5:
            return dict(text="Tout à 0 : module non alimenté (Vin / GND) ou X, Y, Z non reliés à A0-A2.",
                        fg=UI["danger"])
        if min(m) > 1015:
            return dict(text="Tout à 1023 : référence AREF à ~0 V, vérifier le pont 3V3 (ou 3Vo) -> AREF.",
                        fg=UI["danger"])
        if not 0.9 < n < 1.1:
            return dict(text=f"|g| = {n:.2f} (1,00 attendu au repos) : étalonnage 6 faces à refaire, "
                             "ou plateau en mouvement.", fg=UI["warning"])
        return dict(text="✔ Capteur cohérent (|g| ≈ 1).", fg=UI["success"])

    def _courbe(self):
        cv, acc = self.cv, self.acc
        cv.delete("all")
        w, h = int(cv["width"]), int(cv["height"])
        y = lambda g: h / 2 - g * (h / 2 - 12) / 1.5      # ±1,5 g
        for gv in (-1, 0, 1):
            cv.create_line(0, y(gv), w, y(gv), fill="#343a40", dash=(2, 4) if gv else ())
            cv.create_text(4, y(gv) - 7, text=f"{gv:+d} g", fill="#868e96", anchor="w", font=("Consolas", 8))
        if len(acc.hist) < 2:
            return
        H = np.array(acc.hist, float)
        t1 = H[-1, 0]
        H = H[H[:, 0] > t1 - HIST_S]
        pas = max(1, len(H) // w)
        H = H[::pas]
        xs = w - (t1 - H[:, 0]) / HIST_S * w
        for i in range(3):
            g = (H[:, i + 1] - acc.zero[i]) / acc.sens[i]
            xy = np.column_stack([xs, y(g)]).ravel().tolist()
            if len(xy) >= 4:
                cv.create_line(*xy, fill=COUL[i], width=1.5)

    def fermer(self):
        self.actif = False
        try:
            self.win.destroy()
        except Exception:
            pass
        self.app.vueAccel = None
