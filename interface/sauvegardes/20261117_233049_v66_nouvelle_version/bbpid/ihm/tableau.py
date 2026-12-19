# -*- coding: utf-8 -*-
"""Tableau de bord (v64) : bandeau du haut, toujours visible.

Tuiles : Régulation (gros bouton Démarrer / Arrêter), Balle (position, erreur
instantanée, moyenne et maximum sur 2 s), Plateau (inclinaison, servos), PID
(gains, consigne), Cadence (caméra, calcul, vidéo), Matériel (Arduino, caméra).
Rafraîchi 4 fois par seconde par Application._etat()."""
import time
import tkinter as tk
from collections import deque
from math import hypot
from tkinter import ttk

from .. import config
from .theme import UI, Bouton, styleBouton

FONTE_TITRE = ("Segoe UI", 8, "bold")
FONTE_GROS = ("Segoe UI", 13, "bold")
FONTE_VAL = ("Consolas", 10)
FONTE_PETIT = ("Consolas", 9)
ERR_FENETRE_S = 2.0


class Tuile(tk.Frame):
    """Carte : titre discret en haut, contenu dessous."""

    def __init__(self, parent, titre, clic=None):
        super().__init__(parent, bg=UI["panel"], padx=10, pady=5,
                         highlightthickness=1, highlightbackground=UI["border"])
        self.lblTitre = tk.Label(self, text=titre.upper(), font=FONTE_TITRE, fg=UI["muted"],
                                 bg=UI["panel"], anchor="w")
        self.lblTitre.pack(fill="x")
        self.corps = tk.Frame(self, bg=UI["panel"])
        self.corps.pack(fill="both", expand=True)
        if clic is not None:
            for w in (self, self.lblTitre, self.corps):
                w.bind("<Button-1>", lambda e: clic())
            self.configure(cursor="hand2")

    def ligne(self, font=FONTE_VAL, fg=None, width=None):
        l = tk.Label(self.corps, text="", font=font, fg=fg or UI["fg"], bg=UI["panel"],
                     anchor="w", justify="left", width=width)
        l.pack(fill="x")
        return l


class TableauDeBord(ttk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent)
        self.app = app
        self.err = deque()                 # (t, erreur mm) pendant la régulation
        self.raison = ""                   # dernier arrêt (balle sortie, manuel…)
        self.tRaison = 0.0

        # --- Régulation -----------------------------------------------------------------
        t = Tuile(self, "Régulation")
        t.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        haut = tk.Frame(t.corps, bg=UI["panel"])
        haut.pack(fill="x")
        self.lblEtat = tk.Label(haut, text="●  ARRÊTÉE", font=FONTE_GROS, fg=UI["muted"],
                                bg=UI["panel"], width=10, anchor="w")
        self.lblEtat.pack(side="left")
        self.BMarche = Bouton(haut, text="Démarrer", command=app.basculerRegulation,
                              style="success", width=9)
        self.BMarche.pack(side="left", padx=(8, 0), ipady=3)
        self.lblRaison = t.ligne(FONTE_PETIT, UI["muted"], width=30)

        # --- Balle ------------------------------------------------------------------------
        t = Tuile(self, "Balle (mm)")
        t.grid(row=0, column=1, sticky="nsew", padx=(0, 6))
        self.lblPos = t.ligne(width=24)
        self.lblErr = t.ligne(width=24)
        self.lblErrMoy = t.ligne(FONTE_PETIT, UI["muted"], width=24)

        # --- Plateau ------------------------------------------------------------------------
        t = Tuile(self, "Plateau", clic=lambda: app.montrer("niv"))
        t.grid(row=0, column=2, sticky="nsew", padx=(0, 6))
        self.lblIncl = t.ligne(width=19)
        self.lblServos = t.ligne(FONTE_PETIT, UI["muted"], width=19)
        self.lblOff = t.ligne(FONTE_PETIT, UI["muted"], width=19)

        # --- PID ----------------------------------------------------------------------------
        t = Tuile(self, "PID · consigne", clic=lambda: app.montrer("reg"))
        t.grid(row=0, column=3, sticky="nsew", padx=(0, 6))
        self.lblGains = t.ligne(width=24)
        self.lblConsigne = t.ligne(FONTE_PETIT, UI["muted"], width=24)
        self.lblOptions = t.ligne(FONTE_PETIT, UI["muted"], width=24)

        # --- Cadence ------------------------------------------------------------------------
        t = Tuile(self, "Cadence", clic=lambda: app.montrer("video"))
        t.grid(row=0, column=4, sticky="nsew", padx=(0, 6))
        self.lblCam = t.ligne(width=22)
        self.lblCalc = t.ligne(FONTE_PETIT, UI["muted"], width=22)
        self.lblVid = t.ligne(FONTE_PETIT, UI["muted"], width=22)

        # --- Matériel -----------------------------------------------------------------------
        t = Tuile(self, "Matériel")
        t.grid(row=0, column=5, sticky="nsew", padx=(0, 6))
        self.lblArduino = t.ligne(width=26)
        self.lblCamera = t.ligne(FONTE_PETIT, UI["muted"], width=26)
        self.BConnect = Bouton(t.corps, text="Connexion Arduino", command=app.connecter,
                               style="primary")
        self.BConnect.pack(anchor="w", pady=(2, 0))

        # --- boutons ------------------------------------------------------------------------
        fb = ttk.Frame(self)
        fb.grid(row=0, column=6, sticky="nse")
        self.BCsv = Bouton(fb, text="⏺ CSV", command=app.basculerCSV, style="danger-outline", width=13)
        self.BCsv.pack(fill="x", pady=(0, 3))
        self.BGraph = Bouton(fb, text="Graphiques", command=app.basculerGraphique,
                             style="light-outline", width=13)
        self.BGraph.pack(fill="x", pady=(0, 3))
        Bouton(fb, text="Quitter", command=app.quitter, style="danger-outline",
               width=13).pack(fill="x")
        for c in range(6):
            self.columnconfigure(c, weight=1)

    # -------------------------------------------------------------------------------------
    def surEtat(self, enMarche, raison):
        self.BMarche.configure(text="Arrêter" if enMarche else "Démarrer")
        styleBouton(self.BMarche, "danger" if enMarche else "success")
        if not enMarche and raison:
            self.raison, self.tRaison = raison, time.time()
        if enMarche:
            self.err.clear()

    def ajouter(self, b):
        """Après chaque image traitée : erreur de position pendant la régulation."""
        if not b.enMarche or b.balle is None or b.balle[1] <= 10:
            return
        now = time.time()
        r = b.reg
        self.err.append((now, hypot(b.x - r.cx, b.y - r.cy) * config.MM_PAR_PX))
        while self.err and now - self.err[0][0] > ERR_FENETRE_S:
            self.err.popleft()

    def maj(self, fps, fAff, modeAff):
        a, b = self.app, self.app.b
        r, s, cam = b.reg, b.servos, b.camera
        mm = config.MM_PAR_PX
        vue = b.balle is not None and b.balle[1] > 10

        # régulation
        if b.enMarche:
            txt, col = "●  ACTIVE", UI["success"]
        elif s.connecte:
            txt, col = "●  PRÊTE", UI["warning"]
        else:
            txt, col = "●  ARRÊTÉE", UI["muted"]
        self.lblEtat.config(text=txt, fg=col)
        if b.auto.raison and not b.enMarche:
            self.lblRaison.config(text=b.auto.raison, fg=UI["warning"])
        elif b.bloquants:
            self.lblRaison.config(text="bloquée : " + ", ".join(sorted(b.bloquants)), fg=UI["warning"])
        elif self.raison and not b.enMarche and time.time() - self.tRaison < 30:
            self.lblRaison.config(text=f"dernier arrêt : {self.raison}", fg=UI["muted"])
        elif b.enMarche:
            self.lblRaison.config(text="démarrage auto " + ("actif" if b.auto.actif else "coupé"),
                                  fg=UI["muted"])
        else:
            self.lblRaison.config(text="balle posée = démarrage auto" if b.auto.actif
                                  else "démarrage auto coupé", fg=UI["muted"])

        # balle
        if not cam.ok:
            self.lblPos.config(text="caméra absente", fg=UI["danger"])
            self.lblErr.config(text="")
            self.lblErrMoy.config(text="")
        elif vue:
            x, y = (b.x - config.CX) * mm, (b.y - config.CY) * mm   # mêmes axes que les graphiques
            e = hypot(b.x - r.cx, b.y - r.cy) * mm
            dans = hypot(b.x - r.cx, b.y - r.cy) <= r.toleranceActive()
            self.lblPos.config(text=f"x {x:+6.1f}   y {y:+6.1f}", fg=UI["info"])
            self.lblErr.config(text=f"erreur {e:5.1f}" + ("  (zone)" if dans else ""),
                               fg=UI["success"] if dans else UI["fg"])
        else:
            self.lblPos.config(text="balle non détectée", fg=UI["muted"])
            self.lblErr.config(text="")
        if self.err and cam.ok:
            v = [e for _, e in self.err]
            self.lblErrMoy.config(text=f"moy {sum(v) / len(v):4.1f} · max {max(v):4.1f} (2 s)")
        elif cam.ok:
            self.lblErrMoy.config(text="")

        # plateau
        self.lblIncl.config(text=f"inclinaison {r.alpha:4.1f}°",
                            fg=UI["warning"] if r.alpha > 0.9 * b.cin.alphaMax else UI["fg"])
        self.lblServos.config(text="A {:4.1f}  B {:4.1f}  C {:4.1f}".format(*s.cmd))
        acc = b.accel
        if acc.actif and acc.present:                 # v65 : inclinaison MESURÉE (ADXL335)
            self.lblOff.config(text=f"mesuré {acc.alpha:4.2f}° ADXL",
                               fg=UI["success"] if acc.alpha < 0.3 else UI["info"])
        else:
            self.lblOff.config(text="off " + " ".join(f"{v:+.1f}" for v in s.offsets), fg=UI["muted"])

        # PID / consigne
        self.lblGains.config(text=f"P {r.kp:.2f}  I {r.ki:.3f}  D {r.kd:.2f}")
        m = b.traj.mode
        if m:
            cons = f"{m} {b.traj.rayonMM:.0f} mm · {b.traj.periode:g} s"
        else:
            cx, cy = (r.cx - config.CX) * mm, (r.cy - config.CY) * mm
            cons = "centre" if abs(cx) < 0.5 and abs(cy) < 0.5 else f"point ({cx:+.0f} ; {cy:+.0f})"
        self.lblConsigne.config(text="consigne : " + cons)
        opt = [f"zone {r.tolerance * mm:.0f} mm" if r.tolerance > 0 else "sans zone morte"]
        if r.collageActif:
            opt.append("anti-collage")
        if s.jeu.actif:
            opt.append("jeu")
        self.lblOptions.config(text=" · ".join(opt))

        # cadence
        if cam.ok:
            ok = fps >= 0.8 * max(cam.fps, 1)
            self.lblCam.config(text=f"caméra {cam.fps:4.0f} im/s", fg=UI["fg"])
            self.lblCalc.config(text=f"calcul {fps:4.0f} im/s · {b.calcMs:4.1f} ms",
                                fg=UI["muted"] if ok else UI["warning"])
            self.lblVid.config(text=f"vidéo {fAff:3.0f} im/s · {modeAff}",
                               fg=UI["muted"] if "allégé" not in modeAff else UI["warning"])
        else:
            self.lblCam.config(text="pas de caméra", fg=UI["danger"])
            self.lblCalc.config(text="")
            self.lblVid.config(text="")

        # matériel
        if s.connecte:
            self.lblArduino.config(text=f"●  Arduino {s.liaison.port}", fg=UI["success"])
            if self.BConnect.winfo_ismapped():
                self.BConnect.pack_forget()
        else:
            self.lblArduino.config(text="●  Arduino déconnecté", fg=UI["danger"])
            if not self.BConnect.winfo_ismapped():
                self.BConnect.pack(anchor="w", pady=(2, 0))
        if cam.ok:
            genre = "" if cam.mono is None else (" · mono" if cam.mono else " · couleur")
            self.lblCamera.config(text=f"●  cam {cam.index} {cam.nom[:20]}{genre}", fg=UI["muted"])
        else:
            self.lblCamera.config(text=f"●  caméra {cam.index} absente", fg=UI["danger"])

        # CSV / graphiques
        j = b.journal
        self.BCsv.configure(text="● Arrêter CSV" if j.actif else "⏺ CSV")
        styleBouton(self.BCsv, "danger" if j.actif else "danger-outline")
        self.BGraph.configure(text="Masquer graph." if a.graphVisible else "Graphiques")
