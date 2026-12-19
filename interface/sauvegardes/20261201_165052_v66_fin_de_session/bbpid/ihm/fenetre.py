# -*- coding: utf-8 -*-
"""Fenêtre unique, redimensionnable : tableau de bord en haut (v64), puis trois
panneaux séparés par des poignées déplaçables : vidéo (l'image suit la taille du
panneau), graphiques en onglets (masquables), pages de réglage (menu à 8 boutons).

Toute la boucle tourne dans le fil Tk (leçon v50c) : tour() traite chaque image
caméra (Boucle.pas). v64 : la vidéo et les graphiques ont un BUDGET de temps
(config.AFF_PART / GRAPH_PART) : si l'affichage coûte cher (grand écran, PC lent),
il ralentit au lieu de faire baisser la cadence de la régulation."""
import os
import subprocess
import sys
import time
import tkinter as tk
from math import atan2, degrees, hypot
from tkinter import ttk

import cv2
from PIL import Image, ImageTk

from .. import VERSION, config, sauvegardes
from ..boucle import Boucle
from ..calib_axes import CalibAxes
from ..dribble import Dribble
from ..accel import JeuAccel, NiveauAccel, OrientationAccel
from ..camera import memoriserChoix, suffixeProfil
from ..servos import LiaisonSerie
from ..vision import PERSP_MARGE, PERSP_MIN_POINTS, PERSP_NB_POINTS
from . import banc, calib_camera, theme
from .graphique import Graphiques
from .onglets import (OngletBalle, OngletOutils, OngletRegulation, OngletServos,
                      OngletTrajectoires, OngletVideo)
from .onglets2 import OngletNiveau, OngletReglageFin, OngletSaut
from .tableau import TableauDeBord
from .theme import UI, Bouton, Texte, avertir, confirmer, erreur, styleBouton

LARG_ONGLETS = 420

# pages de réglage : (clé, titre du bouton, classe). Ligne 1 = pendant l'utilisation,
# ligne 2 = mise en service.
PAGES = (("reg", "Régulation", OngletRegulation), ("traj", "Consigne", OngletTrajectoires),
         ("saut", "Saut", OngletSaut), ("niv", "Niveau", OngletNiveau),
         ("fin", "Axes", OngletReglageFin),
         ("balle", "Balle", OngletBalle), ("video", "Caméra", OngletVideo),
         ("servos", "Servos", OngletServos), ("outils", "Outils", OngletOutils))
COLONNES = (len(PAGES) + 1) // 2      # 2 rangées de boutons
MODES_AFF = {"auto": "auto", "fluide": "30 im/s", "eco": "économie"}


class Defilant(ttk.Frame):
    """Cadre à défilement vertical. molette : si donnée, la molette appelle
    molette(+1 / -1) au lieu de faire défiler (onglet Réglage fin)."""

    def __init__(self, parent, largeur, molette=None):
        super().__init__(parent)
        self.molette = molette
        self.c = tk.Canvas(self, width=largeur, height=200, highlightthickness=0, bg=UI["bg"])
        sb = ttk.Scrollbar(self, orient="vertical", command=self.c.yview)
        self.c.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.c.pack(side="left", fill="both", expand=True)
        self.dedans = ttk.Frame(self.c)
        self._id = self.c.create_window(0, 0, window=self.dedans, anchor="nw")
        self.dedans.bind("<Configure>", lambda e: self.c.configure(scrollregion=self.c.bbox("all")))
        self.c.bind("<Configure>", lambda e: self.c.itemconfigure(self._id, width=e.width))
        for w in (self.c, self.dedans):
            w.bind("<Enter>", self._lier)
            w.bind("<Leave>", self._delier)

    def _lier(self, _e):
        self.c.bind_all("<MouseWheel>", lambda e: self._molette(e, 1 if e.delta > 0 else -1))
        self.c.bind_all("<Button-4>", lambda e: self._molette(e, 1))
        self.c.bind_all("<Button-5>", lambda e: self._molette(e, -1))

    def _delier(self, _e):
        for ev in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            self.c.unbind_all(ev)

    def _molette(self, e, sens):
        if self.molette is not None:
            self.molette(sens)
            return
        if isinstance(e.widget, (ttk.Scale, ttk.Combobox, tk.Listbox)):
            return
        if self.dedans.winfo_reqheight() > self.c.winfo_height():
            self.c.yview_scroll(-2 * sens, "units")


class Navigation(ttk.Frame):
    """Menu des pages de réglage : 2 rangées de boutons (tous les titres lisibles,
    contrairement aux onglets qui se tronquaient), la page choisie dessous."""

    def __init__(self, parent, surChange=None):
        super().__init__(parent)
        self.menu = ttk.Frame(self)
        self.menu.pack(fill="x", pady=(0, 6))
        for c in range(COLONNES):
            self.menu.columnconfigure(c, weight=1, uniform="nav")
        self.contenu = ttk.Frame(self)
        self.contenu.pack(fill="both", expand=True)
        self.pages, self.boutons, self.cles = {}, {}, []
        self.active = None
        self.surChange = surChange

    def ajouter(self, cle, titre, page):
        n = len(self.cles)
        b = Bouton(self.menu, text=titre, command=lambda: self.montrer(cle), style="secondary")
        b.grid(row=n // COLONNES, column=n % COLONNES, sticky="ew",
               padx=(0 if n % COLONNES == 0 else 3, 0), pady=(0, 3))
        self.pages[cle], self.boutons[cle] = page, b
        self.cles.append(cle)

    def montrer(self, cle):
        if cle not in self.pages:
            cle = self.cles[0]
        if self.active == cle:
            return
        if self.active is not None:
            self.pages[self.active].pack_forget()
            styleBouton(self.boutons[self.active], "secondary")
        self.pages[cle].pack(fill="both", expand=True)
        styleBouton(self.boutons[cle], "info")
        self.active = cle
        if self.surChange:
            self.surChange(cle)


class Application:
    def __init__(self, cameraSource=None):
        self.root = theme.creerRacine()
        self.root.title("Ball Balancing PID — " + VERSION.split(" (")[0])
        print("Ball Balancing version", VERSION)
        self.b = Boucle(cameraSource)
        self.b.surEtat = self._surEtat
        self.b.reg.surv.surAlerte = lambda e, n: self.root.after(0, self._alerteAxes, e, n)
        self.dribble = Dribble(self.b)
        self.clicRotation = False
        self._tAff = self._tEtat = 0.0
        self._nAff = 0
        self._nIm0 = 0
        self._photo = None
        self._vid = (1.0, 0, 0)                  # échelle, décalage x, y de l'image affichée
        self._majServos = False
        self.seq = {}                            # séquences en cours (calibrations…)
        self.bancFenetre = None
        self.calibCamera = None                  # fenêtre de calibration damier (v62/v64)
        self.etalAccel = None                    # fenêtre d'étalonnage 6 faces (v65)
        self.vueAccel = None                     # fenêtre des valeurs X Y Z en direct (v65b)
        self.vueRebond = None                    # fenêtre du rebond continu (v65e-4)
        self._tRelanceAcc = 0.0
        self._coutAff = 0.0                      # ms par image affichée (moyenne glissante)
        self._coutGraph = 0.0
        self._tGraph = 0.0
        self._camAffichee = False
        self._tBoucle = time.perf_counter()
        self._periodeBoucle = 0.008              # s, moyenne glissante d'un tour
        self.b.servos.surReponse = lambda l: setattr(self, "_majServos", True)
        self.ihm = config.lire("ihm")
        self.modeAff = self.ihm.get("affichage", "auto")
        if self.modeAff not in MODES_AFF:
            self.modeAff = "auto"
        self.affLeger = False
        self._construire()
        self.root.protocol("WM_DELETE_WINDOW", self.quitter)
        self.root.bind("<Return>", self._entree)
        self.root.bind("<KP_Enter>", self._entree)
        self.root.bind("<Escape>", self._echap)
        self.root.bind("<Key>", self._touche)
        self.root.after(1500, self._autoConnexion)
        self.root.after(3000, lambda: sauvegardes.siNouvelleVersion(self._resume()))
        self.root.after(10, self.tour)
        self.root.after(200, self._etat)
        if not self.b.camera.ok:
            self.root.after(800, lambda: self.montrer("video"))

    # === construction ===================================================================
    def _construire(self):
        r = self.root
        r.minsize(900, 560)
        r.geometry(self._geometrieValide(self.ihm.get("geometrie")))
        if self.ihm.get("maximise"):
            try:
                r.state("zoomed")
            except tk.TclError:
                pass
        st = ttk.Style()
        st.configure("TNotebook.Tab", padding=(10, 4))
        st.configure("Graph.TNotebook.Tab", padding=(6, 2))
        main = ttk.Frame(r, padding=(8, 6, 8, 8))
        main.pack(fill="both", expand=True)

        # --- tableau de bord (v64) ----------------------------------------------------------
        self.tableau = TableauDeBord(main, self)
        self.tableau.pack(side="top", fill="x", pady=(0, 6))

        # --- panneaux ----------------------------------------------------------------------
        pw = ttk.Panedwindow(main, orient="horizontal")
        pw.pack(fill="both", expand=True)
        self.pw = pw
        fv = ttk.Frame(pw)
        self.video = tk.Canvas(fv, bg="#000000", highlightthickness=0, cursor="crosshair",
                               width=config.IMG, height=config.IMG)
        self.video.pack(fill="both", expand=True)
        self._idImg = self.video.create_image(0, 0, anchor="nw")
        self.video.bind("<Button-1>", self._clicGauche)
        self.video.bind("<Button-2>", self._clicDroit)
        self.video.bind("<Button-3>", self._clicDroit)
        Texte(fv, "clic gauche = consigne · clic droit sur la balle = couleur · S = saut",
              discret=True, petit=True).pack(fill="x", pady=(2, 0))
        pw.add(fv, weight=3)

        self.graph = Graphiques(pw, self)
        pw.add(self.graph, weight=3)
        self.graphVisible = bool(self.ihm.get("graphique", True))

        nav = Navigation(pw)
        nav.configure(width=LARG_ONGLETS)
        pw.add(nav, weight=0)
        self.nav = nav
        self.onglets = {}
        for cle, titre, cls in PAGES:
            d = Defilant(nav.contenu, LARG_ONGLETS - 20)
            o = cls(d.dedans, self)
            o.pack(fill="both", expand=True)
            nav.ajouter(cle, titre, d)
            self.onglets[cle] = o
            if cle == "fin":
                d.molette = o.pasMolette
        page = self.ihm.get("page", "reg")
        nav.montrer(page if page in nav.pages else "reg")
        if not self.graphVisible:
            pw.forget(self.graph)
        self.root.after(400, self.disposer)

    # --- disposition : positions des poignées en FRACTIONS de la largeur, une
    # disposition avec graphiques (3 panneaux) et une sans (2 panneaux) ; contrôlées
    # (largeurs minimales), sinon disposition par défaut.
    MIN_VIDEO, MIN_GRAPH, MIN_ONGLETS = 260, 320, 400

    def _geometrieValide(self, g):
        """Géométrie enregistrée ramenée dans l'écran (sinon taille par défaut)."""
        import re
        m = re.fullmatch(r"(\d+)x(\d+)\+(-?\d+)\+(-?\d+)", str(g or ""))
        if not m:
            return "1640x880+20+20"
        w, h, px, py = (int(v) for v in m.groups())
        sw, sh = self.root.winfo_screenwidth(), self.root.winfo_screenheight()
        w, h = min(max(w, 900), sw), min(max(h, 560), sh - 40)
        px, py = min(max(px, 0), max(0, sw - w)), min(max(py, 0), max(0, sh - h - 40))
        return f"{w}x{h}+{px}+{py}"

    def _cleDispo(self):
        return "poignees3" if self.graphVisible else "poignees2"

    def disposer(self, defaut=False):
        """Place les poignées (dispositon enregistrée si elle est valable)."""
        self.root.update_idletasks()
        W = self.pw.winfo_width()
        if W < 600:
            self.root.after(200, self.disposer, defaut)
            return
        n = len(self.pw.panes())
        fr = None if defaut else self.ihm.get(self._cleDispo())
        pos = None
        if fr and len(fr) == n - 1:
            pos = [int(f * W) for f in fr]
            larg = [pos[0]] + [pos[i] - pos[i - 1] for i in range(1, len(pos))] + [W - pos[-1]]
            mins = ([self.MIN_VIDEO, self.MIN_GRAPH, self.MIN_ONGLETS] if n == 3
                    else [self.MIN_VIDEO, self.MIN_ONGLETS])
            if any(l < m for l, m in zip(larg, mins)):
                pos = None                                   # disposition abîmée
        if pos is None:
            reste = W - LARG_ONGLETS - 10
            pos = [reste // 2, reste] if n == 3 else [reste]
        try:
            for i, p in enumerate(pos):
                self.pw.sashpos(i, int(p))
        except tk.TclError:
            pass

    def _memoriserDispo(self):
        try:
            W = max(1, self.pw.winfo_width())
            self.ihm[self._cleDispo()] = [round(self.pw.sashpos(i) / W, 4)
                                          for i in range(len(self.pw.panes()) - 1)]
        except Exception:
            pass

    def dispositionParDefaut(self):
        self.ihm.pop("poignees2", None)
        self.ihm.pop("poignees3", None)
        try:
            self.root.state("normal")
        except tk.TclError:
            pass
        self.root.geometry("1640x880+20+20")
        if not self.graphVisible:
            self.basculerGraphique()
        self.root.after(300, lambda: self.disposer(defaut=True))

    def ongletActif(self):
        return self.nav.active

    def montrer(self, cle):
        """Affiche une page de réglage (clic sur une tuile du tableau de bord…)."""
        self.nav.montrer(cle)

    # === boucle ===========================================================================
    def tour(self):
        b = self.b
        try:
            t = time.perf_counter()
            self._periodeBoucle = 0.95 * self._periodeBoucle + 0.05 * min(t - self._tBoucle, 0.1)
            self._tBoucle = t
            if b.pas():
                self.graph.ajouter(b)
                self.tableau.ajouter(b)
            self.dribble.pas()
            now = time.perf_counter()
            if now - self._tAff >= self._intervalle(self._coutAff, config.AFF_PART, config.AFF_HZ):
                self._tAff = now
                if self._afficherVideo():
                    c = (time.perf_counter() - now) * 1000
                    self._coutAff = c if self._coutAff == 0 else 0.8 * self._coutAff + 0.2 * c
            if self.graphVisible:
                now = time.perf_counter()
                if now - self._tGraph >= self._intervalle(self._coutGraph, config.GRAPH_PART, 20):
                    if self.graph.redessiner():
                        self._tGraph = now
                        c = (time.perf_counter() - now) * 1000
                        self._coutGraph = c if self._coutGraph == 0 else 0.8 * self._coutGraph + 0.2 * c
        except Exception as e:
            import traceback
            traceback.print_exc()
            print("Erreur dans la boucle :", e)
        self.root.after(1 if b.camera.ok else 30, self.tour)

    def _intervalle(self, coutMs, part, hzMax):
        """Délai mini entre deux affichages : au plus hzMax par seconde, et l'affichage
        ne doit pas prendre plus que `part` du temps (v64, reprend le principe de la v63)."""
        if self.modeAff == "fluide":
            return 1.0 / hzMax
        if self.modeAff == "eco":
            return max(1.0 / 10, 1.0 / hzMax)
        return max(1.0 / hzMax, coutMs / 1000.0 / part)

    def reglerAffichage(self, mode):
        self.modeAff = mode if mode in MODES_AFF else "auto"
        self.affLeger = False
        self._coutAff = 0.0
        print("Affichage vidéo :", MODES_AFF[self.modeAff])

    def _afficherVideo(self):
        img = self.b.imageAffichee()
        if img is None:
            return False
        cw, ch = self.video.winfo_width(), self.video.winfo_height()
        h, w = img.shape[:2]
        if cw < 20 or ch < 20:
            cw, ch = w, h
        e = min(cw / w, ch / h)
        # mode allégé (auto) : une image trop chère à peindre (> AFF_LEGER_MS) est affichée
        # à l'échelle 1 (ou réduite par 2), sans interpolation fine ; on en sort quand le
        # coût redevient faible (hystérésis)
        if self.modeAff == "auto":
            if not self.affLeger and self._coutAff > config.AFF_LEGER_MS:
                self.affLeger = True
                print(f"Affichage vidéo allégé (peinture {self._coutAff:.0f} ms par image)")
            elif self.affLeger and self._coutAff < 0.35 * config.AFF_LEGER_MS:
                self.affLeger = False
        else:
            self.affLeger = False
        if self.affLeger:
            e = 1.0 if e >= 1.0 else 0.5
        nw, nh = max(1, int(w * e)), max(1, int(h * e))
        if (nw, nh) != (w, h):
            interp = (cv2.INTER_NEAREST if self.affLeger
                      else cv2.INTER_AREA if e < 1 else cv2.INTER_LINEAR)
            img = cv2.resize(img, (nw, nh), interpolation=interp)
        im = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        if self._photo is not None and (self._photo.width(), self._photo.height()) == (nw, nh):
            self._photo.paste(im)                # plus rapide que recréer l'image Tk
        else:
            self._photo = ImageTk.PhotoImage(image=im)
            self.video.itemconfigure(self._idImg, image=self._photo)
        ox, oy = (cw - nw) // 2, (ch - nh) // 2
        if self._vid[1:] != (ox, oy):
            self.video.coords(self._idImg, ox, oy)
        self._vid = (e, ox, oy)
        self._nAff += 1
        return True

    def _modeAffTexte(self):
        if self.modeAff == "auto":
            return "allégé" if self.affLeger else "auto"
        return MODES_AFF[self.modeAff]

    def _etat(self):
        """Tableau de bord et libellés (4 fois par seconde)."""
        b = self.b
        try:
            now = time.time()
            dt = max(now - self._tEtat, 1e-3) if self._tEtat else 0.25
            fps = (b.nImages - self._nIm0) / dt
            fAff = self._nAff / dt
            self._tEtat, self._nIm0, self._nAff = now, b.nImages, 0
            self.tableau.maj(fps, fAff, self._modeAffTexte())
            self._surveillerAccel()
            act = self.ongletActif()
            if act == "reg":
                self.onglets["reg"].majEtat()
            elif act == "niv":
                self.onglets["niv"].majAccel()
            elif act == "saut":
                self.onglets["saut"].maj()
            elif act == "balle":
                self.onglets["balle"].majDiam()
            elif act == "video":
                per = self._periodeBoucle * 1000
                self.onglets["video"].majAffichage(
                    f"vidéo {fAff:.0f} im/s · peinture {self._coutAff:.1f} ms/image · graphiques "
                    f"{self._coutGraph:.1f} ms · tour de boucle {per:.1f} ms"
                    + (" — ALLÉGÉ : image peinte sans mise à l'échelle fine" if self.affLeger else ""),
                    alerte=self.affLeger)
                self._nEtat = getattr(self, "_nEtat", 0) + 1
                if self._nEtat % 4 == 0:              # débit mesuré : 1 fois / s
                    self.onglets["video"].majCamera()
            if not self._camAffichee and (b.camera.mono is not None or not b.camera.ok):
                self._camAffichee = True             # genre / taille connus : page Caméra à jour
                self.onglets["video"].majCamera()
            if self._majServos:
                self._majServos = False
                self.onglets["servos"].majPwm()
                self.onglets["servos"].majStats()
            if b.det.calibInfo != getattr(self, "_calibInfo", None):
                self._calibInfo = b.det.calibInfo
                self.onglets["balle"].majTolerances()
        except Exception as e:
            import traceback
            traceback.print_exc()
            print("Tableau de bord :", e)
        self.root.after(250, self._etat)

    # === régulation ======================================================================
    def basculerRegulation(self):
        b = self.b
        if b.enMarche:
            b.arreter("arrêt manuel")
            return
        ok, msg = b.demarrer()
        if not ok:
            avertir("Avertissement", msg)

    def _surEtat(self, enMarche, raison):
        self.tableau.surEtat(enMarche, raison)

    def rechargerGains(self):
        r = self.b.reg
        g = config.lire("gains")
        if g:
            r.kp, r.ki, r.kd = float(g["P"]), float(g["I"]), float(g["D"])
            o = self.onglets["reg"]
            for s, v in ((o.sP, r.kp), (o.sI, r.ki), (o.sD, r.kd)):
                s.set(v)

    # === souris / clavier ================================================================
    def _versImage(self, e):
        k, ox, oy = self._vid
        return (e.x - ox) / k, (e.y - oy) / k

    def _clicGauche(self, e):
        b = self.b
        x, y = self._versImage(e)
        if b.perspCalib:
            b.perspPts.append((float(x - PERSP_MARGE), float(y - PERSP_MARGE)))
            self.onglets["video"].majPersp(f"point {len(b.perspPts)}/{PERSP_NB_POINTS}", UI["warning"])
            if len(b.perspPts) >= PERSP_NB_POINTS:
                self._finPerspective()
            return
        if not (0 <= x < config.IMG and 0 <= y < config.IMG):
            return
        if self.clicRotation:
            self.clicRotation = False
            dx, dy = x - float(config.CX), y - float(config.CY)
            if hypot(dx, dy) < 40:
                self.onglets["video"].majRotation("clic trop près du centre : recommencer", UI["danger"])
                return
            # bras A du calque à 90° (y vers le bas) ; une rotation +t diminue l'angle de t
            ang = degrees(atan2(dy, dx))
            self.tournerImage(b.red.rotation + ((ang - 90.0 + 180.0) % 360.0 - 180.0))
            return
        if y > 10:
            b.reg.cx, b.reg.cy = float(x), float(y)

    def _clicDroit(self, e):
        if not self.b.perspCalib:
            x, y = self._versImage(e)
            self.b.demandeCouleur = (int(x), int(y))

    def _entree(self, _e=None):
        b = self.b
        if b.perspCalib and len(b.perspPts) >= PERSP_MIN_POINTS:
            self._finPerspective()

    def _echap(self, _e=None):
        b = self.b
        if b.perspCalib:
            b.perspCalib = False
            self.onglets["video"].majPersp()
        if self.clicRotation:
            self.clicRotation = False
            self.onglets["video"].majRotation()

    def _touche(self, e):
        w = e.widget
        if isinstance(w, (tk.Entry, ttk.Entry, ttk.Combobox, tk.Text, tk.Listbox)):
            return                                   # on tape dans un champ
        try:
            if w.winfo_toplevel() is not self.root:
                return
        except Exception:
            return
        if e.keysym in ("s", "S"):
            self.sauter()
        elif self.ongletActif() == "fin":
            self.onglets["fin"].touche(e)

    def _finPerspective(self):
        b = self.b
        b.perspCalib = False
        try:
            residu = b.red.calculerPerspective(b.perspPts)
        except Exception as e:
            self.onglets["video"].majPersp(f"perspective impossible : {e}", UI["danger"])
            return
        b.det.oublierTaille()
        txt = b.red.perspInfo
        if residu > 6:
            self.onglets["video"].majPersp(txt + f"\n⚠ clics peu réguliers (écart {residu:.0f} px) : "
                                                 "recommencer ?", UI["warning"])
        else:
            self.onglets["video"].majPersp(txt)

    def tournerImage(self, nouv):
        b = self.b
        d = b.red.reglerRotation(nouv)
        b.axes.suivreRotation(d)
        b.calqueVisible = True
        self.onglets["video"].majCalque()
        self.majAxes()
        print(f"Rotation image {b.red.rotation:+.1f}° (Δ {d:+.1f}°) -> phi0 {b.axes.phi0:.1f}°")

    def majAxes(self):
        self.onglets["video"].majRotation()
        self.onglets["fin"].maj()
        self.onglets["fin"].majAxes()
        self.b.reg.surv.vider()

    # === saut / dribble ====================================================================
    def sauter(self):
        self.dribble.sauter()

    # === séquences (calibrations) : générateurs qui rendent un délai en ms ==================
    def lancer(self, nom, gen, fin=None):
        self.seq[nom] = gen

        def pas():
            g = self.seq.get(nom)
            if g is None:
                return
            try:
                ms = next(g)
            except StopIteration:
                self.seq.pop(nom, None)
                if fin:
                    fin()
                return
            except Exception as e:
                import traceback
                traceback.print_exc()
                print(f"{nom} : erreur {e}")
                self.seq.pop(nom, None)
                if fin:
                    fin()
                return
            self.root.after(int(ms), pas)
        pas()

    def calibrerAxes(self):
        o = self.onglets["fin"]
        if "axes" in self.seq:
            self.seq["axes_obj"].stop = True
            return
        b = self.b
        if not b.servos.connecte:
            avertir("Calibrer les axes", "L'Arduino n'est pas connecté")
            return
        if b.enMarche:
            avertir("Calibrer les axes", "Arrêter la régulation d'abord.")
            return
        if b.bloquants:
            avertir("Calibrer les axes", "Un outil est déjà en cours : " + ", ".join(b.bloquants))
            return
        if not confirmer("Calibrer les axes",
                         "4 mesures. Pour chacune :\n"
                         " - poser la balle au CENTRE et la lâcher (immobile),\n"
                         " - le plateau s'incline doucement, la balle roule,\n"
                         " - la rattraper et la reposer au centre.\n\n"
                         "Suivre les consignes sous le bouton."):
            return
        cal = CalibAxes(b, statut=lambda t: o.majAxes(t, "warning"))
        self.seq["axes_obj"] = cal
        o.BAxes.config(text="Arrêter la calibration des axes")
        styleBouton(o.BAxes, "danger")

        def fin():
            self.seq.pop("axes_obj", None)
            o.BAxes.config(text="Calibrer les axes (auto)")
            styleBouton(o.BAxes, "info")
            o.majAxes()
            res = cal.resultat
            if cal.stop or res is None:
                o.majAxes("calibration interrompue", "warning")
                return
            if "erreur" in res:
                erreur("Calibrer les axes", res["erreur"])
                return
            if res["ecart"] > 35:
                erreur("Calibrer les axes", res["texte"] + "\n\nMesures incohérentes : NON appliqué. "
                       "Vérifier que la balle roule librement et recommencer.")
                return
            if confirmer("Calibrer les axes", res["texte"] + "\n\nAppliquer et sauvegarder ?"):
                b.axes.regler(S=res["S"], phi0=res["phi0"])
                print(f"Axes appliqués : S={b.axes.S:+d}, phi0={b.axes.phi0:.0f}°")
                self.majAxes()
        self.lancer("axes", cal.generateur(), fin)

    # === accéléromètre ADXL335 (v65) =======================================================
    def accActif(self, actif):
        acc = self.b.accel
        acc.actif = bool(actif)
        acc.sauver()
        self.b.servos.envoyerAccel()
        self.onglets["niv"].majAccel()

    def zeroAccel(self):
        o = self.onglets["niv"]
        acc = self.b.accel
        if not acc.present:
            o.statutAccel("pas de mesure : Arduino connecté ? firmware v3 ? « Actif » coché ?", "danger")
            return
        if not confirmer("Zéro de l'accéléromètre",
                         "Le plateau est-il À NIVEAU maintenant ?\n(niveau à bulle posé dessus, "
                         "réglé à la molette des offsets dans la page Axes)"):
            return
        acc.zeroIci()
        o.statutAccel("✔ zéro mémorisé : inclinaison actuelle = 0°", "success")

    def accCascade(self, actif=None, raz=False, **reglages):
        """v65f : boucle d'inclinaison asservie à l'accéléromètre."""
        acc, bi = self.b.accel, self.b.cascade
        if actif is not None:
            acc.casc["cascade"] = bool(actif)
            bi.raz()
        if raz:
            bi.raz()
        for k, v in reglages.items():
            acc.casc[k] = float(v)
        acc.sauver()
        self.onglets["niv"].majAccel()

    def accCorrection(self, mode):
        """Correction pendant la régulation : "aucune", "lent" (niveau corrigé dans les
        offsets) ou "cascade" (inclinaison asservie). Une seule à la fois."""
        acc = self.b.accel
        acc.nivContinu = mode == "lent"
        if acc.casc["cascade"] != (mode == "cascade"):
            acc.casc["cascade"] = mode == "cascade"
            self.b.cascade.raz()
        acc.sauver()
        self.onglets["niv"].majAccel()

    def jeuAccel(self):
        """v65d : jeu des 3 servos mesuré par l'accéléromètre, puis proposé."""
        def apres(m):
            res = m.resultat
            if not res:
                return
            jeu = self.b.servos.jeu
            prop = [round(r["b"], 1) for r in res]
            lignes = "\n".join(
                f"  {n} : {r['b']:.1f}°  (entre {r['bMin']:.1f} et {r['bMax']:.1f}°, actuel {a:.1f}°)"
                + ("" if r["ok"] else "   ⚠ mesure peu fiable")
                for n, r, a in zip("ABC", res, jeu.jeu))
            if not all(r["ok"] for r in res):
                avertir("Jeu des servos", "Mesure peu fiable sur au moins un servo, rien n'est "
                        "appliqué :\n" + lignes + "\n\nPlateau bien posé sur ses 3 rotules ? "
                        "Accéléromètre bien fixé ?")
                return
            if confirmer("Jeu des servos mesuré par l'accéléromètre",
                         lignes + "\n\nAppliquer ces valeurs à la compensation du jeu ?"):
                jeu.jeu = prop
                jeu.reinit()
                jeu.sauver()
                self.onglets["servos"].majJeu()
                self.onglets["servos"].statutJeu(
                    "jeu appliqué : " + "  ".join(f"{n} {v:.1f}°" for n, v in zip("ABC", prop))
                    + ("" if jeu.actif else "  (compensation du jeu désactivée, page Servos)"),
                    "success")
        self._seqAccel("jeu_acc", JeuAccel, apres, page="servos")

    def _seqAccel(self, cle, classe, apres=None, page="niv"):
        """Séquence de l'accéléromètre (Orienter, Niveau AUTO, jeu) : arrête la régulation,
        bloque les autres outils ; messages et bouton sur la page « page »."""
        o = self.onglets[page]
        statut = o.statutJeu if page == "servos" else o.statutAccel
        boutons = (lambda c: o.majBoutonsJeu(c is not None)) if page == "servos" else o.majBoutonsAccel
        if cle in self.seq:
            self.seq[cle + "_obj"].stop = True
            return
        if self.seq:
            statut("une autre séquence est en cours", "danger")
            return
        if self.b.enMarche:                     # arrêt automatique au lieu d'un refus
            self.b.arreter("accéléromètre")
        m = classe(self.b, self.b.accel, statut=statut)
        self.seq[cle + "_obj"] = m
        self.b.bloquants.add("accéléromètre")
        boutons(cle)

        def fin():
            self.seq.pop(cle + "_obj", None)
            self.b.bloquants.discard("accéléromètre")
            boutons(None)
            if hasattr(o, "maj"):
                o.maj()
            self.onglets["fin"].maj()
            if apres is not None:
                apres(m)
        self.lancer(cle, m.generateur(), fin)

    def orienterAccel(self):
        self._seqAccel("orient", OrientationAccel)

    def niveauAccel(self):
        self._seqAccel("niveau_acc", NiveauAccel)

    def ouvrirVueRebond(self):
        if self.vueRebond is not None:
            self.vueRebond.win.deiconify()
            self.vueRebond.win.lift()
            return
        from .vue_rebond import FenetreRebond
        self.vueRebond = FenetreRebond(self)

    def ouvrirVueAccel(self):
        if self.vueAccel is not None:
            self.vueAccel.win.lift()
            return
        from .vue_accel import FenetreAccel
        self.vueAccel = FenetreAccel(self)

    def _surveillerAccel(self):
        """v65b : actif, Arduino connecté, firmware v3 mais plus de mesure -> renvoyer « a 1 »
        toutes les 2 s (envoi perdu, Leonardo rebranchée, outil de test qui a envoyé « a 0»…)."""
        acc, s = self.b.accel, self.b.servos
        now = time.time()
        if (acc.actif and s.connecte and acc.firmware is not False and not acc.present
                and now - self._tRelanceAcc > 2.0):
            self._tRelanceAcc = now
            s.envoyerAccel()

    def ouvrirEtalonnageAccel(self):
        if self.etalAccel is not None:
            self.etalAccel.win.lift()
            return
        from .etalonnage_accel import FenetreEtalonnageAccel
        self.etalAccel = FenetreEtalonnageAccel(self)

    # === alerte : orientation des axes suspecte ==========================================
    def _alerteAxes(self, ecart, n):
        b = self.b
        surv = b.reg.surv
        ax = b.axes
        nouveau = round((ax.phi0 + ecart) % 360, 1)
        print(f"⚠ Axes : la balle accélère {ecart:+.0f}° à côté de l'inclinaison commandée "
              f"({n} mesures). phi0 actuel {ax.phi0:.0f}° -> proposé {nouveau:.0f}°")
        win = tk.Toplevel(self.root)
        win.title("Orientation des axes suspecte")
        win.attributes("-topmost", True)
        win.geometry(f"+{self.root.winfo_rootx() + 120}+{self.root.winfo_rooty() + 120}")
        fr = ttk.Frame(win, padding=14)
        fr.pack(fill="both", expand=True)
        tk.Label(fr, text="⚠  La balle ne part pas dans la direction commandée",
                 font=("Segoe UI", 11, "bold"), fg=UI["warning"]).pack(anchor="w")
        tk.Label(fr, justify="left", wraplength=420, text=(
            f"Sur les dernières secondes, la balle accélère en moyenne {ecart:+.0f}° à côté "
            f"de l'inclinaison commandée ({n} mesures concordantes).\n\n"
            f"Orientation actuelle : {ax.S:+d} × β + {ax.phi0:.0f}°\n"
            f"Orientation proposée : {ax.S:+d} × β + {nouveau:.0f}°")).pack(anchor="w", pady=(8, 10))

        def fermer(silence=True):
            surv.fermerAlerte(silence)
            win.destroy()

        def corriger():
            ax.regler(phi0=nouveau)
            print(f"Axes corrigés : {ax.S:+d} × beta + {ax.phi0:.0f}°")
            self.majAxes()
            fermer(silence=False)
        bb = ttk.Frame(fr)
        bb.pack(fill="x")
        Bouton(bb, text=f"Corriger : φ0 → {nouveau:.0f}°", command=corriger, style="warning").pack(side="left")
        Bouton(bb, text="Ignorer", command=fermer, style="light-outline").pack(side="right")
        win.protocol("WM_DELETE_WINDOW", fermer)

    # === banc de test des servos ============================================================
    def ouvrirBanc(self):
        if self.bancFenetre is not None:
            self.bancFenetre.deiconify()
            self.bancFenetre.lift()
            return
        b = self.b
        if self.seq:
            avertir("Banc servos", "Une calibration est en cours : l'arrêter d'abord.")
            return
        if b.enMarche:
            b.arreter("banc de test")
        self.dribble.arreterTout()
        b.servos.banc = True
        b.bloquants.add(banc.NOM)
        win, obj = banc.ouvrir(self)
        if win is None:
            b.servos.banc = False
            b.bloquants.discard(banc.NOM)
            avertir("Banc servos", obj)
            return
        self.bancFenetre = win
        print("Banc servos ouvert : régulation bloquée, seul le banc commande les servos")

    def bancFerme(self, cmd):
        b = self.b
        self.bancFenetre = None
        b.servos.banc = False
        b.bloquants.discard(banc.NOM)
        try:
            b.servos.profil.forcer(cmd)
            b.servos.jeu.reinit()
            if b.servos.connecte:
                b.servos.plat()
        except Exception as e:
            print("Banc servos : retour à plat impossible :", e)
        print("Banc servos fermé : le programme reprend la main")

    # === calibration de l'objectif (damier) ================================================
    def ouvrirCalibCamera(self):
        if self.calibCamera is not None:
            self.calibCamera.win.deiconify()
            self.calibCamera.win.lift()
            return
        if not self.b.camera.ok:
            avertir("Calibration de l'objectif", "Pas de caméra : calibration impossible.")
            return
        if self.seq or self.bancFenetre is not None:
            avertir("Calibration de l'objectif", "Un autre outil est en cours : l'arrêter d'abord.")
            return
        self.calibCamera = calib_camera.FenetreCalibCamera(self)

    def calibCameraAppliquee(self):
        o = self.onglets["video"]
        o.majCalib()
        o.majPersp()

    def calibCameraFermee(self):
        self.calibCamera = None
        self.b.bloquants.discard(calib_camera.NOM)
        self.onglets["video"].majCalib()

    # === choix de la caméra (v64) ==========================================================
    def changerCamera(self, index, nom):
        """Mémorise la caméra choisie et son profil de réglages, puis redémarre."""
        b = self.b
        v = config.lire("camera")
        # nom de la caméra actuelle : mémorisé, sinon celui trouvé par « Rechercher »
        nomAct = v.get("nom") or dict(self.onglets["video"]._liste).get(b.camera.index, "")
        cleAct = nomAct or f"index{b.camera.index}"
        cle = nom or f"index{index}"
        if cle == cleAct and index == b.camera.index:
            self.onglets["video"].lblChoix.config(text="c'est déjà la caméra utilisée", fg=UI["muted"])
            return
        profils = dict(v.get("profils", {}))
        profils.setdefault(cleAct, config.PROFIL["suffixe"])
        if cle in profils:
            suffixe = profils[cle]
            nouveau = False
        else:
            suffixe, k = suffixeProfil(cle), 2
            pris = set(profils.values())
            base = suffixe
            while suffixe in pris or not suffixe:
                suffixe, k = f"{base}_{k}", k + 1
            profils[cle] = suffixe
            nouveau = True
        txt = (f"Passer à la caméra n° {index}" + (f" « {nom} »" if nom else "") + " ?\n\n"
               + ("Nouvelle caméra : elle aura ses propres réglages (objectif, perspective, rotation, "
                  "couleur de la balle). La couleur et l'exposition actuelles servent de départ ; "
                  "il faudra refaire la perspective, la rotation et cliquer (droit) sur la balle.\n\n"
                  if nouveau else "Ses réglages enregistrés (objectif, perspective, rotation, couleur) "
                                  "seront repris.\n\n")
               + "L'interface va redémarrer (régulation arrêtée).")
        if not confirmer("Changer de caméra", txt):
            return
        if nouveau:
            import shutil
            src = config.cheminProfil("video", config.PROFIL["suffixe"])
            dst = config.cheminProfil("video", suffixe)
            if os.path.isfile(src) and not os.path.isfile(dst):
                shutil.copy2(src, dst)
        # l'orientation des axes suit la rotation d'image de la nouvelle caméra
        try:
            import json
            with open(config.cheminProfil("rotation", suffixe), encoding="utf-8") as f:
                rotNouv = float(json.load(f).get("rotation", 0.0))
        except Exception:
            rotNouv = 0.0
        d = rotNouv - b.red.rotation
        if abs(d) > 1e-9:
            b.axes.suivreRotation(d)
            print(f"Axes : phi0 -> {b.axes.phi0:.1f}° (rotation {b.red.rotation:+.1f} -> {rotNouv:+.1f}°)")
        memoriserChoix(index, nom, suffixe)
        v = config.lire("camera")
        v["profils"] = profils
        config.ecrire("camera", v)
        print(f"Caméra choisie : n° {index} {nom} (profil « {suffixe or 'principal'} »)")
        self.redemarrer()

    # === Arduino ========================================================================
    def connecter(self):
        s = self.b.servos
        if s.connecte:
            return
        ok, msg = s.connecter()
        if ok:
            print(f"Arduino connecté ({msg})")
        else:
            erreur("Arduino", msg)
        self.onglets["servos"].majPwm()

    def _autoConnexion(self):
        if self.b.servos.connecte:
            return
        if LiaisonSerie.candidats():
            self.connecter()
        else:
            print("Connexion auto : aucun Arduino détecté (bouton 'Connexion' pour réessayer)")

    # === graphique / CSV ====================================================================
    def basculerGraphique(self):
        self._memoriserDispo()
        self.graphVisible = not self.graphVisible
        if self.graphVisible:
            self.pw.insert(1, self.graph, weight=3)
        else:
            self.pw.forget(self.graph)
        self.root.after(50, self.disposer)
        self.tableau.BGraph.configure(text="Masquer graph." if self.graphVisible else "Graphiques")

    def basculerCSV(self):
        j = self.b.journal
        o = self.onglets["outils"]
        if j.actif:
            p = j.arreter()
            o.majCSV(False, f"enregistré : {os.path.basename(p)} ({j.n} lignes)" if p else None)
        else:
            p = j.demarrer()
            o.majCSV(True, f"en cours : {os.path.basename(p)}")

    # === sauvegardes ========================================================================
    def _resume(self):
        b = self.b
        r, s = b.reg, b.servos
        return [f"Gains : P={r.kp} I={r.ki} D={r.kd}",
                "Offsets : " + "  ".join(f"{k}={v:+.1f}" for k, v in zip("ABC", s.offsets)),
                f"Jeu : actif={s.jeu.actif} A/B/C={s.jeu.jeu} seuil={s.jeu.seuil} "
                f"transition={s.jeu.transition}",
                f"Axes : S={b.axes.S:+d} phi0={b.axes.phi0:.1f}  rotation={b.red.rotation:+.1f}"]

    def sauvegarder(self):
        d = sauvegardes.sauvegarder("manuel", self._resume())
        self.onglets["outils"].lblSauv.config(
            text=f"sauvegardé {time.strftime('%H:%M')}" if d else "sauvegarde impossible",
            fg=UI["success"] if d else UI["danger"])

    def restaurer(self):
        noms = sauvegardes.liste()
        if not noms:
            avertir("Restaurer", "Aucune sauvegarde.")
            return
        win = tk.Toplevel(self.root)
        win.title("Restaurer des réglages")
        win.transient(self.root)
        fr = ttk.Frame(win, padding=10)
        fr.pack(fill="both", expand=True)
        Texte(fr, "Choisir une sauvegarde (la plus récente en haut) :").pack(anchor="w")
        lb = tk.Listbox(fr, width=70, height=14, bg=UI["bg"], fg=UI["fg"],
                        selectbackground=UI["primary"], font=("Consolas", 9))
        lb.pack(fill="both", expand=True, pady=6)
        for n in noms:
            lb.insert("end", n)
        info = Texte(fr, "", discret=True, justify="left", font=("Consolas", 9))
        info.pack(fill="x")

        def montrer(_e=None):
            sel = lb.curselection()
            if sel:
                info.config(text=sauvegardes.resume(noms[sel[0]]))
        lb.bind("<<ListboxSelect>>", montrer)

        def appliquer():
            sel = lb.curselection()
            if not sel:
                return
            n = sauvegardes.restaurer(noms[sel[0]], self._resume())
            win.destroy()
            if confirmer("Restaurer", f"{n} fichiers de réglage restaurés.\n"
                                      "Redémarrer maintenant pour les appliquer ?"):
                self.redemarrer()
        bb = ttk.Frame(fr)
        bb.pack(fill="x", pady=(8, 0))
        Bouton(bb, text="Restaurer cette sauvegarde", command=appliquer, style="warning").pack(side="left")
        Bouton(bb, text="Annuler", command=win.destroy, style="secondary").pack(side="right")

    # === fin ===========================================================================
    def _sauverIhm(self):
        self._memoriserDispo()
        try:
            maxi = self.root.state() == "zoomed"
        except tk.TclError:
            maxi = False
        if maxi:
            self.root.state("normal")
        d = {"graphique": self.graphVisible, "page": self.nav.active, "geometrie": self.root.geometry(),
             "maximise": maxi, "affichage": self.modeAff}
        for k in ("poignees2", "poignees3"):
            if k in self.ihm:
                d[k] = self.ihm[k]
        d.update(self.graph.etat())
        config.ecrire("ihm", d)

    def redemarrer(self):
        self.quitter(sauver=False, relancer=True)

    def quitter(self, sauver=True, relancer=False):
        for k in list(self.seq):
            o = self.seq.get(k)
            if hasattr(o, "stop"):
                o.stop = True
        self._sauverIhm()
        if sauver:
            sauvegardes.sauvegarder("fin_de_session", self._resume())
        try:
            self.dribble.fermer()
            self.b.fermer()
        except Exception as e:
            print("Fermeture :", e)
        if relancer:
            subprocess.Popen([sys.executable, os.path.join(config.DOSSIER, "ballbalancing.py")],
                             cwd=config.DOSSIER)
        self.root.destroy()


def main(cameraSource=None):
    app = Application(cameraSource)
    app.root.mainloop()
    return app
