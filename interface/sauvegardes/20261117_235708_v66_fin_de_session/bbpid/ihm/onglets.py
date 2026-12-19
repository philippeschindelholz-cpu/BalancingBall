# -*- coding: utf-8 -*-
"""Pages de réglage à droite de la fenêtre (v64) : Régulation, Trajectoires, Balle,
Caméra, Servos, Outils. (Saut et Niveau & axes : onglets2.py)"""
import threading
import time
import tkinter as tk
from tkinter import ttk

from .. import VERSION, config
from ..regulation import GAINS_DEFAUT
from ..servos import PWM_CHOIX
from ..vision import PERSP_MIN_POINTS, PERSP_NB_POINTS, TOL_DEFAUT
from .theme import (UI, Bouton, Cadre, Coche, Curseur, Saisie, Texte, avertir, confirmer,
                    styleBouton)

LARG = 330       # longueur des glissières


def _champ(parent, valeur, quand, width=5):
    """Petite saisie numérique : quand(float) à Entrée / sortie ; renvoie la variable."""
    var = tk.StringVar(value=valeur)
    e = Saisie(parent, var, width=width)
    e.pack(side="left")

    def ok(_e=None):
        try:
            quand(float(var.get().replace(",", ".")))
        except ValueError:
            pass
    for ev in ("<Return>", "<KP_Enter>", "<FocusOut>"):
        e.bind(ev, ok)
    return var


# ======================================================================================
class OngletRegulation(ttk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent, padding=(8, 6))
        self.app = app
        b, reg = app.b, app.b.reg

        f = Cadre(self, "Démarrage")
        f.pack(fill="x")
        Texte(f, "bouton Démarrer / Arrêter : tableau de bord en haut", discret=True,
              petit=True).pack(anchor="w")
        fa = ttk.Frame(f)
        fa.pack(fill="x")
        self.varAuto = tk.IntVar(value=int(b.auto.actif))
        self.varLance = tk.IntVar(value=int(b.auto.lance))
        Coche(fa, "Démarrage auto (balle posée)", self.varAuto,
              command=lambda: setattr(b.auto, "actif", bool(self.varAuto.get()))).pack(anchor="w")
        Coche(fa, "Démarrage rapide (balle lancée)", self.varLance,
              command=lambda: setattr(b.auto, "lance", bool(self.varLance.get()))).pack(anchor="w", pady=(2, 0))

        f = Cadre(self, "Coefficients PID")
        f.pack(fill="x", pady=(8, 0))
        self.sP = Curseur(f, from_=0, to=30, label="P", length=LARG, tickinterval=5, resolution=0.01)
        self.sI = Curseur(f, from_=0, to=1, label="I", length=LARG, tickinterval=0.2, resolution=0.001)
        self.sD = Curseur(f, from_=0, to=10, label="D", length=LARG, tickinterval=2, resolution=0.01)
        for s, v in ((self.sP, reg.kp), (self.sI, reg.ki), (self.sD, reg.kd)):
            s.set(v)
            s.configure(command=self._gains)
            s.pack(fill="x")
        fr = ttk.Frame(f)
        fr.pack(fill="x", pady=(4, 0))
        Bouton(fr, text=f"Gains par défaut ({GAINS_DEFAUT[0]} / {GAINS_DEFAUT[1]} / {GAINS_DEFAUT[2]})",
               command=self._gainsDefaut, style="light-outline").pack(side="left")

        f = Cadre(self, "Cible")
        f.pack(fill="x", pady=(8, 0))
        self.sTol = Curseur(f, from_=0, to=30, label="Zone morte autour de la cible (mm de rayon)",
                            length=LARG, tickinterval=5, resolution=0.5)
        self.sTol.set(round(reg.tolerance / config.PX_PAR_MM * 2) / 2)
        self.sTol.configure(command=self._tol)
        self.sTol.pack(fill="x")
        fc = ttk.Frame(f)
        fc.pack(fill="x", pady=(4, 0))
        self.varComp = tk.IntVar(value=int(reg.collageActif))
        Coche(fc, "Compensation du collage", self.varComp,
              command=lambda: setattr(reg, "collageActif", bool(self.varComp.get()))).pack(anchor="w")
        self.varGel = tk.IntVar(value=int(reg.gel))
        Coche(fc, "Geler dans la zone (P et I suspendus)", self.varGel,
              command=self._gel).pack(anchor="w", pady=(2, 0))
        self.lblComp = Texte(f, "", discret=True, font=("Consolas", 9), width=20)
        self.lblComp.pack(fill="x")

    # -------------------------------------------------------------------------------
    def _gains(self, *_):
        r = self.app.b.reg
        r.kp, r.ki, r.kd = float(self.sP.get()), float(self.sI.get()), float(self.sD.get())
        r.sauverGains()

    def _gainsDefaut(self):
        for s, v in zip((self.sP, self.sI, self.sD), GAINS_DEFAUT):
            s.set(v)

    def _tol(self, v):
        r = self.app.b.reg
        r.tolerance = float(v) * config.PX_PAR_MM
        r.sauverCible()

    def _gel(self):
        r = self.app.b.reg
        r.gel = bool(self.varGel.get())
        r.sauverCible()

    def majEtat(self):
        r = self.app.b.reg
        if r.compActuelle > 0:
            self.lblComp.config(text=f"poussée anti-collage +{r.compActuelle:.1f}°", fg=UI["warning"])
        else:
            self.lblComp.config(text="" if r.collageActif else "compensation désactivée",
                                fg=UI["muted"])


# ======================================================================================
class OngletTrajectoires(ttk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent, padding=(8, 6))
        self.app = app
        traj = app.b.traj
        f = Cadre(self, "Trajectoires de la bille")
        f.pack(fill="x", pady=(8, 0))
        fb = ttk.Frame(f)
        fb.pack(fill="x", pady=(2, 2))
        fb.columnconfigure(0, weight=1)
        fb.columnconfigure(1, weight=1)
        self.BCercle = Bouton(fb, text="Cercle", command=lambda: self._traj("cercle"), style="info-outline")
        self.BCercle.grid(row=0, column=0, sticky="ew", padx=(0, 3))
        self.BHuit = Bouton(fb, text="Huit", command=lambda: self._traj("huit"), style="info-outline")
        self.BHuit.grid(row=0, column=1, sticky="ew", padx=(3, 0))
        self.sPer = Curseur(f, from_=1.5, to=30, resolution=0.5, length=LARG,
                            label="Durée d'un tour de cercle (s) — le huit : x2")
        self.sPer.set(traj.periode)
        self.sPer.configure(command=lambda v: setattr(traj, "periode", float(v)))
        self.sPer.pack(fill="x")
        self.sRay = Curseur(f, from_=10, to=90, resolution=1, length=LARG, label="Rayon du cercle (mm)")
        self.sRay.set(traj.rayonMM)
        self.sRay.configure(command=lambda v: traj.reglerRayon(float(v)))
        self.sRay.pack(fill="x")
        self.varFF = tk.IntVar(value=int(traj.ffActif))
        Coche(f, "Anticipation centripète", self.varFF,
              command=lambda: setattr(traj, "ffActif", bool(self.varFF.get()))).pack(anchor="w", pady=(4, 0))
        self.sFF = Curseur(f, from_=0, to=150, resolution=5, length=LARG, label="Force de l'anticipation (%)")
        self.sFF.set(traj.ffForce)
        self.sFF.configure(command=lambda v: traj.reglerForce(float(v)))
        self.sFF.pack(fill="x")
        f = Cadre(self, "Consigne fixe")
        f.pack(fill="x", pady=(8, 0))
        Texte(f, "clic gauche dans l'image = nouvelle consigne", discret=True, petit=True).pack(anchor="w")
        Bouton(f, text="Consigne au centre", command=self._centre,
               style="light-outline").pack(fill="x", pady=(4, 0))

    # -------------------------------------------------------------------------------
    def _centre(self):
        b = self.app.b
        if b.traj.mode:
            b.traj.arreter()
            self.majTraj()
        b.reg.cx, b.reg.cy = float(config.CX), float(config.CY)

    def _traj(self, mode):
        b = self.app.b
        if b.traj.mode == mode:
            b.traj.arreter()
            b.reg.cx, b.reg.cy = float(config.CX), float(config.CY)
        else:
            b.traj.demarrer(mode)
        self.majTraj()

    def majTraj(self):
        m = self.app.b.traj.mode
        self.BCercle.configure(text="Centrer la bille" if m == "cercle" else "Cercle")
        self.BHuit.configure(text="Centrer la bille" if m == "huit" else "Huit")
        styleBouton(self.BCercle, "info" if m == "cercle" else "info-outline")
        styleBouton(self.BHuit, "info" if m == "huit" else "info-outline")


# ======================================================================================
class OngletBalle(ttk.Frame):
    """Détection de la balle : couleur (clic droit), tolérances, filtre main."""

    def __init__(self, parent, app):
        super().__init__(parent, padding=(8, 6))
        self.app = app
        det = app.b.det
        f = Cadre(self, "Calibrer la couleur")
        f.pack(fill="x")
        Texte(f, "CLIC DROIT sur la balle dans l'image : couleur mesurée sur une petite zone, "
                 "tolérances proposées automatiquement.", discret=True, petit=True,
              wraplength=LARG, justify="left").pack(fill="x")
        fb = ttk.Frame(f)
        fb.pack(fill="x", pady=(4, 2))
        self.BDet = Bouton(fb, text="Voir détection", command=self._voirDet, style="info")
        self.BDet.pack(side="left")
        self.lblCouleur = Texte(fb, "", font=("Consolas", 9), fg=UI["muted"])
        self.lblCouleur.pack(side="left", padx=(10, 0))

        f = Cadre(self, "Tolérances")
        f.pack(fill="x", pady=(8, 0))
        self.s = []
        for i, k in enumerate("HSV"):
            s = Curseur(f, from_=0, to=100, label=f"Sensibilité {k}", length=LARG, tickinterval=10)
            s.set(det.tol[i])
            s.configure(command=lambda v, i=i: self._tolCouleur(i, v))
            s.pack(fill="x")
            self.s.append(s)
        Bouton(f, text="Tolérances par défaut", command=self._tolDefaut,
               style="light-outline").pack(anchor="w", pady=(4, 0))
        Texte(f, "caméra monochrome : seule V (luminosité) compte vraiment", discret=True,
              petit=True).pack(anchor="w", pady=(2, 0))

        # v65c : contrôle du diamètre de la balle
        f = Cadre(self, "Diamètre de la balle")
        f.pack(fill="x", pady=(8, 0))
        l = ttk.Frame(f)
        l.pack(fill="x")
        Texte(l, "Ø attendu ").pack(side="left")
        self.varDiam = _champ(l, self._txtDiam(), self._diam, width=6)
        Texte(l, " mm    tolérance ± ").pack(side="left")
        self.varTolDiam = _champ(l, f"{det.tolDiam:.0f}", self._tolDiam, width=4)
        Texte(l, " %").pack(side="left")
        l = ttk.Frame(f)
        l.pack(fill="x", pady=(4, 0))
        Bouton(l, text="Mesurer la balle", command=self._mesurerDiam, style="info").pack(side="left")
        Bouton(l, text="Sans contrôle", command=lambda: self._diam(0),
               style="light-outline").pack(side="left", padx=(6, 0))
        self.lblDiam = Texte(f, "", font=("Consolas", 9), fg=UI["muted"])
        self.lblDiam.pack(anchor="w", pady=(4, 0))
        Texte(f, "Poser la balle seule sur le plateau puis « Mesurer la balle ». Une zone dont "
                 "le diamètre sort de la tolérance n'est plus prise pour la balle (reflet, main, "
                 "objet). 0 = sans contrôle (taille apprise).", discret=True, petit=True,
              wraplength=LARG, justify="left").pack(fill="x", pady=(2, 0))

        f = Cadre(self, "Filtres")
        f.pack(fill="x", pady=(8, 0))
        self.varForme = tk.IntVar(value=int(det.filtreForme))
        Coche(f, "Ignorer la main (filtre forme)", self.varForme,
              command=lambda: setattr(det, "filtreForme", bool(self.varForme.get()))).pack(anchor="w")
        Texte(f, "qualité de détection : graphique « Qualité »", discret=True,
              petit=True).pack(anchor="w", pady=(2, 0))
        self.majTolerances()

    def _voirDet(self):
        b = self.app.b
        b.voirDetection = not b.voirDetection
        self.BDet.configure(text="Image normale" if b.voirDetection else "Voir détection")

    # --- v65c : diamètre de la balle ------------------------------------------------
    def _txtDiam(self):
        d = self.app.b.det.diamMm
        return f"{d:.1f}".replace(".0", "") if d > 0 else "0"

    def _diam(self, mm):
        det = self.app.b.det
        if abs(mm - det.diamMm) > 0.05:
            det.reglerDiam(mm=mm)
        self.varDiam.set(self._txtDiam())
        self.majDiam()

    def _tolDiam(self, pc):
        det = self.app.b.det
        if abs(pc - det.tolDiam) > 0.05:
            det.reglerDiam(tol=pc)
        self.varTolDiam.set(f"{det.tolDiam:.0f}")
        self.majDiam()

    def _mesurerDiam(self):
        b = self.app.b
        if not b.perspActive or b.red.perspM is None:
            avertir("Diamètre de la balle", "La mesure en mm demande la correction de "
                    "perspective (page Caméra) : elle n'est pas active.")
            return
        d = b.det.diamVu()
        if d is None:
            avertir("Diamètre de la balle", "Aucune zone ronde d'au moins 20 mm n'est vue en ce moment.\n"
                    "Poser la balle seule sur le plateau, vérifier la couleur (clic droit "
                    "sur la balle), puis recommencer.")
            return
        self._diam(round(d, 1))

    def majDiam(self):
        """Ligne d'état : diamètre vu en ce moment, comparé à la tolérance."""
        b = self.app.b
        det = b.det
        vu, bornes = det.diamVu(), det.bornesDiam()
        if not b.perspActive or b.red.perspM is None:
            txt, coul = "perspective inactive : contrôle du diamètre coupé", UI["warning"]
        elif bornes is None:
            txt = "sans contrôle" + (f" · Ø vu {vu:.1f} mm" if vu is not None else "")
            coul = UI["warning"]
        elif vu is None:
            txt, coul = f"accepté {bornes[0]:.1f} à {bornes[1]:.1f} mm · rien de rond en vue", UI["muted"]
        else:
            ok = bornes[0] <= vu <= bornes[1]
            txt = (f"accepté {bornes[0]:.1f} à {bornes[1]:.1f} mm · Ø vu {vu:.1f} mm "
                   + ("OK" if ok else "REFUSÉ"))
            coul = UI["success"] if ok else UI["danger"]
        self.lblDiam.config(text=txt, fg=coul)

    def _tolCouleur(self, i, v):
        det = self.app.b.det
        det.tol[i] = int(float(v))
        det.sauver()

    def _tolDefaut(self):
        for s, v in zip(self.s, TOL_DEFAUT):
            s.set(v)

    def majTolerances(self):
        """Après une calibration au clic droit (tolérances proposées)."""
        det = self.app.b.det
        for s, v in zip(self.s, det.tol):
            s.set(v)
        self.lblCouleur.config(text=det.calibInfo or "couleur non calibrée",
                               fg=UI["muted"] if det.calibInfo else UI["warning"])
        self.varDiam.set(self._txtDiam())
        self.varTolDiam.set(f"{det.tolDiam:.0f}")
        self.majDiam()


# ======================================================================================
class OngletVideo(ttk.Frame):
    """Page « Caméra » : choix de la caméra, image (exposition), affichage, objectif,
    géométrie (perspective, rotation, calque)."""

    def __init__(self, parent, app):
        super().__init__(parent, padding=(8, 6))
        self.app = app
        b, det, red = app.b, app.b.det, app.b.red
        self._liste = []                     # [(index, nom)] du menu déroulant

        # --- choix de la caméra ------------------------------------------------------------
        f = Cadre(self, "Caméra utilisée")
        f.pack(fill="x")
        self.lblCam = Texte(f, "", font=("Consolas", 9), justify="left", wraplength=LARG)
        self.lblCam.pack(fill="x")
        fr = ttk.Frame(f)
        fr.pack(fill="x", pady=(4, 0))
        self.varChoix = tk.StringVar()
        self.cbCam = ttk.Combobox(fr, textvariable=self.varChoix, state="readonly", width=22)
        self.cbCam.pack(side="left", fill="x", expand=True)
        self.BCherche = Bouton(fr, text="Rechercher", command=self._rechercher, style="light-outline")
        self.BCherche.pack(side="left", padx=(6, 0))
        self.BUtiliser = Bouton(f, text="Utiliser cette caméra (redémarre l'interface)",
                                command=self._utiliser, style="info-outline")
        self.BUtiliser.pack(fill="x", pady=(4, 0))
        self.lblChoix = Texte(f, "« Rechercher » liste les caméras branchées (quelques secondes)",
                              discret=True, petit=True, wraplength=LARG, justify="left")
        self.lblChoix.pack(fill="x")

        # --- image ---------------------------------------------------------------------------
        f = Cadre(self, "Image")
        f.pack(fill="x", pady=(8, 0))
        self.varFiger = tk.IntVar(value=int(det.figer))
        fr = ttk.Frame(f)
        fr.pack(fill="x")
        Coche(fr, "Figer exposition / blancs", self.varFiger, command=self._camera).pack(side="left")
        Bouton(fr, text="Pilote…", command=b.camera.ouvrirReglagesPilote,
               style="light-outline").pack(side="right")
        self.sExpo = Curseur(f, from_=-11, to=-2, label="Exposition", length=LARG)
        self.sExpo.set(det.expo)
        self.sExpo.configure(command=lambda v: self._camera())
        self.sExpo.pack(fill="x")
        self.sWB = Curseur(f, from_=2800, to=6500, resolution=100, label="Blancs (K)", length=LARG)
        self.sWB.set(det.wb)
        self.sWB.configure(command=lambda v: self._camera())
        self.sWB.pack(fill="x")

        # --- affichage --------------------------------------------------------------------
        f = Cadre(self, "Affichage de la vidéo")
        f.pack(fill="x", pady=(8, 0))
        fr = ttk.Frame(f)
        fr.pack(fill="x")
        self.varAff = tk.StringVar(value=app.modeAff)
        for val, txt in (("auto", "Auto"), ("fluide", "Toujours 30 im/s"), ("eco", "Économie 10 im/s")):
            ttk.Radiobutton(fr, text=txt, value=val, variable=self.varAff,
                            command=lambda: app.reglerAffichage(self.varAff.get())).pack(side="left", padx=(0, 10))
        self.lblAff = Texte(f, "", discret=True, petit=True, wraplength=LARG, justify="left")
        self.lblAff.pack(fill="x")

        # --- objectif ------------------------------------------------------------------------
        f = Cadre(self, "Objectif (distorsion)")
        f.pack(fill="x", pady=(8, 0))
        Bouton(f, text="Calibrer l'objectif (damier)…", command=app.ouvrirCalibCamera,
               style="info-outline").pack(fill="x")
        self.lblCalib = Texte(f, "", discret=True, petit=True, wraplength=LARG, justify="left")
        self.lblCalib.pack(fill="x")

        # --- géométrie ------------------------------------------------------------------------
        f = Cadre(self, "Géométrie de l'image")
        f.pack(fill="x", pady=(8, 0))
        fr = ttk.Frame(f)
        fr.pack(fill="x")
        self.varPersp = tk.IntVar(value=int(b.perspOn))
        Coche(fr, "Correction perspective", self.varPersp,
              command=lambda: setattr(b, "perspOn", bool(self.varPersp.get()))).pack(side="left")
        self.BCalque = Bouton(fr, text="Calque A/B/C", command=self._calque, style="light-outline")
        self.BCalque.pack(side="right")
        Bouton(f, text=f"Corriger la perspective ({PERSP_NB_POINTS} clics sur le bord)",
               command=self._perspDebut, style="secondary").pack(fill="x", pady=(4, 0))
        self.lblPersp = Texte(f, "", discret=True, petit=True, wraplength=LARG, justify="left")
        self.lblPersp.pack(fill="x")
        fr = ttk.Frame(f)
        fr.pack(fill="x", pady=(6, 0))
        Texte(fr, "Rotation (°)").pack(side="left")
        for d in (-1.0, -0.1):
            Bouton(fr, text=f"{d:+g}", width=3, style="light-outline",
                   command=lambda d=d: self.app.tournerImage(red.rotation + d)).pack(side="left", padx=(3, 0))
        self.varRot = tk.StringVar(value=f"{red.rotation:+.1f}")
        e = Saisie(fr, self.varRot, width=6)
        e.pack(side="left", padx=(4, 0))
        for ev in ("<Return>", "<KP_Enter>"):
            e.bind(ev, self._rotSaisie)
        for d in (0.1, 1.0):
            Bouton(fr, text=f"{d:+g}", width=3, style="light-outline",
                   command=lambda d=d: self.app.tournerImage(red.rotation + d)).pack(side="left", padx=(3, 0))
        Bouton(f, text="Clic sur le bras A dans l'image", style="info-outline",
               command=self._rotClic).pack(fill="x", pady=(4, 0))
        self.lblRotation = Texte(f, "", discret=True, petit=True)
        self.lblRotation.pack(fill="x")
        self.majPersp()
        self.majRotation()
        self.majCalib()
        self.majCamera()

    # --- choix de la caméra ------------------------------------------------------------
    def majCamera(self):
        cam = self.app.b.camera
        if cam.ok:
            genre = "?" if cam.mono is None else ("monochrome" if cam.mono else "couleur")
            t = cam.taille or (0, 0)
            self.lblCam.config(text=f"n° {cam.index} — {cam.nom}\n{t[0]}x{t[1]} · {genre} · "
                                    f"{cam.fps:.0f} im/s mesurés", fg=UI["fg"])
        else:
            self.lblCam.config(text=f"n° {cam.index} — {cam.nom} : NON DISPONIBLE\n"
                                    "« Rechercher » puis choisir une autre caméra", fg=UI["danger"])
        if not self._liste:
            self.cbCam.configure(values=[f"{cam.index} — {cam.nom} (actuelle)"])
            self.cbCam.current(0)

    def _rechercher(self):
        app = self.app
        if app.b.enMarche:
            avertir("Caméras", "Arrêter la régulation d'abord.")
            return
        self.BCherche.configure(state="disabled")
        self.lblChoix.config(text="recherche des caméras… (≈ 3 s par caméra)", fg=UI["warning"])

        def chercher():
            from ..camera import nomsCameras, sonder
            noms = nomsCameras()
            cam = app.b.camera
            n = len(noms) if noms else 4
            res = []
            for i in range(n):
                nom = noms[i] if noms else ""
                if i == cam.index and cam.ok:
                    res.append((i, nom or cam.nom, {"fps": cam.fps, "taille": cam.taille,
                                                    "mono": cam.mono}, True))
                    continue
                res.append((i, nom, sonder(i), False))
            app.root.after(0, lambda: self._resultats(res, noms is not None))
        threading.Thread(target=chercher, daemon=True).start()

    def _resultats(self, res, avecNoms):
        self.BCherche.configure(state="normal")
        vals, self._liste = [], []
        sel = 0
        for i, nom, info, actuelle in res:
            if info is None:
                if not avecNoms:
                    continue                   # numéro sans caméra
                desc = "ne répond pas"
            else:
                t = info.get("taille") or (0, 0)
                genre = "?" if info.get("mono") is None else ("mono" if info["mono"] else "couleur")
                desc = f"{t[0]}x{t[1]} · {info.get('fps', 0):.0f} im/s · {genre}"
            vals.append(f"{i} — {nom or f'caméra {i}'} · {desc}" + ("  (actuelle)" if actuelle else ""))
            self._liste.append((i, nom))
            if actuelle:
                sel = len(vals) - 1
        if not vals:
            self.lblChoix.config(text="aucune caméra trouvée", fg=UI["danger"])
            return
        self.cbCam.configure(values=vals)
        self.cbCam.current(sel)
        self.lblChoix.config(text=f"{len(vals)} caméra(s)" + ("" if avecNoms else
                             " — noms indisponibles : « pip install pygrabber » pour les voir et "
                             "retrouver la caméra si Windows change sa numérotation"),
                             fg=UI["success"] if avecNoms else UI["warning"])

    def _utiliser(self):
        if not self._liste:
            self._rechercher()
            return
        k = self.cbCam.current()
        if k < 0:
            return
        i, nom = self._liste[k]
        self.app.changerCamera(i, nom)

    # --- image ---------------------------------------------------------------------------
    def _calque(self):
        b = self.app.b
        b.calqueVisible = not b.calqueVisible
        styleBouton(self.BCalque, "light" if b.calqueVisible else "light-outline")

    def majCalque(self):
        styleBouton(self.BCalque, "light" if self.app.b.calqueVisible else "light-outline")

    def _camera(self):
        b, det = self.app.b, self.app.b.det
        det.figer, det.expo, det.wb = int(self.varFiger.get()), float(self.sExpo.get()), float(self.sWB.get())
        b.camera.regler(det.figer, det.expo, det.wb)
        det.sauver()

    def majAffichage(self, txt, alerte=False):
        self.lblAff.config(text=txt, fg=UI["warning"] if alerte else UI["muted"])

    def majCalib(self):
        from .calib_camera import infoCalibration
        self.lblCalib.config(text=infoCalibration())

    # --- perspective / rotation -----------------------------------------------------------
    def _perspDebut(self):
        b = self.app.b
        b.perspPts = []
        b.perspCalib = True
        self.lblPersp.config(text=f"cliquer le BORD du plateau là où il est visible ({PERSP_NB_POINTS} "
                                  f"points, ou Entrée dès {PERSP_MIN_POINTS}) — Échap = annuler",
                             fg=UI["warning"])

    def majPersp(self, txt=None, coul=None):
        red = self.app.b.red
        if txt is None:
            if red.perspAvertissement:
                txt, coul = red.perspAvertissement, UI["danger"]
            elif red.perspM is not None:
                txt = red.perspInfo
            else:
                txt = "pas de correction de perspective"
        self.lblPersp.config(text=txt, fg=coul or UI["muted"])

    def _rotSaisie(self, _e=None):
        try:
            self.app.tournerImage(float(self.varRot.get().replace(",", ".")))
        except ValueError:
            self.majRotation()

    def _rotClic(self):
        self.app.b.calqueVisible = True
        self.majCalque()
        self.app.clicRotation = True
        self.majRotation("cliquer sur l'axe du servo A (ou le bout du bras A) dans l'image", UI["warning"])

    def majRotation(self, txt=None, coul=None):
        b = self.app.b
        self.varRot.set(f"{b.red.rotation:+.1f}")
        self.lblRotation.config(text=txt or f"phi0 = {b.axes.phi0:.1f}° (suit la rotation)",
                                fg=coul or UI["muted"])


# ======================================================================================
class OngletServos(ttk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent, padding=(8, 6))
        self.app = app
        s = app.b.servos
        pr = s.profil

        f = Cadre(self, "Plateau")
        f.pack(fill="x")
        Bouton(f, text="Mettre en place le plateau", command=self._elever,
               style="secondary").pack(fill="x", pady=2)
        Bouton(f, text="Ranger les bras", command=self._ranger, style="secondary").pack(fill="x", pady=2)
        Bouton(f, text="Tester les servomoteurs (2 tours inclinés)", command=self._tester,
               style="light-outline").pack(fill="x", pady=2)

        f = Cadre(self, "Mouvement")
        f.pack(fill="x", pady=(8, 0))
        self.varProfil = tk.IntVar(value=int(pr.actif))
        fr = ttk.Frame(f)
        fr.pack(fill="x")
        Coche(fr, "Profil de mouvement", self.varProfil,
              command=lambda: pr.activer(self.varProfil.get())).pack(side="left")
        Bouton(fr, text="Relire", command=self._relireProfil, style="light-outline").pack(side="right")
        self.lblProfil = Texte(f, pr.info, discret=True, petit=True)
        self.lblProfil.pack(fill="x")
        self.varLisse = tk.IntVar(value=int(pr.lisseRegul))
        Coche(f, "Lissage léger pendant la régulation", self.varLisse,
              command=self._lisse).pack(anchor="w", pady=(4, 0))
        self.lblRegul = Texte(f, pr.infoRegul(), discret=True, petit=True)
        self.lblRegul.pack(fill="x")
        fr = ttk.Frame(f)
        fr.pack(fill="x", pady=(4, 0))
        Texte(fr, "PWM servos (Hz)").pack(side="left")
        self.varPwm = tk.StringVar(value=str(pr.pwmHz))
        cb = ttk.Combobox(fr, textvariable=self.varPwm, values=[str(v) for v in PWM_CHOIX],
                          width=5, state="readonly")
        cb.pack(side="left", padx=6)
        cb.bind("<<ComboboxSelected>>", self._pwm)
        self.lblPwm = Texte(fr, "", petit=True)
        self.lblPwm.pack(side="left", fill="x", expand=True)
        fr = ttk.Frame(f)
        fr.pack(fill="x", pady=(4, 0))
        Bouton(fr, text="Stats Arduino", command=self._stats, style="light-outline").pack(side="left")
        self.lblStats = Texte(fr, "", discret=True, font=("Consolas", 8), justify="left")
        self.lblStats.pack(side="left", padx=6, fill="x", expand=True)

        f = Cadre(self, "Compensation du jeu bras / axe")
        f.pack(fill="x", pady=(8, 0))
        j = s.jeu
        fr = ttk.Frame(f)
        fr.pack(fill="x")
        self.varJeu = tk.IntVar(value=int(j.actif))
        Coche(fr, "Active (°)", self.varJeu, command=self._jeuActif).pack(side="left")
        self.varJ = []
        for i, k in enumerate("ABC"):
            Texte(fr, k, discret=True).pack(side="left", padx=(8, 2))
            self.varJ.append(_champ(fr, f"{j.jeu[i]:.1f}", lambda v, i=i: self._jeu(i, v), width=4))
        fr = ttk.Frame(f)
        fr.pack(fill="x", pady=(2, 0))
        self.varJP = {}
        for attr, lbl, lim in (("seuil", "seuil (°)", 3.0), ("transition", "transition (°)", 5.0)):
            Texte(fr, lbl, discret=True).pack(side="left", padx=(0 if attr == "seuil" else 10, 2))
            self.varJP[attr] = _champ(fr, f"{getattr(j, attr):.2f}",
                                      lambda v, a=attr, l=lim: self._jeuParam(a, v, l))
        fr = ttk.Frame(f)
        fr.pack(fill="x", pady=(6, 0))
        self.BCJ = Bouton(fr, text="Mesurer le jeu (accéléromètre, ≈ 1 min)", command=app.jeuAccel,
                          style="info-outline")
        self.BCJ.pack(fill="x")
        self.lblCJ = Texte(f, "sans balle ; accéléromètre actif, zéro fait et orienté (page Niveau)",
                           discret=True, petit=True, wraplength=LARG, justify="left")
        self.lblCJ.pack(fill="x")

        f = Cadre(self, "Banc de test")
        f.pack(fill="x", pady=(8, 0))
        Bouton(f, text="Banc de test servos…", command=app.ouvrirBanc,
               style="info-outline").pack(fill="x", pady=(2, 2))
        Texte(f, "offsets et axes : page « Axes » · mise à niveau : page « Niveau »", discret=True,
              petit=True).pack(fill="x")
        self.majPwm()

    # -------------------------------------------------------------------------------
    def _connecte(self):
        if not self.app.b.servos.connecte:
            avertir("Avertissement", "L'Arduino n'est pas connecté")
            return False
        return True

    def _elever(self):
        if self._connecte() and confirmer("Avertissement", "Pensez à retirer le plateau."):
            print("Elevation des bras")
            self.app.b.servos.plat()
            self.app.b.reg.aPlat()

    def _ranger(self):
        if self._connecte() and confirmer("Avertissement", "Pensez à retirer le plateau."):
            print("abaissement des bras")
            self.app.b.servos.ranger()

    def _tester(self):
        b = self.app.b
        if not self._connecte() or b.enMarche:
            return
        if not confirmer("Avertissement", "Le plateau doit être en place."):
            return

        def tourner():                      # v53 : bloquait l'interface ~4 s
            cin, s = b.cin, b.servos
            for _ in range(2):
                beta = 0.0
                while beta < 360:
                    s.commander(cin.angles(cin.alphaMax, beta))
                    time.sleep(0.002)
                    beta = round(beta + 0.2, 2)
            time.sleep(1)
            s.plat()
            b.bloquants.discard("test servos")
        b.bloquants.add("test servos")
        threading.Thread(target=tourner, daemon=True).start()

    def _relireProfil(self):
        pr = self.app.b.servos.profil
        pr.charger()
        self.varProfil.set(int(pr.actif))
        pr.activer(pr.actif)
        self.lblProfil.config(text=pr.info)

    def _lisse(self):
        pr = self.app.b.servos.profil
        pr.regler(bool(self.varLisse.get()))
        self.lblRegul.config(text=pr.infoRegul())
        print("Lissage pendant la régulation :", pr.infoRegul())

    def _pwm(self, *_):
        s = self.app.b.servos
        try:
            hz = int(self.varPwm.get())
        except ValueError:
            return
        if hz > 100 and hz != s.profil.pwmHz:
            if not confirmer("Fréquence PWM", f"{hz} Hz dépasse nettement les 50 Hz habituels des "
                                              "servos.\nVérifier au toucher qu'ils ne chauffent pas "
                                              "après une minute. Continuer ?"):
                self.varPwm.set(str(s.profil.pwmHz))
                return
        s.profil.pwmHz = hz
        s.profil.sauverRegul()
        s.envoyerPwm()
        self.majPwm()

    def majPwm(self):
        s = self.app.b.servos
        c = s.pwmConfirme
        if not s.connecte:
            txt, col = "(Arduino non connecté)", UI["muted"]
        elif c is None:
            txt, col = "non confirmé — firmware v1 ? (50 Hz)", UI["danger"]
        elif c == s.profil.pwmHz:
            txt, col = f"confirmé {c} Hz", UI["success"]
        else:
            txt, col = f"Arduino à {c} Hz", UI["danger"]
        self.lblPwm.config(text=txt, fg=col)

    def _stats(self):
        if self._connecte():
            self.app.b.servos.liaison.ecrire("s")

    def majStats(self):
        self.lblStats.config(text=self.app.b.servos.stats)

    def majJeu(self):
        j = self.app.b.servos.jeu
        self.varJeu.set(int(j.actif))
        for i in range(3):
            self.varJ[i].set(f"{j.jeu[i]:.1f}")

    def statutJeu(self, txt, niv):
        self.lblCJ.config(text=txt, fg=UI.get(niv, UI["muted"]))

    def majBoutonsJeu(self, actif):
        self.BCJ.config(text="Arrêter la mesure du jeu" if actif else "Mesurer le jeu (accéléromètre, ≈ 1 min)")
        styleBouton(self.BCJ, "danger" if actif else "info-outline")

    def _jeuActif(self):
        j = self.app.b.servos.jeu
        j.actif = bool(self.varJeu.get())
        j.reinit()
        j.sauver()

    def _jeu(self, i, v):
        j = self.app.b.servos.jeu
        j.jeu[i] = max(0.0, min(6.0, v))
        j.sauver()
        self.varJ[i].set(f"{j.jeu[i]:.1f}")

    def _jeuParam(self, attr, v, lim):
        j = self.app.b.servos.jeu
        setattr(j, attr, max(0.0, min(lim, v)))
        j.sauver()
        self.varJP[attr].set(f"{getattr(j, attr):.2f}")

# ======================================================================================
class OngletOutils(ttk.Frame):
    """Étape 1 : enregistrement CSV et sauvegardes. Les autres outils arrivent ensuite."""

    def __init__(self, parent, app):
        super().__init__(parent, padding=(8, 6))
        self.app = app
        f = Cadre(self, "Enregistrement")
        f.pack(fill="x")
        self.BCsv = Bouton(f, text="Démarrer enregistrement CSV", command=app.basculerCSV,
                           style="danger-outline")
        self.BCsv.pack(fill="x", pady=2)
        self.lblCsv = Texte(f, "fichiers dans logs/ (mêmes colonnes que v53 : analyse_pid.py les lit)",
                            discret=True, petit=True, wraplength=LARG, justify="left")
        self.lblCsv.pack(fill="x")

        f = Cadre(self, "Sauvegardes des réglages")
        f.pack(fill="x", pady=(8, 0))
        fr = ttk.Frame(f)
        fr.pack(fill="x")
        Bouton(fr, text="Sauvegarder", command=app.sauvegarder, style="success-outline").pack(side="left")
        Bouton(fr, text="Restaurer…", command=app.restaurer, style="light-outline").pack(side="left", padx=6)
        self.lblSauv = Texte(f, "", discret=True, petit=True)
        self.lblSauv.pack(fill="x")

        f = Cadre(self, "Fenêtre")
        f.pack(fill="x", pady=(8, 0))
        Bouton(f, text="Disposition par défaut (taille et panneaux)", command=app.dispositionParDefaut,
               style="light-outline").pack(fill="x", pady=2)

        f = Cadre(self, "Plateau")
        f.pack(fill="x", pady=(8, 0))
        fr = ttk.Frame(f)
        fr.pack(fill="x")
        Texte(fr, "Diamètre (mm)").pack(side="left")
        self.varDiam = tk.StringVar(value=f"{config.PLATEAU_D_MM:g}")
        Saisie(fr, self.varDiam, width=6).pack(side="left", padx=(6, 6))
        Bouton(fr, text="Appliquer (redémarre)", command=self._diametre,
               style="light-outline").pack(side="left")
        Texte(f, "270 = plateau d'origine · 250 = plateau v3 (Bambu P2S)", discret=True,
              petit=True).pack(anchor="w")

        f = Cadre(self, "Version")
        f.pack(fill="x", pady=(8, 0))
        Texte(f, VERSION, justify="left", discret=True, petit=True, wraplength=LARG).pack(fill="x")
        Texte(f, justify="left", discret=True, petit=True, wraplength=LARG, text=(
            "Encore dans interface.py v53 seulement : auto-réglage PID, cartographie, test de "
            "direction, analyse CSV (analyse_pid.py lit les CSV de logs/).")).pack(fill="x", pady=(4, 0))

    def _diametre(self):
        try:
            d = float(self.varDiam.get().replace(",", "."))
        except ValueError:
            return
        if not 100 <= d <= 400 or abs(d - config.PLATEAU_D_MM) < 0.05:
            return
        if confirmer("Diamètre du plateau", f"Plateau Ø{d:g} mm ?\nL'interface va redémarrer."):
            config.ecrire("plateau", {"diametre_mm": d})
            self.app.redemarrer()

    def majCSV(self, actif, txt=None):
        self.BCsv.configure(text="●  Arrêter enregistrement CSV" if actif else "Démarrer enregistrement CSV")
        styleBouton(self.BCsv, "danger" if actif else "danger-outline")
        if txt:
            self.lblCsv.config(text=txt)
