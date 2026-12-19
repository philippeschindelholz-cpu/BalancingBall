# -*- coding: utf-8 -*-
"""Calibration de l'objectif au damier (reprise de la v53 / v62), dans une fenêtre :

  - image BRUTE de la caméra (avant correction), damier détecté en direct dans un
    fil séparé (findChessboardCornersSB peut prendre ~0,2 s) ;
  - « Capturer » (ou Espace) garde la vue courante ; 15 vues conseillées, variées en
    position dans l'image ET en inclinaison (zones couvertes affichées) ;
  - « Calculer » : cv2.calibrateCamera, erreur de reprojection, enregistrement du
    calibration*.npz DE LA CAMÉRA CHOISIE (copie de l'ancien), application immédiate ;
  - régulation arrêtée et bloquée tant que la fenêtre est ouverte.
"""
import os
import threading
import time
import tkinter as tk
from math import acos, degrees
from tkinter import ttk

import cv2
import numpy as np
from PIL import Image, ImageTk

from .. import config
from .theme import UI, Bouton, Saisie, Texte, confirmer

NOM = "calibration objectif"
COLS, ROWS, CASE_MM = 17, 12, 10.0          # valeurs de calibration_camera.py
VUES_CONSEILLEES = 15
POS_BINS, ANGLE_PAS, ANGLE_BINS = 3, 15, 4
AFF_LARG = 640


def _objp(cols, rows, case):
    o = np.zeros((rows * cols, 3), np.float32)
    o[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * case
    return o


def detecter(gray, cols, rows, case):
    """(trouvé, coins (N,1,2), inclinaison °, zone) — même méthode que la v53."""
    trouve, coins = cv2.findChessboardCornersSB(
        gray, (cols, rows), flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
    if not trouve:
        fl = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FILTER_QUADS
        trouve, coins = cv2.findChessboardCorners(gray, (cols, rows), fl)
        if trouve:
            crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            coins = cv2.cornerSubPix(gray, coins, (11, 11), (-1, -1), crit)
    if not trouve:
        return False, None, None, None
    coins = np.asarray(coins, np.float32).reshape(-1, 1, 2)
    h, w = gray.shape
    K0 = np.array([[w, 0, w / 2.0], [0, w, h / 2.0], [0, 0, 1.0]])
    ok, rvec, _t = cv2.solvePnP(_objp(cols, rows, case), coins, K0, None)
    tilt = 0.0
    if ok:
        R, _ = cv2.Rodrigues(rvec)
        tilt = degrees(acos(min(1.0, abs(float((R @ np.array([0, 0, 1.0]))[2])))))
    cx = float(np.mean(coins[:, 0, 0])) / w
    cy = float(np.mean(coins[:, 0, 1])) / h
    zone = (min(int(cx * POS_BINS), POS_BINS - 1), min(int(cy * POS_BINS), POS_BINS - 1),
            min(int(tilt // ANGLE_PAS), ANGLE_BINS - 1))
    return True, coins, tilt, zone


def calculer(obj, img, taille):
    """cv2.calibrateCamera -> (rms, K, D, erreur moyenne)."""
    rms, K, D, rv, tv = cv2.calibrateCamera(obj, img, taille, None, None)
    errs = []
    for o, i_, r_, t_ in zip(obj, img, rv, tv):
        p, _ = cv2.projectPoints(o, r_, t_, K, D)
        errs.append(cv2.norm(i_, p, cv2.NORM_L2) / len(p))
    return rms, K, D, float(np.mean(errs))


def infoCalibration():
    """Texte court sur le fichier de calibration de la caméra choisie."""
    f = config.chemin("calibration")
    try:
        d = np.load(f)
        K = d["camera_matrix"]
        err = float(d["reprojection_error"]) if "reprojection_error" in d.files else None
        date = time.strftime("%d.%m.%Y %H:%M", time.localtime(os.path.getmtime(f)))
        return (f"{os.path.basename(f)} : focale {float(K[1][1]):.0f} px"
                + (f", erreur {err:.3f} px" if err is not None else "") + f" ({date})")
    except FileNotFoundError:
        return f"pas de {os.path.basename(f)} : distorsion non corrigée"
    except Exception as e:
        return f"{os.path.basename(f)} illisible ({e})"


class FenetreCalibCamera:
    def __init__(self, app):
        self.app = app
        b = app.b
        self.actif = True
        self.obj, self.img, self.zones = [], [], set()
        self.taille = None
        self._verrou = threading.Lock()
        self._det = {"occupe": False, "trouve": False, "coins": None, "tilt": None, "zone": None,
                     "dims": None, "taille": None}
        self._photo = None
        if b.enMarche:
            b.arreter("calibration objectif")
        b.bloquants.add(NOM)

        w = self.win = tk.Toplevel(app.root)
        w.title("Calibration de l'objectif (damier) — " + b.camera.nom)
        w.transient(app.root)
        w.protocol("WM_DELETE_WINDOW", self.fermer)
        self.lblImg = tk.Label(w, bg="#000000")
        self.lblImg.pack(padx=8, pady=(8, 0))
        fb = ttk.Frame(w, padding=8)
        fb.pack(fill="x")
        self.varCols = tk.StringVar(value=str(COLS))
        self.varRows = tk.StringVar(value=str(ROWS))
        self.varCase = tk.StringVar(value=f"{CASE_MM:g}")
        for c, (t, v) in enumerate((("coins largeur", self.varCols), ("coins hauteur", self.varRows),
                                    ("case (mm)", self.varCase))):
            Texte(fb, t, discret=True).grid(row=0, column=2 * c, sticky="e", padx=(0 if c == 0 else 12, 4))
            Saisie(fb, v, width=5).grid(row=0, column=2 * c + 1, sticky="w")
        self.lblVues = Texte(fb, "")
        self.lblVues.grid(row=0, column=6, sticky="e", padx=(16, 0))
        fb2 = ttk.Frame(w, padding=(8, 0, 8, 8))
        fb2.pack(fill="x")
        self.BCapt = Bouton(fb2, text="Capturer (Espace)", command=self.capturer, style="success", width=18)
        self.BCapt.pack(side="left")
        Bouton(fb2, text="Effacer les vues", command=self.effacer, style="light-outline").pack(side="left", padx=6)
        self.BCalc = Bouton(fb2, text="Calculer et appliquer", command=self.calculer, style="primary", width=20)
        self.BCalc.pack(side="left", padx=6)
        Bouton(fb2, text="Fermer", command=self.fermer, style="secondary").pack(side="right")
        self.lblRes = Texte(w, justify="left", discret=True, wraplength=AFF_LARG, text=(
            "Damier bien à plat (imprimé ou sur écran, luminosité max). Varier la position dans "
            "l'image et l'inclinaison (jusqu'à ~45°) ; viser aussi les coins de l'image. "
            "Fichier : " + os.path.basename(config.chemin("calibration"))))
        self.lblRes.pack(fill="x", padx=8, pady=(0, 8))
        w.bind("<space>", self.capturer)
        self.rafraichir()

    # -------------------------------------------------------------------------------------
    def dims(self):
        try:
            cols, rows = int(self.varCols.get()), int(self.varRows.get())
            case = float(str(self.varCase.get()).replace(",", "."))
            if cols >= 3 and rows >= 3 and case > 0:
                return cols, rows, case
        except (ValueError, tk.TclError):
            pass
        return COLS, ROWS, CASE_MM

    def _detecter(self, gray, cols, rows, case):
        try:
            trouve, coins, tilt, zone = detecter(gray, cols, rows, case)
            with self._verrou:
                self._det.update(trouve=trouve, coins=coins, tilt=tilt, zone=zone,
                                 dims=(cols, rows), taille=(gray.shape[1], gray.shape[0]))
        except Exception as e:
            print("Calibration objectif : détection impossible :", e)
        finally:
            self._det["occupe"] = False

    def rafraichir(self):
        if not self.actif:
            return
        brut = self.app.b.camera.image
        cols, rows, case = self.dims()
        if brut is not None and not self._det["occupe"]:
            self._det["occupe"] = True
            g = cv2.cvtColor(brut, cv2.COLOR_BGR2GRAY)
            threading.Thread(target=self._detecter, args=(g, cols, rows, case), daemon=True).start()
        if brut is None:
            aff = np.zeros((config.CAM_H, config.CAM_W, 3), np.uint8)
            cv2.putText(aff, "pas d'image camera", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        else:
            aff = brut.copy()
        with self._verrou:
            d = dict(self._det)
        trouve = d["trouve"] and d["dims"] == (cols, rows)
        if trouve:
            cv2.drawChessboardCorners(aff, (cols, rows), d["coins"], True)
            nouv = d["zone"] not in self.zones
            cv2.putText(aff, f"damier detecte - inclinaison {d['tilt']:.0f} deg - "
                        + ("NOUVELLE pose" if nouv else "pose deja couverte"), (10, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0) if nouv else (0, 165, 255), 2)
        else:
            cv2.putText(aff, f"damier {cols}x{rows} coins non detecte", (10, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        n = len(self.obj)
        cv2.putText(aff, f"vues : {n} / {VUES_CONSEILLEES}   zones couvertes : "
                    f"{len(self.zones)}/{POS_BINS * POS_BINS * ANGLE_BINS}",
                    (10, aff.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 2)
        if aff.shape[1] > AFF_LARG:
            k = AFF_LARG / aff.shape[1]
            aff = cv2.resize(aff, (AFF_LARG, int(aff.shape[0] * k)))
        im = Image.fromarray(cv2.cvtColor(aff, cv2.COLOR_BGR2RGB))
        if self._photo is not None and (self._photo.width(), self._photo.height()) == im.size:
            self._photo.paste(im)
        else:
            self._photo = ImageTk.PhotoImage(image=im)
            self.lblImg.configure(image=self._photo)
        self.BCapt.configure(state="normal" if trouve else "disabled")
        self.BCalc.configure(state="normal" if n >= 5 else "disabled")
        self.lblVues.config(text=f"{n} vue(s)" + ("" if n >= VUES_CONSEILLEES
                                                 else f" — {VUES_CONSEILLEES} conseillées"),
                            fg=UI["success"] if n >= VUES_CONSEILLEES else UI["warning"])
        self.win.after(66, self.rafraichir)

    def capturer(self, e=None):
        if e is not None and isinstance(getattr(e, "widget", None), (tk.Entry, ttk.Entry)):
            return
        cols, rows, case = self.dims()
        with self._verrou:
            d = dict(self._det)
        if not (d["trouve"] and d["dims"] == (cols, rows)):
            return
        if self.obj and len(self.obj[0]) != cols * rows:
            self.effacer()                    # taille de damier changée : on repart à zéro
        self.obj.append(_objp(cols, rows, case))
        self.img.append(d["coins"].copy())
        self.zones.add(d["zone"])
        self.taille = d["taille"]
        print(f"Calibration objectif : vue {len(self.obj)} capturée (zone {d['zone']})")

    def effacer(self):
        self.obj.clear()
        self.img.clear()
        self.zones.clear()
        self.lblRes.config(text="vues effacées", fg=UI["muted"])

    def calculer(self):
        if len(self.obj) < 5:
            return
        taille = self.taille or (config.CAM_W, config.CAM_H)
        self.lblRes.config(text="calcul en cours…", fg=UI["warning"])
        self.win.update_idletasks()
        try:
            rms, K, D, moy = calculer(self.obj, self.img, taille)
        except cv2.error as e:
            self.lblRes.config(text=f"échec du calcul : {e}", fg=UI["danger"])
            return
        qualite = ("excellente" if rms < 0.5 else "bonne" if rms < 1.0
                   else "moyenne" if rms < 2.0 else "à refaire")
        k = D.ravel()
        txt = (f"RMS {rms:.3f} px ({qualite}) · erreur moyenne {moy:.4f} px · {len(self.obj)} vues\n"
               f"f = {K[0, 0]:.0f} / {K[1, 1]:.0f} px · centre ({K[0, 2]:.0f}, {K[1, 2]:.0f}) · "
               f"k1 {k[0]:+.3f} k2 {k[1]:+.3f}")
        if rms >= 2.0 and not confirmer("Calibration objectif", txt + "\n\nRésultat médiocre. "
                                        "L'appliquer quand même ?"):
            self.lblRes.config(text=txt + " · NON appliqué", fg=UI["danger"])
            return
        try:
            self.app.b.red.appliquerCalibration(K, D, taille, moy)
        except Exception as e:
            self.lblRes.config(text=f"enregistrement impossible : {e}", fg=UI["danger"])
            return
        b = self.app.b
        b.red.perspAvertissement = "perspective À REFAIRE (nouvelle calibration de l'objectif)"
        b.det.oublierTaille()
        self.lblRes.config(text=txt + " · enregistré et appliqué — refaire la perspective",
                           fg=UI["success"] if rms < 1.0 else UI["warning"])
        print("Calibration objectif :", txt.replace("\n", " | "))
        self.app.calibCameraAppliquee()

    def fermer(self):
        self.actif = False
        try:
            self.win.destroy()
        except Exception:
            pass
        self.app.calibCameraFermee()
