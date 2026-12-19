# -*- coding: utf-8 -*-
"""Vision : image du plateau redressée, puis détection de la balle.

Redresseur : correction d'objectif (calibration.npz), correction de perspective (le
bord du plateau, ellipse vue de biais, est ramené à un cercle de PLATEAU_R_IMG px
centré), rotation logicielle (caméra fixe, v53). Objectif + perspective + rotation
sont appliqués en UNE seule passe (carte combinée, v50).

Detecteur : masque couleur (HSV ; caméra monochrome -> V), choix de la balle parmi
les zones (forme, taille apprise, suivi du flou de mouvement, « main » à côté),
filtre des fausses détections (hors plateau, saut impossible), indicateurs qualité.
"""
import os
import shutil
import time
from collections import deque
from math import acos, degrees, hypot

import cv2
import imutils
import numpy as np

from . import config

UNDIST_MODE = "v38_hauteur_complete"
PERSP_NB_POINTS = 8
PERSP_MIN_POINTS = 5
PERSP_MARGE = 120         # marge grise autour de l'image complète pendant les clics


# ======================================================================================
class Redresseur:
    def __init__(self):
        self.K = None                # matrice caméra (calibration.npz)
        self.D = None                # coefficients de distorsion
        self.perspM = None           # image complète -> image du plateau (2 x 3)
        self.perspInfo = ""
        self.perspAvertissement = ""
        self.rotation = 0.0          # °, sens trigonométrique à l'écran
        self.bord = None             # contour du champ caméra dans l'image du plateau
        self._undist = {}
        self._combo = {}
        self.chargerCalibration()
        self.chargerPerspective()
        self.chargerRotation()

    # --- calibration de l'objectif -----------------------------------------------
    def chargerCalibration(self):
        f = config.chemin("calibration")
        if os.path.isfile(f):
            d = np.load(f)
            self.K, self.D = d["camera_matrix"], d["dist_coeffs"]
            print(f"Calibration chargée depuis '{f}'")
        else:
            print(f"Avertissement : '{f}' introuvable — distorsion non corrigée.")
        self._undist.clear()
        self._combo.clear()

    def appliquerCalibration(self, K, D, taille, erreur):
        """Nouvelle calibration : copie l'ancien fichier, enregistre, applique."""
        f = config.chemin("calibration")
        if os.path.isfile(f):
            sauve = f.replace(".npz", "_avant_" + time.strftime("%Y%m%d_%H%M%S") + ".npz")
            shutil.copy2(f, sauve)
            print("Calibration caméra : ancien fichier copié dans", os.path.basename(sauve))
        np.savez(f, camera_matrix=K, dist_coeffs=D, img_size=np.array(taille),
                 reprojection_error=erreur)
        self.K, self.D = K, D
        self._undist.clear()
        self._combo.clear()

    def _K2(self, w, h):
        """Focale qui garde toute la HAUTEUR de l'image après correction (v38)."""
        if self._undist.get("size") != (w, h):
            K = np.asarray(self.K, dtype=np.float64)
            bords = np.array([[[K[0, 2], 0]], [[K[0, 2], h - 1]],
                              [[0, K[1, 2]]], [[w - 1, K[1, 2]]]], np.float32)
            n = cv2.undistortPoints(bords, K, self.D).reshape(-1, 2)
            f2 = min((h - 1) / (n[1, 1] - n[0, 1]), K[1, 1])
            r = K[0, 0] / K[1, 1]
            K2 = np.array([[f2 * r, 0, (w - 1) / 2 - f2 * r * (n[2, 0] + n[3, 0]) / 2],
                           [0, f2, (h - 1) / 2 - f2 * (n[0, 1] + n[1, 1]) / 2],
                           [0, 0, 1]])
            m1, m2 = cv2.initUndistortRectifyMap(K, self.D, None, K2, (w, h), cv2.CV_16SC2)
            self._undist.update(size=(w, h), m1=m1, m2=m2, K2=K2)
            print(f"Correction objectif : focale {K[1, 1]:.0f} -> {f2:.0f} px (hauteur complète gardée)")
        return self._undist["K2"]

    def redresser(self, frame):
        """Image complète corrigée de la distorsion (sans perspective)."""
        if self.K is None or self.D is None:
            return frame
        h, w = frame.shape[:2]
        self._K2(w, h)
        return cv2.remap(frame, self._undist["m1"], self._undist["m2"], cv2.INTER_LINEAR)

    # --- perspective + rotation ------------------------------------------------
    def matRotation(self):
        return cv2.getRotationMatrix2D((float(config.CX), float(config.CY)),
                                       float(self.rotation), 1.0).astype(np.float32)

    def matEffective(self):
        """Image complète -> image du plateau : perspective puis rotation."""
        if self.perspM is None:
            return None
        if abs(self.rotation) < 1e-9:
            return self.perspM
        R = self.matRotation().astype(np.float64)
        P = np.asarray(self.perspM, np.float64)
        A = R[:, :2] @ P[:, :2]
        t = R[:, :2] @ P[:, 2] + R[:, 2]
        return np.hstack([A, t.reshape(2, 1)]).astype(np.float32)

    def _remapCombine(self, frame):
        h, w = frame.shape[:2]
        Mp = self.matEffective()
        cle = (id(self.K), id(self.D), Mp.tobytes(), (w, h))
        if self._combo.get("cle") != cle:
            Minv = cv2.invertAffineTransform(Mp)
            n = config.IMG
            u, v = np.meshgrid(np.arange(n, dtype=np.float32), np.arange(n, dtype=np.float32))
            X = (Minv[0, 0] * u + Minv[0, 1] * v + Minv[0, 2]).astype(np.float32)
            Y = (Minv[1, 0] * u + Minv[1, 1] * v + Minv[1, 2]).astype(np.float32)
            if self.K is not None and self.D is not None:
                K2 = self._K2(w, h)
                mx, my = cv2.initUndistortRectifyMap(np.asarray(self.K, np.float64), self.D,
                                                     None, K2, (w, h), cv2.CV_32FC1)
                cx = cv2.remap(mx, X, Y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=-1)
                cy = cv2.remap(my, X, Y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=-1)
            else:
                cx, cy = X, Y
            m1, m2 = cv2.convertMaps(cx, cy, cv2.CV_16SC2)
            self._combo.update(cle=cle, m1=m1, m2=m2)
        return cv2.remap(frame, self._combo["m1"], self._combo["m2"], cv2.INTER_LINEAR)

    def imagePlateau(self, frame, perspActive):
        """Image IMG x IMG du plateau, centrée en (CX, CY)."""
        n = config.IMG
        if frame is None:
            return np.zeros((n, n, 3), dtype=np.uint8)
        if perspActive and self.perspM is not None:
            return self._remapCombine(frame)
        full = self.redresser(frame)
        h, w = full.shape[:2]
        x0 = max(0, (w - h) // 2)
        img = full[0:h, x0:x0 + h].copy()
        if img.shape[0] != n or img.shape[1] != n:
            img = cv2.resize(img, (n, n))
        if abs(self.rotation) > 1e-9:
            img = cv2.warpAffine(img, self.matRotation(), (n, n))
        return img

    def majBord(self):
        """Contour du champ caméra après correction, et part du plateau visible."""
        Mp = self.matEffective()
        if Mp is None:
            self.bord = None
            return None
        W, H = config.CAM_W, config.CAM_H
        coins = np.array([[0, 0], [W - 1, 0], [W - 1, H - 1], [0, H - 1]], dtype=np.float32)
        self.bord = cv2.transform(coins.reshape(-1, 1, 2), Mp).reshape(-1, 2).astype(np.int32)
        vis = cv2.warpAffine(np.full((H, W), 255, np.uint8), Mp, (config.IMG, config.IMG))
        disque = np.zeros((config.IMG, config.IMG), np.uint8)
        cv2.circle(disque, (config.CX, config.CY), config.PLATEAU_R_IMG, 255, -1)
        return float(np.count_nonzero(cv2.bitwise_and(vis, disque))) / max(1, np.count_nonzero(disque))

    def calculerPerspective(self, pts):
        """Ellipse ajustée sur les clics du bord -> cercle centré. Renvoie l'écart max (px)."""
        P = np.array(pts, dtype=np.float32)
        (cx_, cy_), (w_, h_), ang = cv2.fitEllipse(P)
        a_, b_ = max(w_, h_) / 2.0, min(w_, h_) / 2.0
        th = np.radians(ang)
        R = np.array([[np.cos(th), np.sin(th)], [-np.sin(th), np.cos(th)]])
        q = (P - [cx_, cy_]) @ R.T
        rr = np.sqrt((q[:, 0] / (w_ / 2)) ** 2 + (q[:, 1] / (h_ / 2)) ** 2)
        residu = float(np.max(np.abs(rr - 1)) * a_)
        rayon = float(config.PLATEAU_R_IMG)
        sx, sy = rayon / (w_ / 2.0), rayon / (h_ / 2.0)
        c, s_ = np.cos(th), np.sin(th)
        Rot = np.array([[c, -s_], [s_, c]])
        A = Rot @ np.diag([sx, sy]) @ Rot.T
        tvec = np.array([float(config.CX), float(config.CY)]) - A @ np.array([cx_, cy_])
        self.perspM = np.hstack([A, tvec.reshape(2, 1)]).astype(np.float32)
        incl = degrees(acos(min(1.0, b_ / a_)))
        frac = self.majBord()
        self.perspInfo = (f"plateau Ø{2 * a_:.0f} px -> échelle ×{rayon / a_:.2f}, inclinaison "
                          f"≈ {incl:.0f}°, centre ({cx_ - config.CAM_W / 2:+.0f},"
                          f"{cy_ - config.CAM_H / 2:+.0f}) px, visible {100 * frac:.0f} %")
        self.perspAvertissement = ""
        print("Perspective :", self.perspInfo, f"(écart clics/ellipse max {residu:.1f} px)")
        config.ecrire("perspective", {"M": self.perspM.tolist(), "info": self.perspInfo,
                                      "points": [list(map(float, p)) for p in pts],
                                      "repere": "image_complete",
                                      "rayon": config.PLATEAU_R_IMG, "undist": UNDIST_MODE})
        self._combo.clear()
        return residu

    def chargerPerspective(self):
        v = config.lire("perspective")
        if not v:
            return
        try:
            if v.get("repere") != "image_complete" and v.get("points"):
                # ancien réglage (<= v29) : points cliqués dans le carré central
                dx = (config.CAM_W - config.CAM_H) / 2.0
                self.calculerPerspective([(float(a) + dx, float(b)) for a, b in v["points"]])
                return
            self.perspM = np.array(v["M"], dtype=np.float32)
            self.perspInfo = v.get("info", "")
            if self.K is not None and v.get("undist") != UNDIST_MODE:
                self.perspAvertissement = "perspective À REFAIRE (correction d'objectif changée)"
            print("Perspective chargée :", self.perspInfo)
        except Exception as e:
            print("Lecture perspective impossible :", e)
        self.majBord()

    def chargerRotation(self):
        self.rotation = float(config.lire("rotation").get("rotation", 0.0))
        if self.rotation:
            print(f"Rotation image chargée : {self.rotation:+.1f}°")
        self.majBord()

    def reglerRotation(self, nouv):
        """Nouvelle rotation (°). Renvoie le décalage appliqué (pour corriger phi0)."""
        nouv = round(((float(nouv) + 180.0) % 360.0) - 180.0, 1)
        delta = nouv - self.rotation
        self.rotation = nouv
        config.ecrire("rotation", {"rotation": self.rotation})
        self._combo.clear()
        self.majBord()
        return delta


# ======================================================================================
BALLE_R_MIN, BALLE_R_MAX = 10, 90     # px, bornes larges avant apprentissage
BALLE_REMP_MIN = 0.55                 # surface ENVELOPPE / cercle englobant
BALLE_SOLID_MIN = 0.75                # surface / surface enveloppe (doigts -> bas)
SUIVI_DUREE = 0.3                     # s : suivi d'une balle floue (mouvement rapide)
SUIVI_SOLID_MIN = 0.88
SUIVI_LARGEUR_MAX = 1.2               # largeur max / diamètre de la balle
SUIVI_AIRE_MAX = 2.2                  # surface max / surface de la balle nette
SUIVI_DIST_MIN = 80                   # px
REAPPRENDRE_S = 1.0                   # s sans balle acceptée -> taille réapprise
MAIN_DIST = 110                       # px : zone voisine = main qui tient la balle
DET_R_MAX = config.PLATEAU_R_IMG - 11 # px du centre : au-delà = reflet du bord
DET_SAUT_MAX = 65                     # px entre deux images : à confirmer
CALIB_ZONE = 5                        # demi-taille de la zone de calibration couleur
TOL_DEFAUT = (15, 70, 70)             # tolérances H, S, V par défaut
# v65c : contrôle du diamètre de la balle. Le diamètre attendu (mm) est réglé page
# « Balle » ; une zone n'est acceptée comme balle que si son diamètre est dans la
# tolérance. 0 = pas de contrôle (taille apprise, comme avant).
TOL_DIAM_DEFAUT = 20.0                # ± % autour du diamètre attendu
DIAM_MIN_MM, DIAM_MAX_MM = 10.0, 120.0
DIAM_MESURE_MIN = 20.0                # mm : « Mesurer la balle » ignore les zones plus petites
MASQUE_BORD = 3.8                     # px : le lissage du masque grossit la zone d'autant


class Detecteur:
    def __init__(self):
        v = config.lire("video")
        self.H, self.S, self.V = int(v.get("H", 0)), int(v.get("S", 0)), int(v.get("V", 0))
        self.tol = [int(v.get("tolH", TOL_DEFAUT[0])), int(v.get("tolS", TOL_DEFAUT[1])),
                    int(v.get("tolV", TOL_DEFAUT[2]))]
        self.figer = int(v.get("figer", 0))
        self.expo = float(v.get("expo", -6))
        self.wb = float(v.get("wb", 4500))
        self.calibInfo = f"H={self.H} S={self.S} V={self.V}" if v else ""
        if v:
            print(f"Réglage vidéo chargé : {self.calibInfo}")
        self.diamMm = float(v.get("diam_mm", 0.0))          # v65c : 0 = pas de contrôle
        if not DIAM_MIN_MM <= self.diamMm <= DIAM_MAX_MM:
            self.diamMm = 0.0
        self.tolDiam = float(np.clip(v.get("tol_diam", TOL_DIAM_DEFAUT), 5.0, 50.0))
        self.vus = deque(maxlen=40)   # (t, rayon px) de la zone la plus ronde, acceptée ou non
        self.filtreForme = True
        self.rayons = deque(maxlen=60)
        self.derniere = None          # ((x, y), r, t)
        self.derniereAcceptee = 0.0
        self.diag = ""
        self.det = {"pos": None, "t": 0.0, "cand": None, "refus": 0}
        self.qual = {"remp": None, "solid": None, "r": None, "rmed": None, "det": 0, "diam": None,
                     "refusImg": False, "periode": None, "lum": None, "masque": None,
                     "tPrec": None}

    def sauver(self):
        config.ecrire("video", {"H": self.H, "S": self.S, "V": self.V,
                                "tolH": self.tol[0], "tolS": self.tol[1], "tolV": self.tol[2],
                                "figer": self.figer, "expo": self.expo, "wb": self.wb,
                                "diam_mm": round(self.diamMm, 1), "tol_diam": self.tolDiam})

    # --- v65c : diamètre de la balle ------------------------------------------------
    @staticmethod
    def diamDe(r):
        """Diamètre (mm) d'une zone de rayon r (px) dans l'image du plateau."""
        return 2.0 * max(r - MASQUE_BORD, 0.0) * config.MM_PAR_PX

    def bornesDiam(self):
        """(min, max) en mm du diamètre accepté, ou None si le contrôle est coupé."""
        if self.diamMm <= 0:
            return None
        return self.diamMm * (1 - self.tolDiam / 100.0), self.diamMm * (1 + self.tolDiam / 100.0)

    def _bornesRayon(self):
        lo, hi = self.bornesDiam()
        return (lo / 2.0 * config.PX_PAR_MM + MASQUE_BORD, hi / 2.0 * config.PX_PAR_MM + MASQUE_BORD)

    def diamVu(self):
        """Diamètre (mm) de la zone ronde vue en ce moment (médiane sur 0,5 s), ou None."""
        now = time.time()
        r = [x[1] for x in self.vus if now - x[0] < 0.5]
        return self.diamDe(float(np.median(r))) if len(r) >= 5 else None

    def reglerDiam(self, mm=None, tol=None):
        if mm is not None:
            self.diamMm = float(mm) if DIAM_MIN_MM <= float(mm) <= DIAM_MAX_MM else 0.0
            self.oublierTaille()
        if tol is not None:
            self.tolDiam = float(np.clip(tol, 5.0, 50.0))
        self.sauver()

    def oublierTaille(self):
        self.rayons.clear()
        self.derniere = None

    def calibrer(self, imgHSV, mx, my):
        """Couleur de la balle mesurée sur une zone 11 x 11 px autour du clic."""
        z = imgHSV[max(my - CALIB_ZONE, 0):my + CALIB_ZONE + 1,
                   max(mx - CALIB_ZONE, 0):mx + CALIB_ZONE + 1].reshape(-1, 3).astype(float)
        ang = z[:, 0] * np.pi / 90.0
        hm = (np.degrees(np.arctan2(np.sin(ang).mean(), np.cos(ang).mean())) / 2.0) % 180
        dh = np.abs(((z[:, 0] - hm + 90) % 180) - 90)
        self.H = int(round(hm))
        self.S = int(np.median(z[:, 1]))
        self.V = int(np.median(z[:, 2]))
        self.tol = [int(np.clip(np.percentile(dh, 90) * 2 + 6, 8, 30)),
                    int(np.clip(np.percentile(np.abs(z[:, 1] - self.S), 90) * 2 + 30, 40, 100)),
                    int(np.clip(np.percentile(np.abs(z[:, 2] - self.V), 90) * 2 + 40, 50, 100))]
        self.calibInfo = f"H={self.H} S={self.S} V={self.V}"
        print(f"Couleur balle calibrée : {self.calibInfo}  tolérances "
              f"H±{self.tol[0]} S±{self.tol[1]} V±{self.tol[2]}")
        self.sauver()

    def masque(self, imgHSV):
        th, ts, tv = self.tol
        H, S, V = self.H, self.S, self.V
        sLo, sHi = max(S - ts, 0), min(S + ts, 255)
        vLo, vHi = max(V - tv, 0), min(V + tv, 255)
        hLo, hHi = H - th, H + th
        if hLo < 0 or hHi > 179:            # la plage traverse 0/180 : deux morceaux
            m1 = cv2.inRange(imgHSV, np.array([max(hLo, 0), sLo, vLo]),
                             np.array([min(hHi, 179), sHi, vHi]))
            if hLo < 0:
                m2 = cv2.inRange(imgHSV, np.array([180 + hLo, sLo, vLo]), np.array([179, sHi, vHi]))
            else:
                m2 = cv2.inRange(imgHSV, np.array([0, sLo, vLo]), np.array([hHi - 180, sHi, vHi]))
            return cv2.bitwise_or(m1, m2)
        return cv2.inRange(imgHSV, np.array([hLo, sLo, vLo]), np.array([hHi, sHi, vHi]))

    # --- détection complète d'une image --------------------------------------------
    def analyser(self, img, perspActive, imageVue=True):
        """img : image du plateau (modifiée : hors plateau masqué).
        Renvoie (balle ((x, y), r) ou None, mainVue, masque, imgHSV)."""
        cercle = np.zeros(img.shape, dtype=np.uint8)
        cv2.circle(cercle, (config.CX, config.CY),
                   config.PLATEAU_R_IMG + 12 if perspActive else 270, (255, 255, 255), -1, 8, 0)
        np.bitwise_and(img, cercle, out=img)
        imgHSV = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        q = self.qual
        tq = time.time()
        q["periode"] = (tq - q["tPrec"]) * 1000 if q["tPrec"] else None
        q["tPrec"] = tq
        q["lum"] = float(cv2.mean(imgHSV[::4, ::4, 2])[0]) if imageVue else None
        mask = self.masque(imgHSV)
        mask = cv2.blur(mask, (6, 6))
        mask = cv2.erode(mask, None, iterations=2)
        mask = cv2.dilate(mask, None, iterations=2)
        cnts = imutils.grab_contours(cv2.findContours(mask.copy(), cv2.RETR_EXTERNAL,
                                                      cv2.CHAIN_APPROX_SIMPLE))
        q.update(remp=None, solid=None)
        q["masque"] = 100.0 * np.count_nonzero(mask[::4, ::4]) / mask[::4, ::4].size
        refus0 = self.det["refus"]
        balle, mainVue = self._choisir(cnts, perspActive)
        if balle is not None:
            balle = self._filtrer(balle, perspActive)
        q["refusImg"] = self.det["refus"] > refus0
        q["det"] = 1 if (balle is not None and balle[1] > 10) else 0
        q["r"] = balle[1] if balle is not None else None
        q["rmed"] = float(np.median(self.rayons)) if len(self.rayons) >= 5 else None
        q["diam"] = self.diamDe(balle[1]) if (balle is not None and perspActive) else None
        return balle, mainVue, mask, imgHSV

    def _diagDiam(self, z, rmin, rmax):
        lo, hi = self.bornesDiam()
        if rmin <= z[1] <= rmax:
            return f"rejet: forme  D={self.diamDe(z[1]):.0f} mm remp={z[2]:.2f} solid={z[3]:.2f}"
        return f"rejet: diametre {self.diamDe(z[1]):.0f} mm hors {lo:.0f}-{hi:.0f} mm"

    def _mainPres(self, balle, grandes):
        return any(z is not balle and hypot(z[0][0] - balle[0][0], z[0][1] - balle[0][1])
                   < MAIN_DIST + z[1] for z in grandes)

    def _filtrer(self, balle, perspOn):
        (bx, by), r = balle
        now = time.time()
        d = self.det
        if perspOn and hypot(bx - config.CX, by - config.CY) > DET_R_MAX:
            d["refus"] += 1
            self.diag = f"refus : hors plateau ({hypot(bx - config.CX, by - config.CY):.0f} px)"
            return None
        p = d["pos"]
        if p is not None and now - d["t"] < 0.25 and hypot(bx - p[0], by - p[1]) > DET_SAUT_MAX:
            c = d["cand"]
            if c is None or hypot(bx - c[0], by - c[1]) > 40:
                d["cand"] = (bx, by)
                d["refus"] += 1
                self.diag = "refus : saut impossible (attente confirmation)"
                return None
        d.update(pos=(bx, by), t=now, cand=None)
        return balle

    def _choisir(self, cnts, perspOn=True):
        """((x, y), r) de la balle et mainVue (voir commentaires d'interface.py v24-v42)."""
        zones = []
        for c in cnts or []:
            A = cv2.contourArea(c)
            if A < 60:
                continue
            (cx_, cy_), r = cv2.minEnclosingCircle(c)
            hull = cv2.convexHull(c)
            Ah = cv2.contourArea(hull)
            remp = Ah / (np.pi * r * r) if r > 0 else 0
            solid = A / Ah if Ah > 0 else 0
            largeur = min(cv2.minAreaRect(c)[1])
            zones.append(((cx_, cy_), r, remp, solid, A, largeur))
        if not zones:
            self.diag = "aucune zone couleur"
            return None, False
        # v65c : « Ø vu » et bouton Mesurer = la zone la plus ronde d'au moins
        # DIAM_MESURE_MIN mm, acceptée ou non (sans ce minimum, un grain de bruit de
        # 15 px, plus « rond » que la balle, était mesuré à sa place). Avec un diamètre
        # imposé : la plus ronde dans la tolérance s'il y en a une.
        rMes = DIAM_MESURE_MIN / 2.0 * config.PX_PAR_MM + MASQUE_BORD
        rondes = [z for z in zones if rMes <= z[1] <= BALLE_R_MAX
                  and z[2] >= BALLE_REMP_MIN and z[3] >= BALLE_SOLID_MIN]
        # diamètre imposé (mm -> px valable seulement dans l'image redressée du plateau)
        fixe = self.diamMm > 0 and perspOn
        if fixe:
            rmin, rmax = self._bornesRayon()
            rondes = [z for z in rondes if rmin <= z[1] <= rmax] or rondes
        elif len(self.rayons) >= 20:
            rm = float(np.median(self.rayons))
            rmin, rmax = 0.6 * rm, 1.5 * rm
        else:
            rmin, rmax = BALLE_R_MIN, BALLE_R_MAX
        if rondes and perspOn:
            self.vus.append((time.time(), max(rondes, key=lambda q: q[2] * q[3])[1]))
        if not self.filtreForme:
            cand = [z for z in zones if rmin <= z[1] <= rmax] if fixe else zones
            if not cand:
                z = max(zones, key=lambda q: q[4])
                self.diag = self._diagDiam(z, rmin, rmax)
                return None, False
            z = max(cand, key=lambda q: q[4])
            self.diag = f"filtre forme OFF  r={z[1]:.0f}"
            self.qual.update(remp=z[2], solid=z[3])
            return (z[0], z[1]), False
        ok = [z for z in zones if rmin <= z[1] <= rmax and z[2] >= BALLE_REMP_MIN
              and z[3] >= BALLE_SOLID_MIN]
        grandes = [z for z in zones if z[1] >= 0.6 * rmin]
        suivi = []
        if self.derniere is not None and time.time() - self.derniere[2] < SUIVI_DUREE:
            (px, py), pr, _ = self.derniere
            if fixe:                                  # largeur comparée au diamètre attendu
                pr = (rmin + rmax) / 2.0
            rayon = max(SUIVI_DIST_MIN, 4 * pr)
            aireBalle = np.pi * pr * pr
            suivi = [z for z in zones if 0.7 * rmin <= z[1] <= 1.6 * rmax
                     and z[3] >= SUIVI_SOLID_MIN
                     and z[4] <= SUIVI_AIRE_MAX * aireBalle
                     and 0.75 * 2 * pr <= z[5] <= SUIVI_LARGEUR_MAX * 2 * pr
                     and hypot(z[0][0] - px, z[0][1] - py) <= rayon]
        if ok:
            balle = max(ok, key=lambda q: q[2] * q[3])
            mainVue = self._mainPres(balle, grandes)
        elif suivi:
            (px, py), _, _ = self.derniere
            balle = min(suivi, key=lambda q: hypot(q[0][0] - px, q[0][1] - py))
            mainVue = self._mainPres(balle, grandes)
            self.derniere = (balle[0], self.derniere[1], time.time())
            self.derniereAcceptee = time.time()
            self.diag = f"suivi (flou) r={balle[1]:.0f} remp={balle[2]:.2f} solid={balle[3]:.2f}"
            self.qual.update(remp=balle[2], solid=balle[3])
            return (balle[0], self.derniere[1]), mainVue
        else:
            # v65c : avec un diamètre imposé, une zone seule mais déformée n'est acceptée
            # que si son diamètre est lui aussi dans la tolérance
            plausibles = [z for z in grandes if (rmin <= z[1] <= rmax if fixe else z[1] <= rmax * 1.2)]
            if len(grandes) == 1 and plausibles:
                balle, mainVue = plausibles[0], False
            else:
                z = max(zones, key=lambda q: q[4])
                if fixe:
                    self.diag = self._diagDiam(z, rmin, rmax)
                    return None, len(grandes) > 0
                self.diag = (f"rejet: r={z[1]:.0f} ({rmin:.0f}-{rmax:.0f}) "
                             f"remp={z[2]:.2f} solid={z[3]:.2f}")
                if self.rayons and time.time() - self.derniereAcceptee > REAPPRENDRE_S:
                    self.oublierTaille()
                    self.diag += "  -> taille réapprise"
                return None, len(grandes) > 0
        self.diag = f"r={balle[1]:.0f} remp={balle[2]:.2f} solid={balle[3]:.2f}"
        if fixe:
            self.diag = f"D={self.diamDe(balle[1]):.0f} mm  " + self.diag
        self.qual.update(remp=balle[2], solid=balle[3])
        self.derniere = (balle[0], balle[1], time.time())
        self.derniereAcceptee = time.time()
        if not mainVue:
            self.rayons.append(balle[1])
        return (balle[0], balle[1]), mainVue
