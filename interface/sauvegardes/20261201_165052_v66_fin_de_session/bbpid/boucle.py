# -*- coding: utf-8 -*-
"""Traitement d'une image : vision -> régulation -> servos, sans aucune dépendance Tk.

La boucle est appelée par l'interface à chaque tour (lmain.after(1, …)) ; elle
renvoie False s'il n'y avait pas d'image nouvelle. L'interface lit ensuite les
résultats (position, état, image annotée) pour l'affichage.
"""
import time
from collections import deque
from math import hypot

import cv2
import numpy as np

from . import config
from .accel import Accelerometre, BoucleInclinaison, NiveauContinu
from .camera import Camera, choixMemorise
from .cinematique import Cinematique
from .journal import JournalCSV
from .regulation import CONSIGNE_SAUT_RAZ, Axes, Regulateur, Trajectoire
from .servos import Servos
from .vision import PERSP_MARGE, PERSP_MIN_POINTS, PERSP_NB_POINTS, Detecteur, Redresseur

PERTE_A_PLAT_S = 0.10      # s sans balle -> plateau à plat
BALL_LOST_S = 0.67         # s sans balle -> arrêt de la régulation

# démarrage automatique
AUTO_DELAI = 0.3
AUTO_IMMOBILE_PX = 6
AUTO_FRAMES_MIN = 2
AUTO_RAYON = 200
AUTO_FRAMES_LANCE = 2
AUTO_REARME = 6
AUTO_LANCE_S = 0.06
AUTO_REARME_S = 0.20


class AutoDemarrage:
    """La régulation démarre seule quand la balle est posée (ou lancée) sur le plateau,
    sans main à côté ; après un arrêt, se réarme quand la balle a été retirée."""

    def __init__(self):
        self.actif = True
        self.lance = True
        self.arme = True
        self.detect = 0
        self.absent = 0
        self.t0 = 0.0
        self.tAbs = 0.0
        self.pos = deque(maxlen=8)
        self.raison = ""

    def pas(self, b, detectee, bx, by, mainVue):
        """Renvoie True s'il faut démarrer la régulation maintenant."""
        surPlateau = detectee and hypot(bx - config.CX, by - config.CY) < AUTO_RAYON
        immobile = True
        if detectee:
            self.pos.append((bx, by))
            if len(self.pos) >= 2:
                P = np.array(self.pos)
                immobile = np.ptp(P[:, 0]) < AUTO_IMMOBILE_PX and np.ptp(P[:, 1]) < AUTO_IMMOBILE_PX
        else:
            self.pos.clear()
        if detectee and not mainVue and (immobile or self.lance) and surPlateau:
            if self.detect == 0:
                self.t0 = time.time()
            self.detect += 1
            self.absent = 0
        else:
            self.detect = 0
            if not surPlateau and not b.enMarche:
                self.absent += 1
                if self.absent == 1:
                    self.tAbs = time.time()
                if self.absent >= AUTO_REARME and time.time() - self.tAbs >= AUTO_REARME_S:
                    self.arme = True
        self.raison = ""
        if self.actif and surPlateau and not b.enMarche:
            if not b.servos.connecte:
                self.raison = "auto : Arduino non connecte"
            elif not self.arme:
                self.raison = "auto : retirer la balle pour rearmer"
            elif mainVue:
                self.raison = "auto : main pres de la balle"
            elif not (immobile or self.lance):
                self.raison = "auto : attendre balle immobile"
        dt = time.time() - self.t0
        return (self.actif and self.arme and not b.enMarche and b.servos.connecte
                and ((self.lance and self.detect >= AUTO_FRAMES_LANCE and dt >= AUTO_LANCE_S)
                     or (self.detect >= AUTO_FRAMES_MIN and dt >= AUTO_DELAI))
                and not b.bloquants)


class Boucle:
    def __init__(self, cameraSource=None):
        self.cin = Cinematique()
        # v64 : caméra choisie (reglage_camera.json) et profil de réglages associé,
        # AVANT de charger objectif / perspective / rotation / couleur
        if cameraSource is None:
            index, nom, suffixe = choixMemorise()
        else:
            index, nom, suffixe = 0, "simulation", config.lire("camera").get("profil", "")
        config.PROFIL["suffixe"] = suffixe
        self.camera = Camera(index, source=cameraSource, nom=nom)
        self.red = Redresseur()
        self.det = Detecteur()
        self.camera.regler(self.det.figer, self.det.expo, self.det.wb)
        self.axes = Axes()
        self.traj = Trajectoire()
        self.reg = Regulateur(self.cin, self.axes, self.traj)
        self.servos = Servos(self.cin)
        # v65 : accéléromètre ADXL335 sous le plateau (mesures reçues par la liaison série)
        self.accel = Accelerometre()
        self.servos.accel = self.accel
        self.nivCont = NiveauContinu(self)   # v65d : niveau corrigé pendant la régulation
        self.cascade = BoucleInclinaison(self)   # v65f : inclinaison réelle asservie à l'accéléromètre
        self.journal = JournalCSV()
        self.auto = AutoDemarrage()

        self.perspOn = True                  # case « Correction perspective »
        self.perspCalib = False              # clics du bord en cours
        self.perspPts = []
        self.calqueVisible = False
        self.voirDetection = False
        self.demandeCouleur = None           # (x, y) : calibrer la couleur à ce point

        self.enMarche = False                # régulation active
        self.bloquants = set()               # outils qui interdisent le démarrage auto
        self.enregistreurs = []              # f(t, x, y, detectee) appelés à chaque image
        self.surEtat = None                  # rappel(enMarche, raison) pour l'interface

        self.x = self.y = 0.0
        self.prevX = self.prevY = 0
        self.prevCx, self.prevCy = 0.0, 0.0
        self.dt = 1.0
        self._tDet = 0.0
        self._vuePrec = False
        self._perte = {"t": None, "aplat": False}
        self.balle = None                    # ((x, y), r) de l'image courante
        self.mainVue = False
        self.img = None
        self.mask = None
        self.imgHSV = None
        self.mesureMs = None                 # période de mesure moyenne (ms)
        self._mesures = []
        self.nImages = 0                     # images traitées (statistiques)
        self.calcMs = 0.0

    # --- régulation : marche / arrêt -----------------------------------------------
    def demarrer(self):
        if self.enMarche:
            return True, ""
        if not self.servos.connecte:
            return False, "L'Arduino n'est pas connecté"
        if self.bloquants:
            return False, "Un outil est ouvert : " + ", ".join(sorted(self.bloquants))
        self.reg.razIntegrale()
        self.cascade.relancer()
        self.enMarche = True
        self.servos.enRegul = True
        self.auto.arme = False
        self._etat("démarrage")
        return True, ""

    def arreter(self, raison="arrêt"):
        if not self.enMarche:
            self.auto.arme = False
            return
        self.enMarche = False
        self.servos.enRegul = False
        self.auto.arme = False
        self._etat(raison)

    def _etat(self, raison):
        if self.surEtat is not None:
            self.surEtat(self.enMarche, raison)

    def balleSortie(self):
        """Arrêt et plateau à plat (balle sortie du plateau)."""
        self.enMarche = False
        self.servos.enRegul = False
        self.reg.aPlat()
        if self.servos.connecte:
            try:
                self.servos.plat()
            except Exception:
                pass
        print("⚠ Balle sortie du plateau — régulateur arrêté, plateau remis à plat (0°)")
        self._etat("balle sortie")

    @property
    def perspActive(self):
        return self.perspOn and self.red.perspM is not None and not self.perspCalib

    # --- une image -------------------------------------------------------------------------
    def pas(self):
        """Traite l'image la plus récente. False si aucune image nouvelle."""
        t0 = time.perf_counter()
        if not self.camera.ok:
            frame = None
        else:
            frame = self.camera.lire()
            if frame is None:
                self.servos.lire()
                return False
        perspActive = self.perspActive
        img = self.red.imagePlateau(frame, perspActive)
        balle, mainVue, mask, imgHSV = self.det.analyser(img, perspActive, frame is not None)
        if self.demandeCouleur is not None:
            mx, my = self.demandeCouleur
            self.demandeCouleur = None
            if 0 < my < config.IMG and 0 < mx < config.IMG:
                self.det.calibrer(imgHSV, mx, my)
        self.img, self.mask, self.imgHSV = img, mask, imgHSV
        self.balle, self.mainVue = balle, mainVue
        vue = balle is not None and balle[1] > 10
        if balle is not None:
            (self.x, self.y), _r = balle
        reg, servos = self.reg, self.servos

        if self.auto.pas(self, vue, self.x, self.y, mainVue):
            print("Démarrage automatique : balle détectée")
            self.demarrer()

        revue = vue and not self._vuePrec
        self._vuePrec = vue
        now = time.time()
        if vue:
            if self._perte["t"] is not None or revue:
                # balle revue : l'ancienne position date d'avant la perte -> vitesse nulle
                self.prevX, self.prevY = int(self.x), int(self.y)
                reg.razVitesse()
            self._perte["t"] = None
            self.dt = now - self._tDet
            self._mesures.append(self.dt)
            if len(self._mesures) >= 15:
                self.mesureMs = 1000 * sum(self._mesures) / len(self._mesures)
                self._mesures.clear()
            cmd = reg.pas(int(self.x), int(self.y), self.prevX, self.prevY, self.dt, self.enMarche)
            if (cmd is not None and self.enMarche and reg.commandeImposee is None
                    and self.accel.casc["cascade"]):
                try:                         # v65f : boucle d'inclinaison (accéléromètre)
                    a, bt = self.cascade.appliquer(reg.alpha, reg.beta)
                    cmd = self.cin.angles(a, bt)
                except Exception as e:
                    print("Boucle d'inclinaison :", e)
            if cmd is not None and self.enMarche and servos.connecte:
                servos.commander(cmd)
            self._tDet = time.time()
        else:
            reg.razIntegrale()
            if self.enMarche and not servos.saut.enCours(0.35):
                if self._perte["t"] is None:
                    self._perte.update(t=now, aplat=False)
                dP = now - self._perte["t"]
                if dP >= PERTE_A_PLAT_S and not self._perte["aplat"]:
                    self._perte["aplat"] = True
                    reg.aPlat()                      # plateau à plat tout de suite
                    if servos.connecte:
                        try:
                            servos.plat()
                        except Exception:
                            pass
                if dP >= BALL_LOST_S:
                    self.balleSortie()
            else:
                self._perte["t"] = None
        try:
            self.nivCont.pas(now, vue)
        except Exception as e:
            print("Niveau continu :", e)
        for f in list(self.enregistreurs):
            try:
                f(now, float(self.x), float(self.y), vue)
            except Exception as e:
                print("Enregistreur :", e)
        if self.journal.actif:
            self.journal.echantillon(self, vue)

        c = self.traj.consigne()                     # cercle / huit
        if c is not None:
            reg.cx, reg.cy = c
        if hypot(reg.cx - self.prevCx, reg.cy - self.prevCy) > CONSIGNE_SAUT_RAZ:
            reg.razIntegrale()
        self.prevX, self.prevY = int(self.x), int(self.y)
        self.prevCx, self.prevCy = reg.cx, reg.cy
        reg.finImage()
        servos.lire()
        self.nImages += 1
        self.calcMs = 0.9 * self.calcMs + 0.1 * (time.perf_counter() - t0) * 1000
        return True

    # --- image annotée pour l'affichage (appelée ~30 fois / s seulement) --------------------
    def imageAffichee(self, frameBrute=None):
        """Image BGR annotée (ou l'image complète avec marge pendant les clics du bord)."""
        if self.perspCalib:
            return self._imageClicsBord()
        img = self.img
        if img is None:
            return None
        img = img.copy()
        reg = self.reg
        x, y = int(self.x), int(self.y)
        cv2.circle(img, (int(reg.cx), int(reg.cy)), 4, (255, 0, 0), 2)
        if self.perspActive and self.red.bord is not None:
            cv2.polylines(img, [self.red.bord.reshape(-1, 1, 2)], True, (0, 0, 200), 1)
        tol = reg.toleranceActive()
        if tol > 0:
            dans = hypot(self.x - reg.cx, self.y - reg.cy) <= tol
            cv2.circle(img, (int(reg.cx), int(reg.cy)), int(tol),
                       (0, 255, 0) if reg.gelActif else ((0, 200, 200) if dans else (255, 120, 0)),
                       2 if reg.gelActif else 1)
        if self.calqueVisible:
            c = (config.CX, config.CY)
            cv2.circle(img, c, config.PLATEAU_R_IMG, (255, 0, 0), 2)
            cv2.circle(img, c, 160, (255, 0, 0), 2)
            # bras : A en bas, B en haut à droite, C en haut à gauche
            for (dx, dy), lettre, (tx, ty) in (((0, 160), "A", (-10, 175)),
                                               ((138, -80), "B", (145, -85)),
                                               ((-138, -80), "C", (-155, -85))):
                cv2.line(img, c, (c[0] + dx, c[1] + dy), (255, 0, 0), 2)
                cv2.putText(img, lettre, (c[0] + tx, c[1] + ty), cv2.FONT_HERSHEY_SIMPLEX,
                            0.7, (0, 0, 255), 2)
        if self.voirDetection and self.mask is not None:
            sel = self.mask > 0
            img[sel] = (0.45 * img[sel] + 0.55 * np.array([0, 255, 0])).astype(np.uint8)
            cv2.putText(img, f"detection: {100 * np.mean(sel):.1f} % de l'image",
                        (10, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
        if self.balle is not None and self.balle[1] > 10:
            r = int(self.balle[1])
            cv2.putText(img, f"{x};{y}", (x - 50, y - 50), cv2.FONT_HERSHEY_SIMPLEX, 1,
                        (255, 255, 255), 2)
            cv2.circle(img, (x, y), r, (0, 255, 255), 2)
            cv2.circle(img, (x, y), 3, (0, 0, 255), -1)
            hz = 1.0 / self.dt if self.dt > 0 else 0.0
            cv2.putText(img, f"mesure: {self.dt * 1000:.0f} ms ({hz:.0f} Hz)", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        else:
            cv2.putText(img, "balle non detectee", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 0, 255), 2)
        cv2.putText(img, self.det.calibInfo or "clic DROIT sur la balle = calibrer",
                    (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        cv2.putText(img, self.det.diag, (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        if self.mainVue:
            cv2.putText(img, "main / objet detecte", (10, 445), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 165, 255), 2)
        if self.auto.raison:
            cv2.putText(img, self.auto.raison, (10, 420), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (0, 200, 255), 2)
        return img

    def _imageClicsBord(self):
        brut = self.camera.image
        base = (self.red.redresser(brut) if brut is not None
                else np.zeros((config.CAM_H, config.CAM_W, 3), dtype=np.uint8))
        M = PERSP_MARGE
        aff = cv2.copyMakeBorder(base, M, M, M, M, cv2.BORDER_CONSTANT, value=(45, 45, 45))
        cv2.rectangle(aff, (M - 1, M - 1), (M + base.shape[1], M + base.shape[0]), (110, 110, 110), 1)
        for (px, py) in self.perspPts:
            cv2.circle(aff, (int(px) + M, int(py) + M), 5, (0, 165, 255), -1)
        if len(self.perspPts) >= PERSP_MIN_POINTS:
            try:
                (ex, ey), (ew, eh), ea = cv2.fitEllipse(np.array(self.perspPts, np.float32))
                cv2.ellipse(aff, ((ex + M, ey + M), (ew, eh), ea), (0, 255, 0), 1)
            except cv2.error:
                pass
        cv2.putText(aff, f"bord du plateau : {len(self.perspPts)}/{PERSP_NB_POINTS} clics"
                    + ("  -  Entree = valider" if len(self.perspPts) >= PERSP_MIN_POINTS else ""),
                    (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)
        cv2.putText(aff, "cliquer le bord seulement la ou il est visible, bien reparti "
                    "(gauche, droite, haut, bas)", (10, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (200, 200, 200), 1)
        return aff

    def fermer(self):
        if self.journal.actif:
            self.journal.arreter()
        self.servos.arreter()
        self.servos.liaison.fermer()
        self.camera.liberer()
