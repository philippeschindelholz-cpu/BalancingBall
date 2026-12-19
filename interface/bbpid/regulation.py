# -*- coding: utf-8 -*-
"""Régulation : PID sur la position de la balle -> inclinaison (alpha, beta) du plateau.

Repris d'interface.py v53 sans changement de comportement :
  - terme D sur la vitesse filtrée (constante de temps DERIV_TAU), en trajectoire sur
    la vitesse RELATIVE balle - consigne (v47) ;
  - intégrale pondérée par dt (référence 30 im/s, v50), bornée (INTEG_MAX) ;
  - zone morte autour de la cible (mm) et GEL (balle lente dans la zone, v37-v41) ;
  - compensation du collage (frottement sec, v28) ;
  - anticipation centripète en cercle / huit (v48) ;
  - orientation des axes : direction image = S·beta + phi0 (reglage_axes.json) ;
  - surveillance de l'orientation des axes pendant la régulation.
"""
import time
from collections import deque
from math import asin, atan2, cos, degrees, hypot, radians, sin, sqrt

import numpy as np

from . import config

DERIV_TAU = 0.05           # s : filtre de la vitesse (terme D)
INTEG_MAX = 0.035          # part I de l'inclinaison bornée (sin alpha), ≈ 2°
OMEGA = 0.2                # lissage de alpha / beta d'une image à l'autre
CONSIGNE_SAUT_RAZ = 33     # px : saut de consigne qui remet l'intégrale à zéro
GEL_V_MAX = 15.0 * config.PX_PAR_MM     # px/s

COMP_T_IMMO = 0.25         # compensation du collage
COMP_IMMO_PX = 3.0
COMP_BRUIT_PX = 10.0
COMP_ERR_MIN = 8.0
COMP_DEBUT = 0.5
COMP_RAMPE = 2.0
COMP_MAX = 3.0
COMP_TAU_RETOMBE = 0.15

TRAJ_PERIODE_DEFAUT = 12.0  # s pour un tour de cercle (le huit prend 2x plus)
TRAJ_RAYON_MM_DEFAUT = 40.0
TRAJ_RAYON_HUIT = 65        # px
TRAJ_RAMPE = 3.0            # s : démarrage progressif
TRAJ_V_RAYON = 30.0         # mm/s : changement de rayon en marche
FF_AVANCE = 0.15            # s

SURV_FENETRE = 0.45        # surveillance de l'orientation des axes
SURV_RETARD = 0.12
SURV_ALPHA_MIN = 2.0
SURV_ACC_MIN = 100.0
SURV_ECART = 60.0
SURV_PREUVES = 4
SURV_PAUSE = 15.0

GAINS_DEFAUT = (5.51, 0.057, 3.4)


# ======================================================================================
class Axes:
    """Direction image du roulement = S·beta + phi0."""

    def __init__(self):
        v = config.lire("axes")
        self.S = int(v.get("S", 1))
        self.phi0 = float(v.get("phi0", 180.0))
        if v:
            print(f"Axes chargés : S={self.S:+d}, phi0={self.phi0:.0f}°")
        else:
            print("Axes : réglage d'origine (S=+1, phi0=180°) — non calibrés")

    def sauver(self):
        config.ecrire("axes", {"S": self.S, "phi0": round(self.phi0, 1)})

    def regler(self, S=None, phi0=None):
        if S is not None:
            self.S = int(S)
        if phi0 is not None:
            self.phi0 = round(float(phi0) % 360.0, 1)
        self.sauver()

    def suivreRotation(self, delta):
        """L'image a tourné de delta (°, sens trigo) : la poussée image tourne de -delta."""
        self.regler(phi0=self.phi0 - delta)

    def directionImage(self, beta):
        return self.S * beta + self.phi0


# ======================================================================================
class Trajectoire:
    """Cercle / huit pilotés par le temps, démarrage progressif, anticipation."""

    def __init__(self):
        d = config.lire("trajectoire")
        self.reglages = dict(d)
        self.rayonMM = float(d.get("rayon_cercle_mm", TRAJ_RAYON_MM_DEFAUT))
        self.reglages.setdefault("rayon_cercle_mm", self.rayonMM)
        self.ffForce = float(d.get("anticipation_pct", 85.0))
        self.ffActif = True
        self.periode = TRAJ_PERIODE_DEFAUT
        self.mode = None             # None, "cercle", "huit"
        self.t0 = 0.0
        self._e = {"phase": 0.0, "t": None, "t0": None, "rEff": None}
        self._ff = {"liste": None, "phase": 0.0, "duree": 1.0, "echelle": 1.0}
        self.huit = []
        r = TRAJ_RAYON_HUIT
        for a in range(270, 270 + 360):
            self.huit.append([r * cos(radians(a)) + config.CX, r * sin(radians(a)) + config.CY + r])
        for a in range(360, 0, -1):
            a += 90
            self.huit.append([r * cos(radians(a)) + config.CX, r * sin(radians(a)) + config.CY - r])
        self.cercle = []
        self._rayonPx = 0.0
        self.reglerRayon(self.rayonMM, sauver=False)

    def sauver(self):
        config.ecrire("trajectoire", self.reglages)

    def reglerRayon(self, mm, sauver=True):
        self.rayonMM = float(mm)
        r = self.rayonMM * config.PX_PAR_MM
        self._rayonPx = r
        self.cercle = [[r * cos(radians(a - 90)) + config.CX, r * sin(radians(a - 90)) + config.CY]
                       for a in range(360)]
        if sauver:
            self.reglages["rayon_cercle_mm"] = self.rayonMM
            self.sauver()

    def reglerForce(self, pct):
        self.ffForce = float(pct)
        self.reglages["anticipation_pct"] = self.ffForce
        self.sauver()

    def demarrer(self, mode):
        self.mode = mode
        self.t0 = time.time()

    def arreter(self):
        self.mode = None
        self._e["t0"] = None

    @property
    def active(self):
        return self.mode is not None

    def consigne(self):
        """Consigne (x, y) de l'instant, ou None hors trajectoire."""
        if self.mode is None:
            self._e["t0"] = None
            return None
        now = time.time()
        E = self._e
        if E["t0"] != self.t0 or E["t"] is None:
            E.update(phase=0.0, t=now, t0=self.t0, rEff=None)
        dt = min(max(now - E["t"], 0.0), 0.2)
        E["t"] = now
        k = min(1.0, (now - self.t0) / TRAJ_RAMPE)
        if self.mode == "cercle":
            L, duree = self.cercle, self.periode
            rCible = self._rayonPx
            if E["rEff"] is None:
                E["rEff"] = rCible
            pas = TRAJ_V_RAYON / config.MM_PAR_PX * dt
            E["rEff"] += max(-pas, min(pas, rCible - E["rEff"]))
            fr = E["rEff"] / rCible if rCible > 0 else 1.0
        else:
            L, duree, fr = self.huit, 2 * self.periode, 1.0
        E["phase"] = (E["phase"] + k * dt / duree) % 1.0
        i = int(E["phase"] * len(L)) % len(L)
        px, py = L[i]
        self._ff.update(liste=L, phase=E["phase"], duree=duree, echelle=fr * k ** 3)
        return (config.CX + k * fr * (px - config.CX), config.CY + k * fr * (py - config.CY))

    def anticipation(self):
        """(Ix, Iy) à ajouter au PID (unité : sin(alpha) x 10000)."""
        if self.mode is None or not self.ffActif:
            return 0.0, 0.0
        L, T = self._ff["liste"], self._ff["duree"]
        if not L or T <= 0:
            return 0.0, 0.0
        n = len(L)
        dtp = T / n
        j = (self._ff["phase"] + FF_AVANCE / T) * n
        k = 3
        i0 = int(round(j))
        p0, pm, pp = L[i0 % n], L[(i0 - k) % n], L[(i0 + k) % n]
        ax = (pp[0] - 2 * p0[0] + pm[0]) / (k * dtp) ** 2 * config.MM_PAR_PX / 1000
        ay = (pp[1] - 2 * p0[1] + pm[1]) / (k * dtp) ** 2 * config.MM_PAR_PX / 1000
        f = self.ffForce / 100.0 * self._ff.get("echelle", 1.0)
        return 10000 * f * 1.4 * ax / 9.81, -10000 * f * 1.4 * ay / 9.81


# ======================================================================================
class Regulateur:
    def __init__(self, cinematique, axes, trajectoire):
        self.cin = cinematique
        self.axes = axes
        self.traj = trajectoire
        g = config.lire("gains")
        self.kp, self.ki, self.kd = (float(g.get("P", GAINS_DEFAUT[0])), float(g.get("I", GAINS_DEFAUT[1])),
                                     float(g.get("D", GAINS_DEFAUT[2])))
        if g:
            print(f"Gains chargés : P={self.kp} I={self.ki} D={self.kd}")
        c = config.lire("cible")
        if "tolerance_mm" in c:
            self.tolerance = float(c["tolerance_mm"]) * config.PX_PAR_MM
        else:
            self.tolerance = float(c.get("tolerance_px", 15.0))
        self.gel = bool(c.get("gel", True))
        self.collageActif = True
        self.cx, self.cy = float(config.CX), float(config.CY)    # consigne
        self.reinitEtat()
        self.histIncl = deque(maxlen=320)        # inclinaison commandée, ~2,7 s
        self.force = None                        # inclinaison imposée (complexe, °) — cartographie
        self.commandeImposee = None              # fonction -> triplet ou None (calibration du jeu)
        self.figerIntegrale = False
        self.surv = SurveillanceAxes(self)

    # --- réglages -------------------------------------------------------------------
    def sauverGains(self):
        config.ecrire("gains", {"P": round(self.kp, 3), "I": round(self.ki, 4), "D": round(self.kd, 3)})

    def sauverCible(self):
        config.ecrire("cible", {"tolerance_mm": round(self.tolerance / config.PX_PAR_MM, 2), "gel": self.gel})

    def reinitEtat(self):
        self.sx = self.sy = 0.0                  # intégrales
        self.vx = self.vy = 0.0                  # vitesse filtrée
        self.alpha = self.beta = 0.0
        self.prevAlpha = self.prevBeta = 0.0
        self._vc = {"x": None, "y": None, "vx": 0.0, "vy": 0.0}
        self.gelActif = False
        self._comp = {"pts": deque(maxlen=240), "boost": 0.0, "t": 0.0}
        self.compActuelle = 0.0

    def razIntegrale(self):
        self.sx = self.sy = 0.0

    def razVitesse(self):
        self.vx = self.vy = 0.0

    def toleranceActive(self):
        return 0.0 if self.traj.active else max(0.0, self.tolerance)

    def _erreurTolerante(self, ex, ey):
        tol = self.toleranceActive()
        e = hypot(ex, ey)
        if tol <= 0 or e <= 0:
            return ex, ey
        if e <= tol:
            return 0.0, 0.0
        f = (e - tol) / e
        return ex * f, ey * f

    def _collage(self, bx, by):
        """(amplitude °, angle image °) de la poussée anti-collage."""
        cx, cy = self.cx, self.cy
        C = self._comp
        now = time.time()
        dt = min(max(now - C["t"], 0.0), 0.2) if C["t"] else 0.0
        C["t"] = now
        pts = C["pts"]
        pts.append((now, bx, by))
        if not self.collageActif or self.traj.active:
            C["boost"] = self.compActuelle = 0.0
            return 0.0, 0.0
        err = hypot(cx - bx, cy - by) - self.toleranceActive()
        recents = [p for p in pts if p[0] >= now - COMP_T_IMMO]
        collee = False
        if len(recents) >= 4 and pts[0][0] <= now - COMP_T_IMMO and err > COMP_ERR_MIN:
            h = len(recents) // 2
            m1x = sum(p[1] for p in recents[:h]) / h
            m1y = sum(p[2] for p in recents[:h]) / h
            m2x = sum(p[1] for p in recents[h:]) / (len(recents) - h)
            m2y = sum(p[2] for p in recents[h:]) / (len(recents) - h)
            collee = (hypot(m2x - m1x, m2y - m1y) <= COMP_IMMO_PX
                      and max(hypot(p[1] - bx, p[2] - by) for p in recents) <= COMP_BRUIT_PX)
        b = C["boost"]
        if collee:
            b = max(b, COMP_DEBUT) + COMP_RAMPE * dt
        else:
            b *= np.exp(-dt / COMP_TAU_RETOMBE) if dt > 0 else 1.0
            if b < 0.05:
                b = 0.0
        b = min(b, COMP_MAX)
        C["boost"] = self.compActuelle = b
        return b, degrees(atan2(cy - by, cx - bx))

    # --- un pas de régulation -----------------------------------------------------------
    def pas(self, bx, by, pbx, pby, dt, enMarche):
        """Calcule alpha / beta pour la balle en (bx, by) (précédente (pbx, pby)).
        Renvoie le triplet servo à envoyer, ou None (régulation arrêtée)."""
        cx, cy = self.cx, self.cy
        Kp, Ki, Kd = self.kp, self.ki, self.kd
        dt = min(max(dt, 0.004), 0.2)
        kf = float(np.exp(-dt / DERIV_TAU)) if DERIV_TAU > 0 else 0.0
        self.vx = kf * self.vx + (1 - kf) * (pbx - bx) / dt
        self.vy = kf * self.vy + (1 - kf) * (by - pby) / dt
        pc = self._vc
        if self.traj.active and pc["x"] is not None and hypot(cx - pc["x"], cy - pc["y"]) < CONSIGNE_SAUT_RAZ:
            rvx, rvy = (cx - pc["x"]) / dt, (cy - pc["y"]) / dt
        else:
            rvx = rvy = 0.0
        pc["vx"] = kf * pc["vx"] + (1 - kf) * rvx
        pc["vy"] = kf * pc["vy"] + (1 - kf) * rvy
        pc["x"], pc["y"] = cx, cy
        dEx = self.vx + pc["vx"]
        dEy = self.vy - pc["vy"]

        exT, eyT = self._erreurTolerante(cx - bx, by - cy)
        tolG = self.toleranceActive()
        dist = hypot(cx - bx, by - cy)
        vit = hypot(self.vx, self.vy)
        if self.gel and tolG > 0:
            if self.gelActif:
                if dist > tolG * 1.15 or vit > 1.5 * GEL_V_MAX:
                    self.gelActif = False
            elif dist <= tolG and vit < GEL_V_MAX:
                self.gelActif = True
        else:
            self.gelActif = False
        kdEff = 0.0 if self.gelActif else Kd
        ffX, ffY = self.traj.anticipation()
        Ix = round((Kp * exT + Ki * self.sx + kdEff * dEx + ffX) / 10000, 4)
        Iy = round((Kp * eyT + Ki * self.sy + kdEff * dEy + ffY) / 10000, 4)

        S, phi0, aMax = self.axes.S, self.axes.phi0, self.cin.alphaMax
        mag = sqrt(Ix ** 2 + Iy ** 2)
        if mag == 0:
            alpha = beta = 0.0
        else:
            psi = degrees(atan2(-Iy, Ix))                  # direction image de la poussée
            beta = (S * (psi - phi0)) % 360
            alpha = aMax if mag >= 1 else degrees(asin(mag))
        b, d = self._collage(bx, by)
        if b > 0:
            v = alpha * np.exp(1j * radians(S * beta + phi0)) + b * np.exp(1j * radians(d))
            alpha = float(abs(v))
            beta = (S * (degrees(np.angle(v)) - phi0)) % 360
        alpha = min(alpha, aMax)
        alpha = self.prevAlpha * OMEGA + (1 - OMEGA) * alpha
        pb, br = radians(self.prevBeta), radians(beta)            # lissage circulaire
        beta = degrees(atan2(sin(pb) * OMEGA + (1 - OMEGA) * sin(br),
                             cos(pb) * OMEGA + (1 - OMEGA) * cos(br))) % 360
        if self.force is not None:                                 # inclinaison imposée
            alpha = min(float(abs(self.force)), aMax)
            beta = (S * (degrees(np.angle(self.force)) - phi0)) % 360 if abs(self.force) > 0 else 0.0
        if self.cin.interpolation:
            alpha, beta = round(float(alpha), 3), round(float(beta) % 360, 3)
        else:
            alpha = round(round(alpha / 0.2) * 0.2, 1)
            beta = round(round(beta / 0.2) * 0.2, 1)
        self.alpha, self.beta = alpha, beta

        cmd = None
        if enMarche:
            self.histIncl.append(alpha * np.exp(1j * np.radians(S * beta + phi0)))
            try:
                self.surv.ajouter(bx, by)
            except Exception as e:
                print("Surveillance axes :", e)
            try:
                cmd = self.cin.angles(alpha, beta)
            except KeyError:
                cmd = None
            if self.commandeImposee is not None:
                imp = self.commandeImposee()
                if imp is not None:
                    cmd = imp
            if self.force is None and not self.figerIntegrale:
                fI = dt * 30.0
                self.sx += exT * fI
                self.sy += eyT * fI
                if Ki > 0:
                    lim = INTEG_MAX * 10000 / Ki
                    self.sx = min(max(self.sx, -lim), lim)
                    self.sy = min(max(self.sy, -lim), lim)
        return cmd

    def finImage(self):
        self.prevAlpha, self.prevBeta = self.alpha, self.beta

    def aPlat(self):
        self.alpha = self.beta = 0.0


# ======================================================================================
class SurveillanceAxes:
    """Compare l'accélération réelle de la balle à la direction commandée ; si elle
    part systématiquement à plus de SURV_ECART° à côté -> alerte (rappel)."""

    def __init__(self, reg):
        self.reg = reg
        self.pts = deque(maxlen=600)
        self.fen = deque(maxlen=40)
        self.tDern = 0.0
        self.silence = 0.0
        self.alerteOuverte = False
        self.suspendue = False                   # calibrations en cours
        self.surAlerte = None                    # rappel(ecart, n)

    def ajouter(self, bx, by):
        r = self.reg
        now = time.time()
        self.pts.append((now, float(bx), float(by), float(r.alpha),
                         float(r.axes.directionImage(r.beta))))
        if now - self.tDern < 0.15 or self.suspendue:
            return
        self.tDern = now
        w = [p for p in self.pts if p[0] >= now - SURV_FENETRE]
        c = [p for p in self.pts if now - SURV_FENETRE - SURV_RETARD <= p[0] <= now - SURV_RETARD]
        if len(w) < 8 or len(c) < 4:
            return
        poids = sum(p[3] for p in c)
        if poids / len(c) < SURV_ALPHA_MIN:
            return
        vc = sum(p[3] * np.exp(1j * np.radians(p[4])) for p in c)
        if abs(vc) / poids < 0.8:
            return
        T = np.array([p[0] for p in w]) - now
        acc = complex(2 * np.polyfit(T, [p[1] for p in w], 2)[0],
                      2 * np.polyfit(T, [p[2] for p in w], 2)[0])
        if abs(acc) < SURV_ACC_MIN:
            return
        ecart = (np.degrees(np.angle(acc) - np.angle(vc)) + 180) % 360 - 180
        self.fen.append((now, ecart, abs(acc)))
        f = [q for q in self.fen if q[0] >= now - 3.0]
        if len(f) < SURV_PREUVES or now < self.silence or self.alerteOuverte:
            return
        z = sum(q[2] * np.exp(1j * np.radians(q[1])) for q in f) / sum(q[2] for q in f)
        moy, R = float(np.degrees(np.angle(z))), float(abs(z))
        if R > 0.7 and abs(moy) > SURV_ECART and self.surAlerte is not None:
            self.alerteOuverte = True
            self.surAlerte(moy, len(f))

    def fermerAlerte(self, silence=True):
        if silence:
            self.silence = time.time() + SURV_PAUSE
        self.alerteOuverte = False

    def vider(self):
        self.fen.clear()
        self.pts.clear()
