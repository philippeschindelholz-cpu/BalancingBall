# -*- coding: utf-8 -*-
"""Calibration des axes caméra <-> plateau (repris de v53).

Pour 4 directions d'inclinaison beta (0, 90, 180, 270°) :
  1. attendre la balle posée, immobile, près du centre (replacée à la main) ;
  2. incliner DOUCEMENT le plateau (rampe jusqu'à CAL_ALPHA) ;
  3. mesurer la direction dans laquelle la balle part, remettre à plat.
Modèle : direction image = S·beta + phi0 (S = ±1 = miroir).

v65-niv : avant chaque essai, le plateau est remis VRAIMENT à niveau avec
l'accéléromètre (s'il est actif, zéro fait et orienté) et pas seulement « à plat »
d'après les offsets : la balle reste où on la pose. Les essais inclinent le plateau
à partir de cette position de niveau. Les offsets ne sont pas modifiés.

Générateur sans Tk : chaque `yield` rend le délai (ms) avant l'étape suivante ;
l'interface l'exécute avec after(). Résultat dans self.resultat."""
import time
from math import atan2, degrees

import numpy as np
from math import radians

from . import config

CAL_ALPHA = 3.0              # inclinaison finale (°)
CAL_RAMPE_PAS = 0.4          # ° par pas de rampe
CAL_DIST = 50                # px parcourus pour valider une mesure
CAL_TMAX = 2.0               # s max d'inclinaison
BETAS = (0.0, 90.0, 180.0, 270.0)
NIV_OK = 0.15                # ° : niveau suffisant (accéléromètre)
NIV_PAS = 4                  # corrections au plus
NOM = "calibration des axes"


class CalibAxes:
    def __init__(self, boucle, statut=print):
        self.b = boucle
        self.statut = statut
        self.rec = []
        self.mesures, self.lignes = [], []
        self.resultat = None          # dict(S, phi0, ecart, texte) ou dict(erreur=texte)
        self.stop = False
        self.base = 0j                # inclinaison commandée qui met le plateau à niveau
        self.infoNiv = ""

    def _enregistrer(self, t, x, y, vue):
        if vue:
            self.rec.append((t, x, y))

    def _recent(self, dt):
        tn = time.time()
        return [p for p in self.rec if tn - p[0] <= dt]

    def _incliner(self, a, beta):
        """Inclinaison a vers beta, à partir de la position de niveau (self.base)."""
        v = self.base + a * np.exp(1j * radians(beta))
        cin = self.b.cin
        self.b.servos.commander(cin.angles(min(abs(v), cin.alphaMax), degrees(np.angle(v)) % 360))

    def _aNiveau(self):
        if abs(self.base) < 1e-6:
            self.b.servos.plat()
        else:
            self._incliner(0.0, 0.0)

    def _niveauAccel(self):
        """Remet le plateau à niveau avec l'accéléromètre (générateur)."""
        acc = getattr(self.b, "accel", None)
        if acc is None or not (acc.actif and acc.present) or acc.ref is None or not acc.oriente:
            self.b.servos.plat()
            self.infoNiv = "plateau à plat d'après les offsets (accéléromètre non disponible)"
            yield 600
            return
        for k in range(NIV_PAS + 1):
            self._aNiveau()
            yield 700
            m = acc.moyenne(0.4)
            if m is None:
                break
            a, bt = acc.inclinaison(m)
            if a < NIV_OK or k == NIV_PAS:
                self.infoNiv = f"plateau à niveau ({a:.2f}° à l'accéléromètre)"
                return
            v = self.base - 0.9 * a * np.exp(1j * radians(bt))
            if abs(v) > 6.0:                       # garde-fou : écart anormal
                self.infoNiv = (f"mise à niveau abandonnée ({a:.1f}° : zéro / orientation de "
                                "l'accéléromètre à refaire ?)")
                self.base = 0j
                self.b.servos.plat()
                return
            self.base = v

    def generateur(self):
        b = self.b
        b.bloquants.add(NOM)
        b.reg.surv.suspendue = True
        b.enregistreurs.append(self._enregistrer)
        try:
            for i, beta in enumerate(BETAS):
                self.statut(f"{i + 1}/4 : remise à niveau du plateau…")
                yield from self._niveauAccel()
                if self.stop:
                    return
                t0 = time.time()
                while True:                                   # balle immobile au centre
                    if self.stop:
                        return
                    if time.time() - t0 > 60:
                        self.lignes.append(f"beta {beta:.0f}° : abandon (balle jamais immobile au centre)")
                        P = None
                        break
                    r = self._recent(0.6)
                    if len(r) >= 8:
                        P = np.array([[p[1], p[2]] for p in r])
                        if (np.ptp(P[:, 0]) < 6 and np.ptp(P[:, 1]) < 6
                                and np.hypot(P[-1, 0] - config.CX, P[-1, 1] - config.CY) < 70):
                            break
                    self.statut(f"{i + 1}/4 : poser la balle au centre, immobile · {self.infoNiv}")
                    yield 100
                if P is None:
                    continue
                self.statut(f"mesure {i + 1}/4 (beta {beta:.0f}°)…")
                p0 = P[-1].copy()
                a, tR = 0.0, time.time()
                while a < CAL_ALPHA:                          # rampe douce
                    a = round(min(a + CAL_RAMPE_PAS, CAL_ALPHA), 1)
                    self._incliner(a, beta)
                    yield 40
                while True:                                   # suivre la balle
                    if self.stop:
                        return
                    r = self._recent(0.2)
                    d = np.array([r[-1][1], r[-1][2]]) - p0 if r else None
                    if (d is not None and np.linalg.norm(d) >= CAL_DIST) or time.time() - tR > CAL_TMAX:
                        break
                    yield 30
                self._aNiveau()
                if d is not None and np.linalg.norm(d) >= 15:
                    phi = degrees(atan2(d[1], d[0])) % 360
                    self.mesures.append((beta, phi))
                    self.lignes.append(f"beta {beta:5.0f}° -> balle part vers {phi:5.0f}° image "
                                       f"({np.linalg.norm(d):.0f} px)")
                else:
                    self.lignes.append(f"beta {beta:5.0f}° -> balle n'a pas roulé "
                                       "(frottement ? augmenter CAL_ALPHA)")
                yield 800
            self._ajuster()
        finally:
            b.servos.plat()
            if self._enregistrer in b.enregistreurs:
                b.enregistreurs.remove(self._enregistrer)
            b.bloquants.discard(NOM)
            b.reg.surv.suspendue = False

    def _ajuster(self):
        if len(self.mesures) < 3:
            self.resultat = dict(erreur="Pas assez de mesures valides :\n" + "\n".join(self.lignes))
            return
        best = None
        for S in (1, -1):
            off = np.radians([(phi - S * bt) for (bt, phi) in self.mesures])
            phi0 = degrees(atan2(np.sin(off).mean(), np.cos(off).mean())) % 360
            ecarts = [abs(((phi - (S * bt + phi0)) + 180) % 360 - 180) for (bt, phi) in self.mesures]
            if best is None or max(ecarts) < best[2]:
                best = (S, phi0, max(ecarts))
        S, phi0, ecart = best
        ax = self.b.axes
        rot = self.b.red.rotation
        txt = ("\n".join(self.lignes)
               + f"\n\nRésultat : direction image = {S:+d} × beta + {phi0:.0f}°"
               + f"\n(réglage actuel : {ax.S:+d} × beta + {ax.phi0:.0f}°"
               + (f", rotation image {rot:+.1f}° déjà incluse" if rot else "") + ")"
               + f"\nécart max entre mesures et modèle : {ecart:.0f}°")
        print(txt)
        self.resultat = dict(S=S, phi0=phi0, ecart=ecart, texte=txt)
