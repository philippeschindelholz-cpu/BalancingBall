# -*- coding: utf-8 -*-
"""Accéléromètre ADXL335 sous le plateau (v65, firmware arduino3servoTest_v3).

Le firmware envoie "a <x> <y> <z>" (pas ADC moyennés sur 10 ms, AREF 3,3 V) après
la commande "a 1". Ici :

  g      = (brut - zero) / sens         en g, par axe (étalonnage 6 faces)
  u      = g / |g|                      direction de la pesanteur (repère module)
  ref    = u quand le plateau est À NIVEAU (« Zéro ici »)
  alpha  = angle(u, ref)                inclinaison réelle du plateau, °
  dirMod = direction de (u - ref) dans le plan XY du module

L'orientation du module sous le plateau n'a pas besoin d'être soignée :
« Orienter » incline le plateau de 4° dans 4 directions (cinématique data.txt) et
relève la direction mesurée -> beta = main × dirMod + orient, dans le MÊME repère
que cin.angles(alpha, beta). La mise à niveau par accéléromètre en découle
directement : offsets += cin.angles(alpha, beta + 180) - cin.plat, quelques pas.

Ordres de grandeur : 1 pas ADC ≈ 0,56° près de l'horizontale (AREF 3,3 V) ;
moyenne sur 0,5 s (50 envois de 10 mesures) -> ≈ 0,05–0,1°.
"""
import time
from collections import deque
from math import acos, atan2, degrees, radians, sqrt

import numpy as np

from . import config

FICHIER = "accel"
SENS_NOMINAL = 102.3            # pas ADC par g (330 mV/g, référence 3,3 V, 10 bits)
ZERO_NOMINAL = 511.5
NIV_OK = 0.15                   # ° : à niveau
NIV_MAX_PAS = 8
NIV_GAIN = 0.85
BASE_VERSION = 2                # v65g : repère du plan horizontal stable (voir base())
ORIENT_ALPHA = 4.0              # ° : inclinaison des essais d'orientation
ATTENTE_MS = 1000               # stabilisation du plateau après un mouvement
MESURE_S = 0.5                  # moyenne des mesures

# --- v65d : l'accéléromètre dans la régulation ---------------------------------------------
# 1. niveau en continu (régulation en marche)
NC_FENETRE = 4.0                # s : moyenne de l'inclinaison mesurée et commandée
NC_SEUIL = 0.15                 # ° : en dessous, rien n'est corrigé
NC_GAIN = 0.4                   # part de l'écart corrigée à chaque pas
NC_PAS_MAX = 0.3                # ° d'inclinaison du plateau au plus par correction
NC_ECART_MAX = 3.0              # ° : au-delà, écart jugé anormal -> aucune correction
# 2. mesure du jeu des servos
JA_AMP = 3.0                    # ° servo : aller-retour autour de la position à plat
JA_PAS = 0.5                    # ° servo entre deux mesures
JA_ATTENTE_MS = 300             # stabilisation après chaque pas
JA_MESURE_S = 0.3
JA_B_MAX = 5.0                  # ° : jeu maximal recherché
JA_GAIN_MIN = 0.05              # ° plateau par ° servo : en dessous, le plateau n'a pas suivi
# 3. chocs (atterrissage de la balle)
CHOC_MIN_V4 = 3.0               # pas ADC / ms : plancher du seuil (firmware v4, 1 kHz)
CHOC_MIN_V3 = 1.5               # pas ADC : plancher du seuil (firmware v3, moyennes 10 ms)
CHOC_USB_S = 0.002              # s : retard moyen de la liaison USB
# 4. v65f : boucle d'inclinaison (cascade caméra -> accéléromètre)
BI_FILTRE = 0.04                # s : moyenne des mesures (4 envois à 100 Hz)
BI_G_TOL = 0.10                 # |g| mesuré hors 1 ± 0,10 g : plateau en mouvement, pas de correction
BI_DEFAUT = {"cascade": False, "casc_tau": 0.6, "casc_retard": 80.0, "casc_max": 3.0}


class Accelerometre:
    def __init__(self):
        d = config.lire(FICHIER)
        self.actif = bool(d.get("actif", True))
        self.zero = np.array(d.get("zero", [ZERO_NOMINAL] * 3), float)
        self.sens = np.array(d.get("sens", [SENS_NOMINAL] * 3), float)
        self.etalonne = bool(d.get("etalonne", False))
        r = d.get("ref")
        self.ref = np.array(r, float) if r else None
        self.orient = float(d.get("orient", 0.0))
        self.main = int(d.get("main", 1))
        self.oriente = bool(d.get("oriente", False))
        if d.get("base", 1) != BASE_VERSION:   # repère changé : l'ancienne orientation ne vaut plus
            self.oriente = False
        self.periodeMs = int(d.get("periode_ms", 10))
        self.nivContinu = bool(d.get("niv_continu", False))    # v65d
        self.casc = {k: type(v)(d.get(k, v)) for k, v in BI_DEFAUT.items()}   # v65f
        if self.casc["cascade"]:               # v66 : une seule correction pendant la régulation
            self.nivContinu = False
        self.chocs = ChocsAccel(self)                          # v65d : atterrissages de la balle
        self.v4 = False                        # firmware v4 : pic à 1 kHz dans chaque envoi
        self._zPrec = None
        self.hist = deque(maxlen=400)          # (t, brut x, y, z) : 4 s à 100 Hz
        self.tDer = 0.0
        self.n = 0
        self.firmware = None                   # None : inconnu, True : v3, False : sans ADXL
        self.alpha = float("nan")              # inclinaison mesurée (moyenne 0,25 s)
        self.beta = float("nan")
        self.brut = np.full(3, np.nan)

    # --- persistance -------------------------------------------------------------------
    def sauver(self):
        config.ecrire(FICHIER, {
            "actif": self.actif, "zero": [round(float(v), 2) for v in self.zero],
            "sens": [round(float(v), 2) for v in self.sens], "etalonne": self.etalonne,
            "ref": None if self.ref is None else [round(float(v), 5) for v in self.ref],
            "orient": round(self.orient, 2), "main": self.main, "oriente": self.oriente,
            "base": BASE_VERSION,
            "periode_ms": self.periodeMs, "niv_continu": self.nivContinu, **self.casc})

    # --- réception -----------------------------------------------------------------------
    def recevoir(self, ligne):
        """Ligne "a x y z" du firmware. True si c'était une mesure."""
        try:
            w = [float(q) for q in ligne[2:].split()[:6]]
        except ValueError:
            return True
        if len(w) < 3:
            return True
        v = w[:3]
        # v65d : chocs. Firmware v4 : "a x y z pic idx n" (pic = plus grande variation
        # entre deux mesures à 1 ms, idx = rang de cette mesure parmi les n de l'envoi).
        # Firmware v3 : variation de Z entre deux moyennes de 10 ms (grossier).
        tm = time.monotonic()
        if len(w) >= 6 and w[5] >= 1:
            self.v4 = True
            self.chocs.mesure(tm - max(0.0, w[5] - w[4]) * 1e-3 - CHOC_USB_S, w[3], CHOC_MIN_V4)
        elif not self.v4:
            if self._zPrec is not None:
                self.chocs.mesure(tm - self.periodeMs * 5e-4 - CHOC_USB_S,
                                  max(abs(a - b) for a, b in zip(v, self._zPrec)), CHOC_MIN_V3)
            self._zPrec = v
        now = time.time()
        self.hist.append((now, v[0], v[1], v[2]))
        self.tDer = now
        self.n += 1
        self.firmware = True
        if self.n % 2 == 0:                    # affichage : 50 Hz suffit
            m = self.moyenne(0.25)
            if m is not None:
                self.brut = m
                self.alpha, self.beta = self.inclinaison(m)
        return True

    @property
    def present(self):
        return time.time() - self.tDer < 0.5

    def moyenne(self, duree):
        """Moyenne des mesures brutes (pas ADC) des `duree` dernières secondes."""
        if not self.hist:
            return None
        t0 = self.hist[-1][0] - duree
        v = [h[1:] for h in self.hist if h[0] >= t0]
        return np.array(v, float).mean(axis=0) if v else None

    # --- calculs ---------------------------------------------------------------------------
    def vecteur(self, brut):
        g = (np.asarray(brut, float) - self.zero) / self.sens
        n = float(np.linalg.norm(g))
        return g / n if n > 1e-6 else np.array([0.0, 0.0, 1.0])

    def reference(self):
        if self.ref is not None:
            return self.ref
        u = self.vecteur(self.brut) if np.all(np.isfinite(self.brut)) else np.array([0, 0, 1.0])
        return np.array([0.0, 0.0, 1.0 if u[2] >= 0 else -1.0])   # module à plat (Z en haut ou en bas)

    def inclinaisonModule(self, brut):
        """(alpha °, direction ° dans le plan horizontal) par rapport à la référence."""
        u, r = self.vecteur(brut), self.reference()
        alpha = degrees(acos(max(-1.0, min(1.0, float(u @ r)))))
        d = u - r
        ex, ey = base(r)
        return alpha, degrees(atan2(float(d @ ey), float(d @ ex)))

    def inclinaison(self, brut):
        """(alpha, beta) : beta dans le repère de la cinématique si orienté, sinon
        direction dans le repère du module."""
        a, dm = self.inclinaisonModule(brut)
        if self.oriente:
            return a, (self.main * dm + self.orient) % 360.0
        return a, dm % 360.0

    def texte(self):
        if not self.actif:
            return "accéléromètre désactivé"
        if self.firmware is False:
            return "firmware sans accéléromètre (téléverser arduino3servoTest_v3)"
        if not self.present:
            return "accéléromètre : pas de mesure"
        return (f"plateau {self.alpha:4.2f}° vers {self.beta:5.1f}°"
                + ("" if self.oriente else " (repère module : « Orienter »)")
                + ("" if self.ref is not None else " · zéro théorique"))

    # --- réglages --------------------------------------------------------------------------
    def zeroIci(self):
        m = self.moyenne(1.0)
        if m is None:
            return False
        self.ref = self.vecteur(m)
        self.sauver()
        return True


# ======================================================================================
def etalonnage6Faces(mesures):
    """mesures : liste de vecteurs bruts (pas ADC), chaque axe vers le haut puis vers le
    bas au moins une fois. -> (zero, sens) ou lève ValueError."""
    M = np.array(mesures, float)
    mx, mn = M.max(axis=0), M.min(axis=0)
    ecart = mx - mn
    for k, e in zip("XYZ", ecart):
        if e < 150:
            raise ValueError(f"axe {k} : pas de position « +1 g » et « -1 g » nette "
                             f"(écart {e:.0f} pas, ~205 attendus)")
    return (mx + mn) / 2, ecart / 2


def base(r):
    """v65g : base (ex, ey) du plan perpendiculaire à la verticale r.
    Avant, ex était l'axe X du module projeté ; or le module est monté X vertical :
    la projection était presque nulle et le repère tournait de 10 à 20° (voire se
    retournait) à chaque « Zéro ici ». ex est maintenant l'axe du module le plus
    horizontal après l'axe vertical (vertical X -> Y, Y -> Z, Z -> X) : le repère ne
    bouge plus quand le zéro change d'un ou deux degrés."""
    r = np.asarray(r, float)
    k = (int(np.argmax(np.abs(r))) + 1) % 3
    ex = np.eye(3)[k] - r * r[k]
    ex /= max(np.linalg.norm(ex), 1e-9)
    return ex, np.cross(r, ex)


class OrientationAccel:
    """Incline le plateau de 4° vers beta = 0, 90, 180, 270 (cinématique) et relève la
    direction mesurée : orientation et sens du module sous le plateau, et rapport
    inclinaison mesurée / commandée (contrôle de la cinématique)."""

    def __init__(self, boucle, acc, statut=print):
        self.b, self.acc, self.statut = boucle, acc, statut
        self.stop = False
        self.resultat = None

    def generateur(self):
        b, acc, s, cin = self.b, self.acc, self.b.servos, self.b.cin
        if b.enMarche or not s.connecte or not acc.present:
            self.statut("arrêter la régulation, Arduino connecté, accéléromètre actif", "danger")
            return
        s.plat()
        self.statut("plateau à plat…", "info")
        yield ATTENTE_MS + 500
        u0 = acc.vecteur(acc.moyenne(MESURE_S))
        dirs, mags = [], []
        betas = (0.0, 90.0, 180.0, 270.0)
        for bt in betas:
            if self.stop:
                s.plat()
                self.statut("arrêtée", "muted")
                return
            s.commander(cin.angles(ORIENT_ALPHA, bt))
            self.statut(f"inclinaison {ORIENT_ALPHA:g}° vers β = {bt:g}°…", "info")
            yield ATTENTE_MS
            u = acc.vecteur(acc.moyenne(MESURE_S))
            ex, ey = base(acc.reference())
            d = u - u0
            dirs.append(degrees(atan2(float(d @ ey), float(d @ ex))))
            mags.append(degrees(acos(max(-1.0, min(1.0, float(u @ u0))))))
        s.plat()
        meilleur = None
        for main in (1, -1):
            ecarts = [radians(bt - main * dm) for bt, dm in zip(betas, dirs)]
            c = complex(np.mean(np.exp(1j * np.array(ecarts))))
            res = 1.0 - abs(c)                       # 0 = cohérence parfaite
            if meilleur is None or res < meilleur[0]:
                meilleur = (res, main, degrees(np.angle(c)) % 360.0)
        res, main, orient = meilleur
        gain = float(np.mean(mags)) / ORIENT_ALPHA
        dispersion = degrees(sqrt(max(0.0, 2 * res)))
        self.resultat = (main, orient, gain, dispersion)
        if min(mags) < 0.3 * ORIENT_ALPHA:
            self.statut(f"mesures trop faibles ({min(mags):.2f}° pour {ORIENT_ALPHA:g}°) : "
                        "plateau bloqué ? capteur mal fixé ? NON appliqué", "danger")
            return
        acc.main, acc.orient, acc.oriente = main, orient, True
        acc.sauver()
        self.statut(f"✔ orienté : β = {'+' if main > 0 else '−'}dir + {orient:.1f}° · "
                    f"dispersion {dispersion:.1f}° · mesuré/commandé {gain:.2f}"
                    + ("" if 0.85 < gain < 1.15 else "  ⚠ écart cinématique / étalonnage"),
                    "success" if dispersion < 8 else "warning")


class NiveauAccel:
    """Mise à niveau SANS balle : plateau commandé à plat, l'inclinaison mesurée est
    reportée dans les offsets (cinématique), jusqu'à < NIV_OK."""

    def __init__(self, boucle, acc, statut=print):
        self.b, self.acc, self.statut = boucle, acc, statut
        self.stop = False

    def generateur(self):
        b, acc, s, cin = self.b, self.acc, self.b.servos, self.b.cin
        if b.enMarche or not s.connecte or not acc.present:
            self.statut("arrêter la régulation, Arduino connecté, accéléromètre actif", "danger")
            return
        if not acc.oriente:
            self.statut("lancer d'abord « Orienter » (une fois)", "danger")
            return
        s.plat()
        self.statut("plateau à plat…", "info")
        yield ATTENTE_MS + 500
        prec = None                                  # (inclinaison, offsets) avant le dernier pas
        for k in range(1, NIV_MAX_PAS + 2):
            if self.stop:
                self.statut("arrêtée", "muted")
                return
            a, bt = acc.inclinaison(acc.moyenne(MESURE_S))
            off = s.offsets
            if prec is not None and a > 0.8 * prec[0] + 0.1:
                # v65g : le pas a éloigné (ou pas rapproché) le plateau du niveau -> on revient
                for i in range(3):
                    s.offsets[i] = prec[1][i]
                s.envoyerTousOffsets()
                s.sauverOffsets()
                self.statut(f"✖ la correction éloigne le plateau du niveau ({prec[0]:.2f}° -> {a:.2f}°) : "
                            "offsets remis comme avant ce pas. Orientation fausse (refaire "
                            "« Orienter ») ou « Zéro ici » pris plateau penché.", "danger")
                return
            if a < NIV_OK:
                self.statut(f"✔ à niveau : {a:.2f}° · offsets A={off[0]:+.1f} B={off[1]:+.1f} "
                            f"C={off[2]:+.1f}", "success")
                return
            if k > NIV_MAX_PAS:
                self.statut(f"arrêt après {NIV_MAX_PAS} pas : reste {a:.2f}° (jeu, butée, "
                            "offsets à ±20° ?)", "warning")
                return
            d = np.array(cin.angles(min(a * NIV_GAIN, cin.alphaMax), bt + 180.0)) - np.array(cin.plat)
            prec = (a, list(s.offsets))
            if any(abs(s.offsets[i] + d[i]) > 20.0 for i in range(3)):
                self.statut(f"✖ il faudrait dépasser ±20° d'offset (reste {a:.2f}° vers {bt:.0f}°) : "
                            "rien n'est changé. Remettre les offsets à 0, vérifier le plateau à "
                            "plat puis refaire « Zéro ici » et « Orienter ».", "danger")
                return
            for i in range(3):
                s.offsets[i] = float(round(max(-20.0, min(20.0, s.offsets[i] + d[i])), 1))
            s.envoyerTousOffsets()
            s.sauverOffsets()
            self.statut(f"pas {k} : {a:.2f}° vers {bt:.0f}° -> offsets A={s.offsets[0]:+.1f} "
                        f"B={s.offsets[1]:+.1f} C={s.offsets[2]:+.1f}", "info")
            yield ATTENTE_MS


# ======================================================================================
# v65d — 1. NIVEAU EN CONTINU
class NiveauContinu:
    """Pendant la régulation : l'inclinaison MESURÉE moyenne (accéléromètre) est
    comparée à l'inclinaison COMMANDÉE moyenne sur NC_FENETRE secondes. L'écart est le
    défaut de niveau (offsets) ; une part NC_GAIN en est reportée dans les offsets,
    NC_PAS_MAX ° au plus à la fois. Le PID n'a alors plus de pente à compenser.

    Les deux moyennes sont des vecteurs alpha∠beta dans le repère de la cinématique.
    Rien n'est corrigé sans « Zéro ici » et « Orienter », pendant un saut, une
    calibration, ou si l'écart dépasse NC_ECART_MAX (plateau tenu à la main…)."""

    def __init__(self, boucle):
        self.b = boucle
        self.cmd = deque()                 # (t, inclinaison commandée, complexe)
        self.tPret = 0.0                   # prochaine comparaison possible
        self.ecart = None                  # dernier écart mesuré (°)
        self.n = 0                         # corrections faites depuis le démarrage
        self.info = ""

    def _attendre(self, txt):
        self.cmd.clear()
        self.tPret = 0.0
        self.info = txt

    def pas(self, now, vue):
        """Appelé à chaque image traitée (now = time.time())."""
        b = self.b
        acc, reg, s = b.accel, b.reg, b.servos
        if not acc.nivContinu:
            self._attendre("")
            return
        if acc.casc["cascade"]:
            return self._attendre("niveau continu : inutile, la boucle d'inclinaison corrige déjà le niveau")
        if not (acc.actif and acc.present):
            return self._attendre("niveau continu : pas de mesure de l'accéléromètre")
        if acc.ref is None or not acc.oriente:
            return self._attendre("niveau continu : faire « Zéro ici » et « Orienter » d'abord")
        if not b.enMarche:
            return self._attendre("niveau continu : en attente de la régulation")
        if (not vue or b.bloquants or reg.force is not None or reg.commandeImposee is not None
                or time.monotonic() - s.saut.dernier < NC_FENETRE + 0.5):
            return self._attendre("niveau continu : en pause (balle perdue, saut ou calibration)")
        self.cmd.append((now, reg.alpha * np.exp(1j * radians(reg.beta))))
        while self.cmd and self.cmd[0][0] < now - NC_FENETRE:
            self.cmd.popleft()
        if self.tPret == 0.0:
            self.tPret = now + NC_FENETRE
        if now < self.tPret:
            return
        m = acc.moyenne(NC_FENETRE)
        if m is None or len(self.cmd) < 20:
            return
        a, bt = acc.inclinaison(m)
        e = a * np.exp(1j * radians(bt)) - complex(np.mean([c[1] for c in self.cmd]))
        self.ecart = float(abs(e))
        off = s.offsets
        if self.ecart > NC_ECART_MAX:
            self.tPret = now + 1.0
            self.info = (f"niveau continu : écart {self.ecart:.1f}° anormal (plateau touché ? "
                         "zéro à refaire ?) — rien corrigé")
            return
        if self.ecart < NC_SEUIL:
            self.tPret = now + 1.0
            self.info = f"niveau continu : à niveau (écart {self.ecart:.2f}°) · {self.n} corrections"
            return
        cin = b.cin
        corr = min(self.ecart * NC_GAIN, NC_PAS_MAX, cin.alphaMax)
        d = np.array(cin.angles(corr, degrees(np.angle(e)) + 180.0)) - np.array(cin.plat)
        nouv = [float(round(max(-20.0, min(20.0, off[i] + d[i])), 1)) for i in range(3)]
        if nouv != list(off):
            for i in range(3):
                if nouv[i] != off[i]:
                    off[i] = nouv[i]
                    s.envoyerOffset(i)     # 1 ligne série, sans attente (boucle de régulation)
            s.sauverOffsets()
            self.n += 1
        self.tPret = now + NC_FENETRE + 1.0          # laisser le PID se restabiliser
        self.cmd.clear()
        self.info = (f"niveau continu : écart {self.ecart:.2f}° corrigé -> offsets "
                     f"A={off[0]:+.1f} B={off[1]:+.1f} C={off[2]:+.1f} · {self.n} corrections")


# ======================================================================================
# v65d — 2. JEU DES SERVOS MESURÉ PAR L'ACCÉLÉROMÈTRE
def _jeu(x, b):
    """Opérateur de jeu : la sortie ne suit l'entrée x qu'à ±b/2 près."""
    y = np.empty(len(x))
    h, yp = b / 2.0, x[0]
    for i, xi in enumerate(x):
        if xi - yp > h:
            yp = xi - h
        elif yp - xi > h:
            yp = xi + h
        y[i] = yp
    return y


def analyseJeu(delta, incl):
    """delta : commandes du servo (°, autour du plat), incl : inclinaison mesurée (°,
    projetée sur la direction du mouvement). Cherche le jeu b tel que
    incl ≈ k · jeu(delta, b) + c. Renvoie dict(b, k, rms, bMin, bMax, ok)."""
    x, y = np.asarray(delta, float), np.asarray(incl, float)
    i0 = int(np.argmax(x))                      # 1re inversion : avant, l'état du jeu est inconnu
    res = []
    for b in np.arange(0.0, JA_B_MAX + 1e-9, 0.05):
        z = _jeu(x, b)[i0:]
        A = np.column_stack([z, np.ones(len(z))])
        (k, c), *_ = np.linalg.lstsq(A, y[i0:], rcond=None)
        res.append((float(np.sqrt(np.mean((A @ [k, c] - y[i0:]) ** 2))), float(b), float(k)))
    rms, b, k = min(res)
    proches = [r[1] for r in res if r[0] <= 1.25 * rms + 1e-6]
    return {"b": b, "k": k, "rms": rms, "bMin": min(proches), "bMax": max(proches),
            "ok": abs(k) >= JA_GAIN_MIN and rms < 0.35 * abs(k) * JA_AMP}


class JeuAccel:
    """SANS balle : chaque servo fait un aller-retour lent de ±JA_AMP° autour du plat,
    par pas de JA_PAS°. L'inclinaison réelle du plateau est relevée à chaque pas : à
    l'inversion du sens, elle ne repart qu'après « jeu » degrés de commande. La
    compensation du jeu est coupée pendant la mesure. Résultat : self.resultat."""

    def __init__(self, boucle, acc, statut=print):
        self.b, self.acc, self.statut = boucle, acc, statut
        self.stop = False
        self.resultat = None               # [dict par servo] si la mesure est allée au bout

    @staticmethod
    def parcours():
        n = int(round(JA_AMP / JA_PAS))
        k = list(range(1, n + 1)) + list(range(n - 1, -n - 1, -1)) + list(range(-n + 1, n + 1))
        return [0.0] + [q * JA_PAS for q in k]

    def generateur(self):
        b, acc, s, cin = self.b, self.acc, self.b.servos, self.b.cin
        if b.enMarche or not s.connecte or not acc.present:
            self.statut("arrêter la régulation, Arduino connecté, accéléromètre actif", "danger")
            return
        actif = s.jeu.actif
        s.jeu.actif = False
        s.jeu.reinit()
        try:
            res = []
            deltas = self.parcours()
            for i, nom in enumerate("ABC"):
                s.plat()
                self.statut(f"jeu du servo {nom} : plateau à plat…", "info")
                yield ATTENTE_MS
                U = []
                for j, d in enumerate(deltas):
                    if self.stop:
                        s.plat()
                        self.statut("arrêtée", "muted")
                        return
                    cmd = list(cin.plat)
                    cmd[i] += d
                    s.commander(cmd)
                    if j % 6 == 0:
                        self.statut(f"jeu du servo {nom} : {100 * j // len(deltas)} %  "
                                    f"({d:+.1f}°)", "info")
                    yield JA_ATTENTE_MS + int(JA_MESURE_S * 1000)
                    m = acc.moyenne(JA_MESURE_S)
                    if m is None or not acc.present:
                        s.plat()
                        self.statut("mesures de l'accéléromètre interrompues", "danger")
                        return
                    U.append(acc.vecteur(m))
                U = np.array(U)
                D = U - U.mean(axis=0)
                axe = np.linalg.svd(D, full_matrices=False)[2][0]      # direction du mouvement
                incl = np.degrees(np.arcsin(np.clip(D @ axe, -1.0, 1.0)))
                r = analyseJeu(deltas, incl)
                res.append(r)
                print(f"Jeu accéléromètre {nom} : {r['b']:.2f}° ({r['bMin']:.2f}–{r['bMax']:.2f}), "
                      f"{abs(r['k']):.2f}° plateau / ° servo, écart {r['rms']:.3f}°"
                      + ("" if r["ok"] else "  -> mesure NON fiable"))
            s.plat()
            self.resultat = res
            self.statut("jeu mesuré : " + "  ".join(
                f"{n} {r['b']:.1f}°" + ("" if r["ok"] else " ?") for n, r in zip("ABC", res))
                + "  (actuel : " + " ".join(f"{v:.1f}" for v in s.jeu.jeu) + ")",
                "success" if all(r["ok"] for r in res) else "warning")
        finally:
            s.jeu.actif = actif
            s.jeu.reinit()


# ======================================================================================
# v65d — 3. CHOCS : ATTERRISSAGE DE LA BALLE
class ChocsAccel:
    """Atterrissages de la balle pour le rebond continu : dates (time.monotonic) des chocs
    brefs sur le plateau. Un choc = pic de variation > k × bruit de fond."""

    def __init__(self, acc):
        self.acc = acc
        self.k = 6.0                       # seuil (× bruit de fond), réglé page Saut
        self.evts = deque(maxlen=64)
        self.fond = None
        self.dernier = 0.0
        self.n = 0
        self.niveau = 0.0
        self.err = ""

    @property
    def ok(self):
        a = self.acc
        if not a.actif:
            self.err = "accéléromètre désactivé (page Niveau)"
        elif not a.present:
            self.err = "accéléromètre : pas de mesure"
        else:
            self.err = ""
        return not self.err

    def mesure(self, t, pic, plancher):
        if self.fond is None:
            self.fond = max(pic, 0.3)
        self.niveau = pic / self.fond
        if pic > max(self.k * self.fond, plancher) and t - self.dernier > 0.04:
            self.dernier = t
            self.n += 1
            self.evts.append(t)
        else:
            self.fond = max(0.3, 0.99 * self.fond + 0.01 * pic)


# ======================================================================================
# v65f — 4. BOUCLE D'INCLINAISON (CASCADE)
class BoucleInclinaison:
    """Boucle interne sous le PID de la caméra.

    Le PID calcule l'inclinaison VOULUE (alpha∠beta). Sans cette boucle, les servos la
    reçoivent telle quelle, et l'inclinaison RÉELLE en diffère : offsets, jeu,
    servos imprécis, plateau qui fléchit. Ici l'accéléromètre mesure l'inclinaison
    réelle, la compare à celle commandée « retard » ms plus tôt (temps que mettent
    les servos à la prendre), et accumule l'écart dans une correction c :

        envoyée = voulue + c        dc/dt = (voulue(t - retard) - mesurée(t)) / tau

    c est un vecteur (° d'inclinaison) borné à « max ». tau règle la vitesse : 0,6 s
    rattrape un défaut d'offset en 2 s environ sans réagir au bruit. Pas de
    correction quand le plateau accélère (|g| ≠ 1), pendant un saut, une calibration,
    une inclinaison imposée, ou quand la commande est en butée (anti-emballement)."""

    def __init__(self, boucle):
        self.b = boucle
        self.c = 0j                        # correction (° d'inclinaison, repère cinématique)
        self.hist = deque(maxlen=200)      # (time.time, inclinaison voulue, complexe)
        self.ecart = None                  # dernier écart voulu - mesuré (°)
        self.rms = deque(maxlen=100)
        self.info = ""
        self.mes = None                    # dernière inclinaison mesurée (complexe)
        self._t = None

    @property
    def p(self):
        return self.b.accel.casc

    def raz(self):
        self.c = 0j
        self.relancer()

    def relancer(self):
        """Nouveau départ de la régulation : la correction acquise (défaut de niveau,
        surtout) est gardée, l'historique est vidé."""
        self.hist.clear()
        self.rms.clear()
        self.ecart = None
        self._t = None

    def _pret(self):
        acc = self.b.accel
        if not self.p["cascade"]:
            return ""
        if not (acc.actif and acc.present):
            return "boucle d'inclinaison : pas de mesure de l'accéléromètre"
        if acc.ref is None or not acc.oriente:
            return "boucle d'inclinaison : faire « Zéro ici » et « Orienter » d'abord"
        return None

    def appliquer(self, alpha, beta, now=None):
        """(alpha, beta) voulus -> (alpha, beta) à envoyer. Appelé à chaque commande."""
        now = time.time() if now is None else now
        etat = self._pret()
        if etat is not None:
            self.info = etat
            self._t = None
            return alpha, beta
        b, acc, p = self.b, self.b.accel, self.p
        reg, cin = b.reg, b.cin
        voulue = alpha * np.exp(1j * radians(beta))
        self.hist.append((now, voulue))
        dt = 0.0 if self._t is None else min(max(now - self._t, 0.0), 0.1)
        self._t = now
        # inclinaison voulue « retard » plus tôt
        tr = now - p["casc_retard"] / 1000
        ancienne = None
        for t, v in reversed(self.hist):
            if t <= tr:
                ancienne = v
                break
        m = acc.moyenne(BI_FILTRE)
        pause = ""
        if m is None or ancienne is None:
            pause = "démarrage"
        else:
            g = float(np.linalg.norm((np.asarray(m, float) - acc.zero) / acc.sens))
            a, bt = acc.inclinaison(m)
            self.mes = a * np.exp(1j * radians(bt))
            e = ancienne - self.mes
            self.ecart = float(abs(e))
            self.rms.append(self.ecart ** 2)
            if abs(g - 1.0) > BI_G_TOL:
                pause = f"plateau en mouvement (|g| = {g:.2f})"
            elif b.servos.saut.enCours(0.15) or b.servos.saut.prevu is not None:
                pause = "saut"
            elif reg.force is not None or reg.commandeImposee is not None:
                pause = "calibration / inclinaison imposée"
            elif abs(voulue + self.c) >= cin.alphaMax - 0.05 and abs(voulue + self.c + e * 0.01) > abs(voulue + self.c):
                pause = "commande en butée"
            else:
                self.c += e * dt / max(p["casc_tau"], 0.05)
                lim = p["casc_max"]
                if abs(self.c) > lim:
                    self.c *= lim / abs(self.c)
        v = voulue + self.c
        a = min(float(abs(v)), cin.alphaMax)
        bt = degrees(float(np.angle(v))) % 360 if a > 0 else beta
        rms = float(np.sqrt(np.mean(self.rms))) if self.rms else float("nan")
        self.info = (f"boucle d'inclinaison : correction {abs(self.c):.2f}° vers {degrees(np.angle(self.c)) % 360:.0f}°"
                     f" · écart voulu-mesuré {rms:.2f}° rms" + (f" · pause : {pause}" if pause else ""))
        return a, bt
