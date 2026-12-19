# -*- coding: utf-8 -*-
"""Saut, sauts répétés et rebond continu (« dribble »).

Le saut lui-même (montée des 3 servos) est exécuté par le fil 100 Hz des servos
(servos.Saut). Ici : le rythme.
  - sauts répétés : un saut toutes les 'periode' s ;
  - rebond continu : une impulsion à chaque retombée de la balle. Les atterrissages
    sont détectés par l'ACCÉLÉROMÈTRE du plateau (chocs) et recalent phase et période
    (boucle à verrouillage de phase). avance = temps entre l'ordre de monter et
    l'atterrissage visé. Les chocs relevés juste après l'ordre de monter et juste
    après la fin de l'impulsion (accMasque ms) sont ceux des servos : ignorés.
  - démarrage progressif (saut.p["prog"]) : première impulsion à ampDebut °, puis
    +pasDebut ° par impulsion (phase « départ »). Dès que la balle saute — 3
    atterrissages sur les 5 dernières impulsions — phase « vol » : +pasVol ° à chaque
    impulsion suivie d'un atterrissage, jusqu'à « amp ». Plus d'atterrissage pendant
    5 impulsions : retour à la montée lente. Sans synchronisation : montée lente.
  - période : celle de la hauteur visée (h = g·T²/8 : 8 cm = 255 ms, 10 cm = 286 ms)
    dès le départ (debutMs = 0), ou partant de debutMs. En vol, les chocs la recalent
    (±20 %). Chaque rebond progressif est enregistré dans logs/rebond_<date>.csv.
Sans Tk : pas() est appelé toutes les ~5 ms par l'interface."""
import time
from collections import deque

from . import config

G = 9.81


class Dribble:
    def __init__(self, boucle):
        self.b = boucle
        self.saut = boucle.servos.saut
        self.chocs = boucle.accel.chocs           # atterrissages vus par l'accéléromètre
        self.nMasques = 0
        self.csv = None               # v65e : journal du rebond progressif
        self._t0csv = None
        self.repetes = False          # sauts répétés
        self.rebond = False           # rebond continu
        self.sync = True              # synchroniser le rebond sur les atterrissages
        self.rb = {"actif": False, "T": 0.2, "tir": None, "tirs": deque(maxlen=8), "err": None,
                   "nCorr": 0, "amp": 0.0, "phase": "", "hist": deque(maxlen=5), "nCorrTir": 0,
                   "atterr": deque(maxlen=5), "q": 1.0, "dev": 0.0}

    def possible(self):
        b = self.b
        return b.servos.connecte and not b.servos.banc and not b.bloquants

    def sauter(self):
        """Un saut (bouton ou touche S)."""
        if not self.b.servos.connecte:
            print("Saut : Arduino non connecté")
            return False
        if not self.possible():
            return False
        return self.saut.declencher()

    def arreterTout(self):
        self.repetes = self.rebond = False
        self.saut.prevu = None

    def _tel(self):
        return self.saut.tel()

    def _masque(self, te):
        """Choc dû au mouvement des servos (début ou fin d'une impulsion) ?"""
        p = self.saut.p
        m, imp = p["accMasque"] / 1000, self.saut.imp()
        tirs = list(self.rb["tirs"]) + ([self.rb["tir"]] if self.rb["tir"] is not None else [])
        return any(-0.005 <= te - t <= m or -0.005 <= te - t - imp <= m for t in tirs)

    def _tcsv(self, t):
        if self._t0csv is None:
            self._t0csv = t
        return t - self._t0csv

    def _journal(self, ligne):
        """logs/rebond_<date>.csv : une ligne par impulsion (I) et par atterrissage (A).
        ligne = None : ferme le fichier."""
        try:
            if ligne is None:
                if self.csv is not None:
                    self.csv.close()
                    self.csv = None
                return
            if self.csv is None:
                import os
                self._t0csv = None
                os.makedirs(config.LOGS, exist_ok=True)
                self.csv = open(os.path.join(config.LOGS, time.strftime("rebond_%Y%m%d_%H%M%S.csv")), "w",
                                encoding="utf-8", newline="")
                self.csv.write("type;t_s;amplitude_deg;periode_ms;impulsion_ms;phase;ecart_ms;hauteur_cm\n")
                self._t0csv = None          # temps 0 du nouveau fichier
            self.csv.write(ligne + "\n")
            self.csv.flush()
        except Exception as e:
            print("Journal du rebond :", e)
            self.csv = None

    def hauteur(self):
        """Hauteur du rebond (cm) d'après le temps entre les derniers atterrissages
        (médiane de 3 au plus), ou None s'il n'y en a pas deux de suite."""
        rb = self.rb
        a = list(rb["atterr"])
        if len(a) < 3 or time.monotonic() - a[-1] > 2.5 * rb["T"]:
            return None
        d = [y - x for x, y in zip(a, a[1:]) if 0.05 < y - x < 1.6 * rb["T"]]
        if len(d) < 2:
            return None
        dt = sorted(d[-3:])[len(d[-3:]) // 2]
        return G * dt * dt / 8 * 100

    def periodeVisee(self):
        """Période de rebond finale (s) : celle de la hauteur visée, sinon « rebondMs »."""
        p = self.saut.p
        h = p.get("hauteur", 0.0)
        if p.get("prog", 0) >= 0.5 and h > 0:
            return 2.0 * (2.0 * h / 100.0 / G) ** 0.5
        return p["rebondMs"] / 1000

    def _programme(self):
        """Amplitude (°) et période (s) prévues pour l'avancement q (0…1) du crescendo."""
        p, q = self.saut.p, self.rb["q"]
        cible = max(p["amp"], 0.1)
        a0 = min(p["ampDebut"], cible)
        Tf = self.periodeVisee()
        # v65e-3 : par défaut (debutMs = 0) le rythme est celui de la fin dès le départ :
        # mouvements lents et petits, seule l'amplitude monte
        T0 = Tf if p["debutMs"] <= 0 else min(p["debutMs"] / 1000, Tf)
        return a0 + q * (cible - a0), T0 + q * (Tf - T0)

    def _crescendo(self, sync, debut=False):
        """Une fois par impulsion : avancement du crescendo, amplitude et durée de la
        prochaine impulsion. Renvoie la variation de la période prévue (s)."""
        rb, s = self.rb, self.saut
        p = s.p
        cible = max(p["amp"], 0.1)
        if p.get("prog", 0) < 0.5:
            rb["q"], rb["phase"], rb["amp"] = 1.0, "", cible
            s.gain, s.impMax = 1.0, None
            return 0.0
        T0 = self._programme()[1]
        if debut:
            rb["q"], rb["phase"], rb["nCorrTir"] = 0.0, "départ", 0
            rb["hist"].clear()
            rb["atterr"].clear()
        else:
            recale = rb["nCorr"] > rb["nCorrTir"]          # un atterrissage depuis la dernière impulsion
            rb["nCorrTir"] = rb["nCorr"]
            rb["hist"].append(recale)
            if not sync:
                rb["phase"], pas = "départ", p["pasDebut"]
            else:
                if rb["phase"] != "vol" and sum(rb["hist"]) >= 3:
                    rb["phase"] = "vol"
                    print(f"Rebond : la balle saute (amplitude {rb['amp']:.1f}°) -> montée rapide")
                elif rb["phase"] == "vol" and len(rb["hist"]) == 5 and not any(rb["hist"]):
                    rb["phase"] = "départ"
                    print(f"Rebond : plus d'atterrissage -> montée lente depuis {rb['amp']:.1f}°")
                pas = p["pasDebut"] if rb["phase"] == "départ" else (p["pasVol"] if recale else 0.0)
            rb["q"] = min(1.0, rb["q"] + pas / max(cible - min(p["ampDebut"], cible), 0.1))
        rb["amp"], T = self._programme()
        s.gain = rb["amp"] / cible
        h = self.hauteur()
        self._journal(f"I;{self._tcsv(time.monotonic()):.3f};"
                      f"{rb['amp']:.1f};{(T + rb['dev']) * 1000:.0f};"
                      f"{min(p['imp'] / 1000, (0.45 if p['elan'] <= 0 else 0.3) * T) * 1000:.0f};{rb['phase']};;"
                      + (f"{h:.1f}" if h is not None else ""))
        # impulsion (et élan) raccourcis aux petites périodes : il reste le temps du retour
        s.impMax = (0.45 if p["elan"] <= 0 else 0.3) * T
        return T - T0

    def _avance(self):
        """Avance (s) : au plus 30 % de la période (petites périodes du départ)."""
        p = self.saut.p
        if self.rb["phase"]:                     # même position dans l'impulsion qu'à pleine durée
            return p["avanceMs"] / 1000 * self.saut.imp() / max(p["imp"] / 1000, 1e-3)
        return p["avanceMs"] / 1000

    def _corriger(self, te):
        """Choc entendu à te : écart avec l'atterrissage prévu le plus proche."""
        rb, s = self.rb, self.saut
        av = self._avance()
        prevus = [t + av for t in rb["tirs"]]
        if rb["tir"] is not None:
            prevus.append(rb["tir"] + av)
        if not prevus:
            return
        L = min(prevus, key=lambda p: abs(te - p))
        e = te - L
        depart = rb["phase"] == "départ"
        if abs(e) > (0.25 if depart else 0.45) * rb["T"]:
            return                                    # trop loin : bruit ou rebond raté
        rb["err"], rb["nCorr"] = e, rb["nCorr"] + 1
        rb["atterr"].append(te)
        if rb["phase"]:
            h = self.hauteur()
            self._journal(f"A;{self._tcsv(te):.3f};;;;{rb['phase']};{e * 1000:+.0f};"
                          + (f"{h:.1f}" if h is not None else ""))
        if depart:
            return                    # départ : la période suit le programme, les chocs sont comptés
        if rb["phase"] == "vol":      # vol : recalage autour de la période du programme
            Tp = self._programme()[1]
            rb["dev"] = max(-0.2 * Tp, min(0.2 * Tp, rb["dev"] + 0.25 * e))
            rb["T"] = Tp + rb["dev"]
        else:
            rb["T"] = min(0.8, max(0.06, rb["T"] + 0.25 * e))
        if rb["tir"] is not None:
            rb["tir"] += 0.5 * e
            if s.prevu is not None:
                s.prevu += 0.5 * e

    def pas(self):
        s, rb = self.saut, self.rb
        try:
            # sauts répétés
            if (self.repetes and not self.rebond and s.t0 is None and self.possible()
                    and time.monotonic() - s.dernier >= s.p["periode"]):
                s.declencher()
            # rebond continu
            marche = self.rebond and self.possible()
            cap = self.chocs
            if self.rebond and self.sync:
                cap.k = s.p["accK"]
                self.b.servos.lire()          # mesures datées à ~5 ms près (appel toutes les 5 ms)
            if marche:
                now = time.monotonic()
                tel = self._tel()
                if not rb["actif"]:
                    rb.update(actif=True, T=s.p["rebondMs"] / 1000, err=None, nCorr=0, dev=0.0)
                    rb["tirs"].clear()
                    cap.evts.clear()
                    self.nMasques = 0
                    rb["tir"] = now + 0.02 + tel
                    self._crescendo(False, debut=True)
                    if rb["phase"]:
                        rb["T"] = self._programme()[1]
                    tel = self._tel()
                    rb["tir"] = now + 0.02 + tel
                    s.prevu = rb["tir"] - tel
                if cap.ok and self.sync:
                    while cap.evts:
                        te = cap.evts.popleft()
                        if self._masque(te):
                            self.nMasques += 1
                        else:
                            self._corriger(te)
                elif not rb["phase"]:
                    rb["T"] = s.p["rebondMs"] / 1000     # période fixe (réglage à l'oreille)
                if s.prevu is None:                       # le tir planifié est parti
                    self._crescendo(cap.ok and self.sync)
                    if rb["phase"]:                       # v65e : période du programme (+ recalage en vol)
                        if rb["phase"] != "vol":
                            rb["dev"] = 0.0
                        rb["T"] = self._programme()[1] + rb["dev"]
                    tel = self._tel()
                    rb["tirs"].append(rb["tir"])
                    tir = rb["tir"] + rb["T"]
                    if tir - tel < now:
                        tir = now + 0.005 + tel
                    rb["tir"] = tir
                    s.prevu = tir - tel
            elif rb["actif"]:
                rb["actif"] = False
                s.prevu = None
                s.gain, s.impMax = 1.0, None
                self._journal(None)
        except Exception as e:
            print("Rebond :", e)

    def info(self):
        rb, m = self.rb, self.chocs
        if not self.rebond:
            return "rebond arrêté"
        txt = f"période {rb['T'] * 1000:.0f} ms"
        if rb["actif"] and rb["phase"]:
            cible = self.saut.p["amp"]
            h, hc = self.hauteur(), self.saut.p.get("hauteur", 0.0)
            hp = G * rb["T"] ** 2 / 8 * 100
            txt = (f"amplitude {rb['amp']:.1f}° / {cible:g}° · "
                   + ("la balle saute : montée rapide" if rb["phase"] == "vol" else "départ : montée lente")
                   + (" · programme terminé" if rb["q"] >= 1.0 else "") + "\n"
                   + f"hauteur prévue {hp:.1f} cm"
                   + (f" · mesurée {h:.1f} cm" if h is not None else " · mesurée —")
                   + (f" · visée {hc:g} cm" if hc > 0 else "") + "\n" + txt)
        if self.sync:
            if m.ok:
                txt += (f" · accéléro : {m.n} chocs, {rb['nCorr']} recalages"
                        + (f", écart {rb['err'] * 1000:+.0f} ms" if rb["err"] is not None else "")
                        + f"\n{self.nMasques} chocs des servos ignorés · niveau ×{m.niveau:.1f}"
                        + ("" if self.b.accel.v4 else
                           " · firmware v3 : datation à 10 ms (téléverser arduino3servoTest_v4)"))
            else:
                txt += " · " + m.err
        else:
            txt += " · rythme fixe (sans synchronisation)"
        return txt

    def fermer(self):
        self.arreterTout()
        self._journal(None)
