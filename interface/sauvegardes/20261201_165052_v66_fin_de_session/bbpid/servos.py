# -*- coding: utf-8 -*-
"""Servos : liaison série avec la Leonardo (firmware arduino3servoTest_v2), profil de
mouvement, compensation du jeu bras / axe, saut du plateau, offsets et PWM.

Commandes du firmware : "(a,b,c)" angles, "oA x" offset, "f Hz" fréquence PWM,
"s" statistiques, "descendreBras". Réponses lues : "PWM = n Hz", "triplets …",
"I:ia,ib,ic" (courants, si un capteur est câblé).
"""
import threading
import time
from math import sqrt

import serial
import serial.tools.list_ports

from . import config
from .cinematique import SERVO_MIN

PWM_CHOIX = (50, 75, 100, 150, 200)
OFFSET_MAX = 20.0
SAUT_ANGLE_MAX = 85.0      # butée haute de sécurité pendant un saut (plat ≈ 46°)
SAUT_RETOUR = 0.03         # s : maintien de la consigne de base après le saut
SAUT_CLES = ("amp", "imp", "elan", "elanMs", "periode", "rebondMs", "avanceMs",
             "accK", "accMasque",                                       # chocs (accéléromètre)
             "prog", "ampDebut", "pasDebut", "pasVol", "hauteur", "debutMs")   # rebond progressif


def _sgn(x):
    return 1.0 if x > 0 else -1.0 if x < 0 else 0.0


# ======================================================================================
class LiaisonSerie:
    MOTS = ("arduino", "leonardo", "usb serial")

    def __init__(self):
        self.ser = None
        self.port = ""
        self.verrou = threading.Lock()
        self._buf = ""

    @property
    def connecte(self):
        return self.ser is not None

    @classmethod
    def candidats(cls):
        return [p for p in serial.tools.list_ports.comports()
                if any(k in (p.description or "").lower() for k in cls.MOTS)]

    def connecter(self):
        """Ouvre le premier port Arduino trouvé. Renvoie (ok, message)."""
        ports = list(serial.tools.list_ports.comports())
        print("\n--- Ports série détectés ---")
        for p in ports:
            print(f"  {p.device} | {p.description} | {p.manufacturer}")
        print("----------------------------\n")
        cand = self.candidats()
        if not cand:
            return False, ("Aucun port avec 'Arduino' ou 'Leonardo' dans la description.\n\n"
                           f"Ports détectés : {[p.description for p in ports]}\n\n"
                           "Vérifie le câble USB et les drivers Arduino.")
        err = None
        for p in cand:
            print(f"Tentative d'ouverture : {p.device} ({p.description})")
            try:
                self.ser = serial.Serial(p.device, 19200, timeout=1)
                time.sleep(1)
                self.port = p.device
                print(f"OK : connecté sur {p.device}")
                return True, p.device
            except serial.SerialException as e:
                print(f"Echec sur {p.device} : {e}")
                err = str(e)
        return False, ("Le Leonardo est détecté mais le port n'a pas pu être ouvert.\n\n"
                       f"Erreur : {err}\n\nCause la plus fréquente : un autre programme "
                       "utilise le port (moniteur série de l'Arduino IDE, autre instance "
                       "Python, etc.).")

    def fermer(self):
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:
            pass
        self.ser = None

    def ecrire(self, txt):
        if self.ser is None:
            return
        with self.verrou:
            self.ser.write((txt + "\n").encode("ascii"))

    def lignes(self):
        """Lignes complètes reçues depuis le dernier appel (non bloquant)."""
        if self.ser is None:
            return []
        try:
            n = self.ser.in_waiting
            if not n:
                return []
            self._buf += self.ser.read(n).decode("ascii", "ignore")
        except Exception:
            return []
        *lignes, self._buf = self._buf.split("\n")
        self._buf = self._buf[-200:]
        return [l.strip() for l in lignes]


# ======================================================================================
class CompensationJeu:
    """Jeu entre axe servo et bras (v40-v41) : consigne + jeu/2 tant que le servo
    monte, - jeu/2 tant qu'il descend ; SEUIL de recul avant de reconnaître une
    inversion, bascule PROGRESSIVE sur TRANSITION degrés de consigne."""

    def __init__(self):
        self.jeu = [2.0, 2.0, 2.0]
        self.actif = False
        self.seuil = 0.3
        self.transition = 0.5
        self.sens = [1, 1, 1]
        self.sauf = None          # servo laissé sans compensation (calibration du jeu)
        self.verrou = threading.Lock()
        self.reinit()
        d = config.lire("jeu")
        if d:
            self.jeu = [float(d.get(k, 2.0)) for k in "ABC"]
            self.actif = bool(d.get("actif", False))
            self.seuil = float(d.get("seuil", self.seuil))
            self.transition = float(d.get("transition", self.transition))

    def sauver(self):
        config.ecrire("jeu", {"A": self.jeu[0], "B": self.jeu[1], "C": self.jeu[2],
                              "actif": self.actif, "seuil": self.seuil,
                              "transition": self.transition})

    def reinit(self):
        with self.verrou:
            self.ext = [None, None, None]
            self.prec = [None, None, None]
            self.comp = [None, None, None]

    def appliquer(self, angles):
        if not self.actif:
            return tuple(angles)
        out = []
        with self.verrou:
            for i, a in enumerate(angles):
                b = self.jeu[i]
                if b <= 0 or i == self.sauf:
                    out.append(a)
                    continue
                h = max(0.02, self.seuil)
                e = self.ext[i]
                if e is None:
                    self.ext[i] = self.prec[i] = a
                    self.comp[i] = self.sens[i] * b / 2.0
                elif self.sens[i] > 0:
                    if a > e:
                        self.ext[i] = a
                    elif a < e - h:
                        self.sens[i], self.ext[i] = -1, a
                else:
                    if a < e:
                        self.ext[i] = a
                    elif a > e + h:
                        self.sens[i], self.ext[i] = 1, a
                cible = self.sens[i] * b / 2.0
                c = self.comp[i]
                if c != cible:
                    d = a - self.prec[i]
                    if self.transition <= 0:
                        c = cible
                    elif d * self.sens[i] > 0:
                        pas = abs(d) * b / self.transition
                        c = min(cible, c + pas) if cible > c else max(cible, c - pas)
                    self.comp[i] = c
                self.prec[i] = a
                out.append(a + c)
        return tuple(out)


# ======================================================================================
class Saut:
    """Saut de la balle (v35) : les 3 servos montent ensemble de 'amp' degrés pendant
    'imp' ms (élan optionnel avant), puis la consigne revient : la balle décolle.
    'prevu' = saut planifié (rebond continu, v39), exécuté par le fil 100 Hz."""

    def __init__(self):
        self.p = {"amp": 12.0, "imp": 60.0, "elan": 0.0, "elanMs": 80.0, "periode": 1.5,
                  "rebondMs": 200.0, "avanceMs": 35.0, "accK": 6.0, "accMasque": 25.0,
                  # rebond continu en crescendo (prog = 1). Départ à ampDebut °, puis
                  # +pasDebut ° par impulsion tant que la balle ne saute pas, +pasVol ° par
                  # impulsion dès qu'elle saute, jusqu'à « amp ». La période part de debutMs
                  # et s'allonge jusqu'à celle de la hauteur de rebond visée (hauteur, cm ;
                  # 0 = jusqu'à rebondMs).
                  "prog": 1.0, "ampDebut": 3.0, "pasDebut": 0.3, "pasVol": 1.5, "hauteur": 9.5,
                  "debutMs": 0.0}         # 0 = rythme final dès le départ
        self.impMax = None       # s : durée maximale de l'impulsion et de l'élan (rebond progressif)
        self.impActif = None     # idem, figée au départ du saut en cours
        self.gain = 1.0          # part de amp / elan demandée pour le PROCHAIN saut planifié
        self.gainActif = 1.0     # part appliquée au saut en cours (figée à son départ)
        d = config.lire("saut")
        for k in SAUT_CLES:
            if k in d:
                self.p[k] = float(d[k])
        self.t0 = None
        self.prevu = None
        self.dernier = 0.0

    def sauver(self):
        config.ecrire("saut", {k: self.p[k] for k in SAUT_CLES})

    def imp(self, actif=False):
        """Durée (s) de l'impulsion : celle du réglage, raccourcie pendant le rebond progressif."""
        m = self.impActif if actif else self.impMax
        return self.p["imp"] / 1000 if m is None else min(self.p["imp"] / 1000, m)

    def tel(self, actif=False):
        """Durée (s) de l'élan (0 sans élan), raccourcie de la même façon."""
        if self.p["elan"] <= 0:
            return 0.0
        m = self.impActif if actif else self.impMax
        return self.p["elanMs"] / 1000 if m is None else min(self.p["elanMs"] / 1000, m)

    def duree(self):
        return self.tel(True) + self.imp(True)

    def offset(self, now):
        """Décalage (°) à ajouter aux 3 servos à l'instant now (monotonic), ou None."""
        if self.t0 is None:
            return None
        dt = now - self.t0
        tel, imp = self.tel(True), self.imp(True)
        if dt < tel:
            return -self.p["elan"] * self.gainActif
        if dt < tel + imp:
            return self.p["amp"] * self.gainActif
        if dt < tel + imp + SAUT_RETOUR:
            return 0.0
        self.t0 = None
        return None

    def enCours(self, marge=0.0):
        return self.t0 is not None and time.monotonic() - self.t0 < self.duree() + SAUT_RETOUR + marge

    def declencher(self):
        if self.t0 is not None:
            return False
        self.gainActif, self.impActif = 1.0, None   # saut à la demande : amplitude et durée entières
        self.t0 = self.dernier = time.monotonic()
        print(f"Saut : +{self.p['amp']:g}° pendant {self.p['imp']:g} ms"
              + (f", élan -{self.p['elan']:g}° / {self.p['elanMs']:g} ms" if self.p["elan"] > 0 else ""))
        return True


# ======================================================================================
class ProfilServos:
    """Fil à 100 Hz : fait suivre la consigne avec un profil vitesse / accélération /
    jerk (reglage_profil.json pour les mouvements manuels, profil LÉGER de
    reglage_regulation.json pendant la régulation), et exécute les sauts."""
    PERIODE = 0.010

    def __init__(self, servos):
        self.s = servos
        self.vitesse, self.acc, self.jerk = 80.0, 300.0, 3000.0
        self.actif = False
        self.cible = [45.0] * 3
        self.brut = [45.0] * 3
        self.vit = [0.0] * 3
        self.sortie = [45.0] * 3
        self.filtre = [[], [], []]
        self.envoye = None
        self.verrou = threading.Lock()
        self.marche = True
        self.info = "pas de reglage_profil.json"
        self.rVitesse, self.rAcc, self.rJerk = 400.0, 8000.0, 0.0
        self.lisseRegul = True
        self.pwmHz = 50
        self.charger()
        self.chargerRegul()

    def chargerRegul(self):
        d = config.lire("regulation")
        self.rVitesse = float(d.get("vitesse", self.rVitesse))
        self.rAcc = float(d.get("acceleration", self.rAcc))
        self.rJerk = float(d.get("jerk", self.rJerk))
        self.lisseRegul = bool(d.get("lissage_regulation", self.lisseRegul))
        p = int(d.get("pwm_hz", self.pwmHz))
        self.pwmHz = p if p in PWM_CHOIX else 50

    def sauverRegul(self):
        config.ecrire("regulation", {"vitesse": self.rVitesse, "acceleration": self.rAcc,
                                     "jerk": self.rJerk, "lissage_regulation": self.lisseRegul,
                                     "pwm_hz": self.pwmHz})

    def infoRegul(self):
        if not self.lisseRegul:
            return "régulation : envoi direct (sans lissage)"
        return f"régulation : {self.rVitesse:g} °/s · {self.rAcc:g} °/s²" + (
            f" · {self.rJerk:g} °/s³" if self.rJerk > 0 else "")

    def charger(self):
        d = config.lire("profil")
        if not d:
            self.actif = False
            return
        self.vitesse = float(d.get("vitesse", self.vitesse))
        self.acc = float(d.get("acceleration", self.acc))
        self.jerk = float(d.get("jerk", self.jerk))
        self.actif = bool(d.get("actif", True))
        self.info = f"{self.vitesse:g} °/s · {self.acc:g} °/s² · {self.jerk:g} °/s³"
        print("Profil servos chargé :", self.info)

    def _params(self):
        if self.s.enRegul:
            return self.rVitesse, self.rAcc, self.rJerk
        return self.vitesse, self.acc, self.jerk

    def _applique(self):
        if not self.actif:
            return False
        return self.lisseRegul if self.s.enRegul else True

    def _synchro(self, angles):
        self.cible = list(angles)
        self.brut = list(angles)
        self.sortie = list(angles)
        self.vit = [0.0] * 3
        self.filtre = [[], [], []]

    def activer(self, oui):
        with self.verrou:
            self._synchro(self.sortie)
            self.actif = bool(oui)

    def regler(self, lisseRegul):
        with self.verrou:
            self._synchro(self.sortie)
            self.lisseRegul = bool(lisseRegul)
        self.sauverRegul()

    def forcer(self, angles):
        with self.verrou:
            self._synchro([float(a) for a in angles])
            self.envoye = None

    def consigne(self, angles):
        if self.s.banc:
            return                       # le banc de test commande les servos
        angles = [float(a) for a in angles]
        with self.verrou:
            if self._applique():
                self.cible = angles
                return
            self._synchro(angles)
            if self.s.saut.t0 is not None:
                return                   # le fil 100 Hz envoie (base + saut)
        self.s.envoyerTriplet(angles)

    def _tj(self):
        _v, acc, jerk = self._params()
        return min(acc / jerk, 2.0) if acc > 0 and jerk > 0 else 0.0

    def _pas(self, i, dt):
        vitesse, acc, _j = self._params()
        err = self.cible[i] - self.brut[i]
        if abs(err) < 1e-6:
            self.brut[i], self.vit[i] = self.cible[i], 0.0
            return
        if acc <= 0:
            self.brut[i] += max(-vitesse * dt, min(vitesse * dt, err))
            return
        adt = acc * dt
        vF = adt * (-0.5 + sqrt(0.25 + 2 * abs(err) / (adt * dt)))
        vV = _sgn(err) * min(vitesse, vF)
        v = self.vit[i] + max(-adt, min(adt, vV - self.vit[i]))
        nouv = self.brut[i] + v * dt
        if _sgn(self.cible[i] - nouv) != _sgn(err):
            if abs(v) <= adt * 1.5:
                nouv, v = self.cible[i], 0.0
            else:
                nouv = self.cible[i]
        self.brut[i], self.vit[i] = nouv, v

    def _lisser(self, i, now):
        tj = self._tj()
        f = self.filtre[i]
        f.append((now, self.brut[i]))
        if tj <= 0.025:
            del f[:-1]
            return self.brut[i]
        t0 = now - tj
        k = 0
        while k + 1 < len(f) and f[k + 1][0] <= t0:
            k += 1
        del f[:k]
        if len(f) == 1:
            return f[0][1]
        surf, debut = 0.0, max(t0, f[0][0])
        if f[0][0] > t0:
            surf += f[0][1] * (f[0][0] - t0)
        for (ta, pa), (tb, pb) in zip(f, f[1:]):
            if tb <= debut:
                continue
            xa = max(ta, debut)
            pxa = pa + (pb - pa) * (xa - ta) / (tb - ta) if tb > ta else pb
            surf += (pxa + pb) / 2 * (tb - xa)
        return surf / tj

    def boucle(self):
        tPrec = prochain = time.monotonic()
        saut = self.s.saut
        while self.marche:
            prochain += self.PERIODE
            att = prochain - time.monotonic()
            if att > 0:
                time.sleep(att)
            else:
                prochain = time.monotonic()
            now = time.monotonic()
            dt = max(1e-3, min(now - tPrec, 0.1))
            tPrec = now
            if self.s.banc:
                continue
            with self.verrou:
                pv = saut.prevu
                if pv is not None and now >= pv:
                    saut.gainActif = min(1.0, max(0.0, saut.gain))
                    saut.impActif = saut.impMax
                    saut.t0 = saut.dernier = pv
                    saut.prevu = None
                off = saut.offset(now)
                if self._applique():
                    for i in range(3):
                        self._pas(i, dt)
                        self.sortie[i] = self._lisser(i, now)
                    base = self.sortie
                elif off is None:
                    continue
                else:
                    base = self.cible
                if off:
                    trip = tuple(round(min(SAUT_ANGLE_MAX, max(SERVO_MIN, a + off)), 2) for a in base)
                else:
                    trip = tuple(round(a, 2) for a in base)
            if trip != self.envoye and self.s.connecte:
                try:
                    self.s.envoyerTriplet(trip)
                    self.envoye = trip
                except Exception as e:
                    print("Profil servos : envoi impossible :", e)
                    time.sleep(0.2)


# ======================================================================================
class Servos:
    """Point d'entrée unique vers les servos."""

    def __init__(self, cinematique):
        self.cin = cinematique
        self.liaison = LiaisonSerie()
        self.jeu = CompensationJeu()
        self.saut = Saut()
        self.cmd = [45.0, 45.0, 45.0]           # derniers angles demandés (avant jeu/offset)
        self.enRegul = False                    # régulation en marche (profil léger)
        self.banc = False                       # banc de test ouvert : rien n'est envoyé
        self.offsets = [0.0, 0.0, 0.0]
        d = config.lire("offsets")
        if d:
            self.offsets = [float(d.get(k, 0.0)) for k in "ABC"]
            print("Offsets chargés : " + " ".join(f"{k}={v:+.1f}" for k, v in zip("ABC", self.offsets)))
        self.pwmConfirme = None
        self.stats = ""
        self.courants = [float("nan")] * 3
        self._tCourant = 0.0
        self.surReponse = None                  # rappel (ligne) pour l'interface
        self.accel = None                       # Accelerometre (v65), branché par la Boucle
        self.profil = ProfilServos(self)
        threading.Thread(target=self.profil.boucle, daemon=True).start()

    @property
    def connecte(self):
        return self.liaison.connecte

    # --- envois ---------------------------------------------------------------------
    def envoyerTriplet(self, angles):
        angles = self.jeu.appliquer(angles)
        self.liaison.ecrire("({:.2f},{:.2f},{:.2f})".format(*angles))

    def consigne(self, angles):
        """Tous les envois d'angles passent par ici (profil ou direct)."""
        self.profil.consigne(angles)

    def commander(self, angles):
        """Consigne + mémorisation (graphiques, CSV)."""
        self.consigne(angles)
        self.cmd[:] = list(angles)

    def plat(self):
        self.commander(self.cin.plat)

    def ranger(self):
        self.liaison.ecrire("descendreBras")
        self.profil.forcer((5, 5, 3))           # position de repos du firmware
        self.jeu.reinit()

    def envoyerOffset(self, i):
        self.liaison.ecrire(f"o{'ABC'[i]} {self.offsets[i]:.1f}")

    def envoyerTousOffsets(self):
        for i in range(3):
            self.envoyerOffset(i)
            time.sleep(0.02)

    def sauverOffsets(self):
        config.ecrire("offsets", {k: self.offsets[i] for i, k in enumerate("ABC")})

    def reglerOffset(self, i, valeur):
        self.offsets[i] = round(max(-OFFSET_MAX, min(OFFSET_MAX, float(valeur))), 1)
        if self.connecte:
            self.envoyerOffset(i)
        self.sauverOffsets()

    def envoyerPwm(self):
        self.pwmConfirme = None
        if self.connecte:
            self.liaison.ecrire(f"f {self.profil.pwmHz}")

    def connecter(self):
        ok, msg = self.liaison.connecter()
        if ok:
            self.envoyerTousOffsets()
            self.envoyerPwm()
            self.envoyerAccel()
        return ok, msg

    def envoyerAccel(self):
        """Démarre / arrête l'envoi des mesures de l'accéléromètre (firmware v3)."""
        a = self.accel
        if a is None or not self.connecte:
            return
        time.sleep(0.02)
        self.liaison.ecrire(f"a 1 {a.periodeMs}" if a.actif else "a 0")

    # --- réception --------------------------------------------------------------------
    def lire(self):
        for l in self.liaison.lignes():
            if l.startswith("a ") and self.accel is not None:
                self.accel.recevoir(l)           # mesures ADXL335 : 100 par seconde
                continue
            if l.startswith("ACC "):
                if self.accel is not None:
                    self.accel.firmware = True
                print("Arduino :", l)
            elif l.startswith("Commande non reconnue : a"):
                if self.accel is not None:
                    self.accel.firmware = False
                print("Arduino : firmware sans accéléromètre (téléverser arduino3servoTest_v3)")
            elif l.startswith("Accelerometre :"):
                print("Arduino :", l)
            elif l.startswith("PWM = "):
                try:
                    self.pwmConfirme = int(l.split("=")[1].split()[0])
                except (ValueError, IndexError):
                    pass
                print("Arduino :", l)
            elif l.startswith("triplets"):
                print("Arduino stats :", l)
                self.stats = l.replace(" | ", "\n")
            elif l.startswith(("Frequence hors", "Commande non reconnue : f",
                               "(a,b,c) invalide", "(a,b,c) hors")):
                print("Arduino :", l)
            elif l[:2] in ("I:", "I "):
                try:
                    v = [float(q) for q in l[2:].replace(";", ",").split(",")[:3]]
                    if len(v) == 3:
                        self.courants[:] = v
                        self._tCourant = time.time()
                except ValueError:
                    pass
            else:
                continue
            if self.surReponse is not None:
                self.surReponse(l)
        if time.time() - self._tCourant > 1.0:
            self.courants[:] = [float("nan")] * 3

    def arreter(self):
        self.profil.marche = False
