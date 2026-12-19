# -*- coding: utf-8 -*-
"""
balayage_servos.py — Banc de test des 3 servos du Ball Balancing PID System
---------------------------------------------------------------------------
Sur le moteur sélectionné (A, B, C ou TOUS) :

  MANUEL       : roulette de la souris = ±pas (1°, 2° ou 5°), boutons ±1/±10°,
                 "→ butée basse" / "→ butée haute" / 45°.
  AUTOMATIQUE  : aller-retour continu entre les butées, temps d'arrêt réglable
                 à chaque butée.                par une mise en position douce, puis cycle synchronisé.

Profil de mouvement : vitesse max (°/s) + accélération (°/s²) + jerk (°/s³).
Accélération 0 = vitesse constante (démarrage/arrêt brusques) ; sinon profil
trapézoïdal (rampe d'accélération, palier, freinage calculé pour s'arrêter
pile sur la cible). Jerk > 0 : l'accélération elle-même monte et descend en
rampe pendant Tj = accélération / jerk -> profil en S, sans à-coup.

Gains PID de la régulation de la balle : curseurs P / I / D, bouton
"Enregistrer" -> reglage_gains.json, relu par interface.py au lancement.

Mesure réelle de l'angle (option, voir feedback_servo_arduino.txt) :
  l'Arduino lit le potentiomètre interne de chaque servo (A0/A1/A2) et envoie
  "P:ra,rb,rc" (valeurs 0..1023) toutes les 20 ms. Après "Étalonner la
  mesure" (2 points, 30° et 70°), l'angle mesuré est tracé en pointillés.
  "Asservissement externe" : une boucle PI corrige l'angle envoyé pour que
  l'angle MESURÉ rejoigne la consigne (compense la charge, le jeu, l'erreur
  statique du servo). Correction limitée à ±CORR_MAX.

Sans Arduino : SIMULATION (servo simulé, mesure simulée, tout est testable).

Connexion : la carte est cherchée en continu en arrière-plan. Débranchée ou
réinitialisée, le programme passe en simulation puis la reprend tout seul
quand elle revient (la position courante est renvoyée aussitôt). Le port du
BOOTLOADER (« Arduino Leonardo bootloader », 2341:0036) n'est jamais ouvert,
pour ne pas perturber un téléversement. Pour téléverser un sketch sans fermer
le programme : bouton « Libérer le port », téléverser, puis « Reconnecter ».

Communication : Arduino Leonardo, 19200 bauds, trame "(angleA,angleB,angleC)\\n",
angles en degrés avec 2 décimales, ex. "(45.37,52.10,38.92)" (le firmware
arduino3servoTest.ino les accepte ; les offsets mémorisés s'ajoutent).
Fermer interface.py avant : un seul programme à la fois sur le port série.

Dépendances : pip install pyserial   (option : pip install ttkbootstrap)
Graphique   : bouton Figer (ou F), molette = zoom temps, Maj+molette = zoom
              angle, glisser = déplacer, clic droit glissé = zoom sur une zone,
              double-clic = vue initiale ; le curseur affiche les valeurs pointées.
              10 minutes d'historique gardées en mémoire.
Raccourcis  : 1/2/3/T sélection · M manuel · A auto · Espace STOP · F figer · Échap quitter
"""

import os
import json
import math
import time
import random
import bisect
import threading
import tkinter as tk
from tkinter import ttk, messagebox

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

# --- Paramètres -------------------------------------------------------------
BAUDRATE = 19200
ANGLE_MIN_SECU = 20       # butée mécanique basse (= SERVO_MIN d'interface.py)
ANGLE_MAX_SECU = 90
ANGLE_DEPART = 45
PERIODE_S = 0.010         # commande moteurs ~100 Hz, dans un fil d'exécution séparé
AFFICHAGE_MS = 66         # graphique et textes ~15 Hz, dans le fil de l'interface
FENETRE_S = 15.0          # durée visible par défaut sur le graphique
HIST_MAX_S = 600.0        # historique gardé en mémoire (zoom arrière / retour en arrière)
CORR_MAX = 10.0           # correction max de l'asservissement externe (°)
CAL_ANGLES = (30.0, 70.0) # points d'étalonnage de la mesure
CAL_ATTENTE_S = 1.5       # temps de stabilisation avant chaque mesure d'étalonnage
CAL_MOYENNE_S = 0.6       # durée de moyenne de la mesure brute
MESURE_TIMEOUT_S = 0.5    # plus de trame "P:" depuis ce temps -> mesure invalide
THEME = "darkly"
AVEC_MESURE = False       # True = cadre "Mesure et asservissement" (câblage requis,
                          # voir feedback_servo_arduino.txt)

DOSSIER = os.path.dirname(os.path.abspath(__file__))
GAINS_FILE = os.path.join(DOSSIER, "reglage_gains.json")
PROFIL_FILE = os.path.join(DOSSIER, "reglage_profil.json")   # relu par interface.py
CALFB_FILE = os.path.join(DOSSIER, "etalonnage_mesure.json")
GAINS_DEFAUT = {"P": 5.51, "I": 0.057, "D": 3.4}

try:
    import ttkbootstrap as tb
except ImportError:
    tb = None


# Identifiants USB. Le Leonardo change d'identité selon ce qui tourne :
#   sketch     : 2341:8036 (« Arduino Leonardo »)
#   bootloader : 2341:0036 (« Arduino Leonardo bootloader »), ~8 s après un reset
# Le port du bootloader ne doit JAMAIS être ouvert ici : avrdude l'utilise pour
# flasher, et des trames "(a,b,c)" envoyées dessus corrompent le téléversement.
VID_ARDUINO = (0x2341, 0x2A03, 0x1B4F)          # Arduino LLC, Arduino SRL, SparkFun
PID_BOOTLOADER = {
    (0x2341, 0x0036), (0x2A03, 0x0036),          # Leonardo
    (0x2341, 0x0037), (0x2A03, 0x0037),          # Micro
    (0x1B4F, 0x9205), (0x1B4F, 0x9207),          # Pro Micro 5 V / 3,3 V
}
RECHERCHE_S = 1.0         # intervalle de recherche de la carte quand elle est absente
STABLE_S = 1.0            # le port doit rester présent ce temps avant d'être ouvert


def _est_bootloader(p):
    if (p.vid, p.pid) in PID_BOOTLOADER:
        return True
    return "bootloader" in (p.description or "").lower()


def trouver_port_leonardo():
    """Port série du SKETCH Arduino (jamais celui du bootloader), ou None.
    Priorité : identifiant USB Arduino, puis nom « Arduino »/« Leonardo »,
    puis port série USB générique."""
    if serial is None:
        return None
    meilleur, prio = None, 99
    for p in serial.tools.list_ports.comports():
        if _est_bootloader(p):
            continue
        desc = (p.description or "").lower()
        manuf = (p.manufacturer or "").lower()
        if p.vid in VID_ARDUINO:
            q = 0
        elif "leonardo" in desc or "arduino" in desc or "arduino" in manuf:
            q = 1
        elif "usb serial" in desc or "série usb" in desc or "serie usb" in desc:
            q = 2
        else:
            continue
        if q < prio:
            meilleur, prio = p.device, q
    return meilleur


def _sousVerrou(methode):
    """Les actions de l'interface qui modifient l'état du mouvement attendent la
    fin du pas de commande en cours (pas de mélange entre les deux fils)."""
    def f(self, *a, **k):
        with self.verrou:
            return methode(self, *a, **k)
    f.__name__ = methode.__name__
    return f


def _signe(x):
    return 1.0 if x > 0 else -1.0 if x < 0 else 0.0


class Balayage:
    def __init__(self, root):
        self.root = root
        root.title("Servos — banc de test, profil, PID, mesure")
        root.geometry("+40+30")

        if tb is not None:
            c = tb.Style().colors
            self.C = dict(bg=c.bg, fg=c.fg, muted="#9aa3ab", info=c.info, success=c.success,
                          warning=c.warning, danger=c.danger, grille="#33383d",
                          cadre="#5c636a", sombre=True)
            self.COUL = {"A": "#38d9a9", "B": "#f783ac", "C": "#ffd43b"}
        else:
            bg = ttk.Style().lookup("TFrame", "background") or "#f0f0f0"
            self.C = dict(bg=bg, fg="#222", muted="#666", info="#0066cc", success="#1a8a1a",
                          warning="#cc6600", danger="#cc2222", grille="#dddddd",
                          cadre="#888888", sombre=False)
            self.COUL = {"A": "#1baf7a", "B": "#d6336c", "C": "#c98500"}
        root.option_add("*Background", self.C["bg"])
        root.option_add("*Foreground", self.C["fg"])

        # --- état mouvement ---
        self.angles = [float(ANGLE_DEPART)] * 3      # consigne de position lissée (envoyée)
        self.brutPos = [float(ANGLE_DEPART)] * 3     # profil trapézoïdal avant lissage jerk
        self.vit = [0.0] * 3                         # vitesse du profil trapézoïdal (°/s)
        self.filtre = [[], [], []]                   # (t, brutPos) récents, pour le jerk
        self.cibles = [float(ANGLE_DEPART)] * 3      # cible du mode manuel
        self.cmd = [float(ANGLE_DEPART)] * 3         # angle réellement envoyé
        self.envoye = None
        self.selection = "A"
        self.mode = "manuel"                         # "manuel" / "auto" / "stop"
        self.auto = {"sens": +1, "pause_fin": 0.0, "cycles": 0}
        # aller-retour déphasé : un cycle pré-calculé p(τ), rejoué avec un retard
        # de phase par moteur ; "approche" = rejoindre les points de départ
        self.dph = {"cle": None, "p": None, "T": 0.0, "dt": 0.001, "etat": "approche",
                    "t0": 0.0, "tour": 0}
        # --- mesure ---
        self.brut = [float("nan")] * 3               # valeur ADC filtrée
        self.tMesure = 0.0
        self.mesure = [float("nan")] * 3             # angle mesuré (°)
        self.integ = [0.0] * 3
        self.corr = [0.0] * 3
        self.calFb = self._chargerCalFb()
        self.etal = None                             # état de l'étalonnage en cours
        self.simServo = [float(ANGLE_DEPART)] * 3    # servo simulé
        # --- série ---
        self.ser = None
        self.autoConnexion = True                    # False = port libéré (téléversement)
        self.etatPort = None                         # dernier état affiché (anti-répétition)
        self.bufSerie = ""
        self.tPrec = time.monotonic()
        self.periodes = []                           # durées réelles de boucle (s)
        self.verrou = threading.RLock()              # état partagé commande / interface
        self.uiq = []                                # actions Tk demandées par la commande
        self.actif = True
        self.statBoucle = ""
        self.tOrig = time.monotonic()                # t = 0 du graphique
        self.ht = []                                 # temps de l'historique
        self.hv = []                                 # (A, B, C, mesA, mesB, mesC)
        self.vue = {"duree": FENETRE_S, "fin": None, "yMin": 0.0, "yMax": 90.0}
        self.souris = None                           # position souris sur le graphique
        self.drag = None
        self.sale = True                             # graphique à redessiner

        self._ui()
        self._chargerGains()
        self._chargerProfil()
        self._bind()
        self._majBoutons()
        self.filCmd = threading.Thread(target=self._filCommande, daemon=True)
        self.filCmd.start()
        if serial is None:
            self._etatPort("sans_pyserial")
        else:
            self._etatPort("absent")
            self.filCnx = threading.Thread(target=self._filConnexion, daemon=True)
            self.filCnx.start()
        self._boucleAffichage()

    # ===== widgets utilitaires ===============================================
    def _btn(self, parent, text, cmd, style="secondary", width=None):
        kw = dict(text=text, command=cmd)
        if width:
            kw["width"] = width
        if tb is not None:
            return tb.Button(parent, bootstyle=style, **kw)
        return ttk.Button(parent, **kw)

    def _style(self, b, style):
        if tb is not None:
            b.configure(bootstyle=style)

    def _coche(self, parent, text, var, cmd=None):
        kw = dict(text=text, variable=var)
        if cmd:
            kw["command"] = cmd
        if tb is not None:
            return tb.Checkbutton(parent, bootstyle="round-toggle", **kw)
        return ttk.Checkbutton(parent, **kw)

    def _curseur(self, parent, texte, de, a, val, res, unite, fin=False, length=260):
        """Curseur : titre, valeur affichée, glissière. fin=True ajoute des
        boutons ‹ › qui avancent d'un pas de résolution (réglage précis)."""
        f = ttk.Frame(parent)
        tete = ttk.Frame(f)
        tete.pack(fill="x")
        tk.Label(tete, text=texte, font=("Segoe UI", 9)).pack(side="left")
        # valeur SAISISSABLE au clavier : cliquer, taper, Entrée (Échap = annuler)
        txt = tk.StringVar()
        lv = (tb.Entry(tete, textvariable=txt, width=7, justify="right", bootstyle="info",
                       font=("Consolas", 10, "bold")) if tb is not None
              else ttk.Entry(tete, textvariable=txt, width=7, justify="right"))
        var = tk.DoubleVar(value=val)
        dec = 0 if res >= 1 else max(0, -math.floor(math.log10(res) + 1e-9))

        def borne(v):
            return round(min(max(round(v / res) * res, de), a), dec)

        if fin:
            for t_, s_ in (("›", +1), ("‹", -1)):
                self._btn(tete, t_, lambda s_=s_: var.set(borne(var.get() + s_ * res)),
                          "light-outline", 2).pack(side="right", padx=(2, 0))
        tk.Label(tete, text=unite, fg=self.C["muted"], font=("Segoe UI", 9)).pack(side="right", padx=(2, 4))
        lv.pack(side="right")

        def saisie(_e=None):
            try:
                var.set(borne(float(txt.get().replace(",", ".").replace(unite, "").strip())))
            except (ValueError, tk.TclError):
                pass
            txt.set(f"{f.cache:.{dec}f}")
            self.root.focus_set()          # rend la molette / les raccourcis au banc

        def annuler(_e=None):
            txt.set(f"{f.cache:.{dec}f}")
            self.root.focus_set()
        for ev in ("<Return>", "<KP_Enter>"):
            lv.bind(ev, saisie)
        lv.bind("<FocusOut>", lambda e: txt.set(f"{f.cache:.{dec}f}"))
        lv.bind("<Escape>", annuler)
        # les raccourcis du banc (1/2/3, A, M, F, Espace...) ne doivent pas agir
        # pendant la frappe : on arrête la propagation vers la fenêtre
        lv.bindtags((str(lv), lv.winfo_class(), "all"))   # sans les raccourcis de la fenêtre
        kw = dict(from_=de, to=a, orient="horizontal", variable=var, length=length)
        sc = tb.Scale(f, bootstyle="info", **kw) if tb is not None else ttk.Scale(f, **kw)
        sc.pack(fill="x")

        def maj(*_):
            try:
                f.cache = borne(var.get())     # valeur lue par le fil de commande
            except (tk.TclError, ValueError):
                return
            try:
                if self.root.focus_get() is lv:
                    return                     # on est en train de taper
            except (KeyError, tk.TclError):
                pass
            txt.set(f"{f.cache:.{dec}f}")
        f.var, f.borne, f.cache = var, borne, borne(val)
        var.trace_add("write", maj)
        maj()
        return f

    @staticmethod
    def _val(curseur):
        # valeur mise en cache par le curseur (aucun appel Tk : utilisable depuis
        # le fil de commande des moteurs)
        return curseur.cache

    # ===== interface ========================================================
    def _ui(self):
        m = ttk.Frame(self.root, padding=(12, 8, 12, 10))
        m.pack(fill="both", expand=True)

        haut = ttk.Frame(m)
        haut.pack(fill="x", pady=(0, 8))
        self.lblEtat = tk.Label(haut, font=("Segoe UI", 11, "bold"), anchor="w")
        self.lblEtat.pack(side="left")
        self.btnPort = self._btn(haut, "Libérer le port", self._basculerPort,
                                 "secondary-outline", 15)
        self.btnPort.pack(side="right", padx=(8, 0))
        self.lblPort = tk.Label(haut, font=("Segoe UI", 10, "bold"))
        self.lblPort.pack(side="right")
        self.lblMes = tk.Label(haut, font=("Segoe UI", 10), fg=self.C["muted"])
        self.lblMes.pack(side="right", padx=(0, 18))
        self.lblBoucle = tk.Label(haut, font=("Consolas", 9), fg=self.C["muted"])
        self.lblBoucle.pack(side="right", padx=(0, 18))

        corps = ttk.Frame(m)
        corps.pack(fill="both", expand=True)
        gauche = ttk.Frame(corps)
        gauche.pack(side="left", fill="y", padx=(0, 12))
        droite = ttk.Frame(corps)
        droite.pack(side="left", fill="both", expand=True)

        # ---- colonne gauche : moteur, mode, butées, manuel ----
        f = ttk.Labelframe(gauche, text="Moteur", padding=(8, 4))
        f.pack(fill="x", pady=(0, 6))
        self.btnSel = {}
        for k in ("A", "B", "C", "TOUS"):
            b = self._btn(f, k, lambda k=k: self._setSelection(k), width=6)
            b.pack(side="left", padx=(0, 4), ipady=3)
            self.btnSel[k] = b

        f = ttk.Labelframe(gauche, text="Mode", padding=(8, 4))
        f.pack(fill="x", pady=(0, 6))
        self.btnManuel = self._btn(f, "Manuel (souris)", lambda: self._setMode("manuel"))
        self.btnAuto = self._btn(f, "Aller-retour auto", lambda: self._setMode("auto"))
        self.btnStop = self._btn(f, "STOP", lambda: self._setMode("stop"), width=7)
        self.btnManuel.pack(side="left", padx=(0, 4))
        self.btnAuto.pack(side="left", padx=(0, 4))
        self.btnStop.pack(side="left")

        f = ttk.Labelframe(gauche, text="Butées et cycle", padding=(8, 4))
        f.pack(fill="x", pady=(0, 6))
        # butées au 1/10 de degré, saisissables, avec boutons ‹ › (réglage du jeu)
        self.cBas = self._curseur(f, "Butée basse", ANGLE_MIN_SECU, ANGLE_MAX_SECU, 30, 0.1, "°",
                                  fin=True)
        self.cBas.pack(fill="x", pady=1)
        self.cHaut = self._curseur(f, "Butée haute", ANGLE_MIN_SECU, ANGLE_MAX_SECU, 70, 0.1, "°",
                                   fin=True)
        self.cHaut.pack(fill="x", pady=1)
        lb = ttk.Frame(f)
        lb.pack(fill="x", pady=(2, 2))
        self._btn(lb, "basse = position", lambda: self._buteeIci("bas"),
                  "light-outline").pack(side="left", padx=(0, 4))
        self._btn(lb, "haute = position", lambda: self._buteeIci("haut"),
                  "light-outline").pack(side="left", padx=(0, 4))
        self._btn(lb, "position ±2°", lambda: self._buteeIci("autour"),
                  "light-outline").pack(side="left")
        self.cArret = self._curseur(f, "Temps d'arrêt aux butées (auto)", 0, 5, 1.0, 0.1, "s")
        self.cArret.pack(fill="x", pady=1)
        self.varDephase = tk.IntVar(value=0)
        self.dephaseOn = False
        self.varDephase.trace_add("write", lambda *_: setattr(
            self, "dephaseOn", bool(self.varDephase.get())))
        self._coche(f, "Auto déphasé : A → B → C décalés", self.varDephase,
                    self._changeDephase).pack(anchor="w", pady=(4, 0))
        self.cPhase = self._curseur(f, "Déphasage entre moteurs", 0, 360, 120, 5, "°")
        self.cPhase.pack(fill="x", pady=1)
        for c in (self.cBas, self.cHaut):
            c.var.trace_add("write", lambda *_: self._butees_coherentes())

        f = ttk.Labelframe(gauche, text="Manuel", padding=(8, 4))
        f.pack(fill="x", pady=(0, 6))
        l1 = ttk.Frame(f)
        l1.pack(fill="x", pady=2)
        tk.Label(l1, text="Pas roulette :", width=13, anchor="w").pack(side="left")
        self.pas = 1
        self.btnPas = {}
        for p in (1, 2, 5):
            b = self._btn(l1, f"{p}°", lambda p=p: self._setPas(p), width=4)
            b.pack(side="left", padx=(0, 4))
            self.btnPas[p] = b
        l2 = ttk.Frame(f)
        l2.pack(fill="x", pady=2)
        for t, d in (("−10", -10), ("−1", -1), ("+1", 1), ("+10", 10)):
            self._btn(l2, t, lambda d=d: self._pasManuel(d), "light-outline", 4).pack(
                side="left", padx=(0, 4))
        l3 = ttk.Frame(f)
        l3.pack(fill="x", pady=2)
        self._btn(l3, "→ butée basse", lambda: self._allerA("bas"), "info-outline").pack(
            side="left", padx=(0, 4))
        self._btn(l3, "→ butée haute", lambda: self._allerA("haut"), "info-outline").pack(
            side="left", padx=(0, 4))
        self._btn(l3, "45°", lambda: self._allerA(45), "light-outline", 4).pack(side="left")

        f = ttk.Frame(gauche)
        f.pack(fill="x", pady=(4, 0))
        self.lblAng = {}
        for k in "ABC":
            l = tk.Label(f, font=("Consolas", 10, "bold"), fg=self.COUL[k], justify="left",
                         anchor="w")
            l.pack(side="left", padx=(0, 10))
            self.lblAng[k] = l
        self.lblInfo = tk.Label(gauche, fg=self.C["muted"], font=("Segoe UI", 9),
                                justify="left", anchor="w")
        self.lblInfo.pack(fill="x", pady=(6, 0))
        tk.Label(gauche, fg=self.C["muted"], font=("Segoe UI", 8), justify="left",
                 text="Roulette = pas réglé (mode manuel) · 1/2/3/T sélection\n"
                      "M manuel · A auto · Espace STOP · F figer · Échap quitter").pack(anchor="w",
                                                                         pady=(6, 0))

        # ---- colonne droite : graphique + 3 cadres de réglage ----
        barre = ttk.Frame(droite)
        barre.pack(fill="x", pady=(0, 4))
        self.btnFige = self._btn(barre, "⏸ Figer", self._basculerFige, "warning", 11)
        self.btnFige.pack(side="left")
        self._btn(barre, "Zoom −", lambda: self._zoomT(1.5), "light-outline").pack(
            side="left", padx=(6, 0))
        self._btn(barre, "Zoom +", lambda: self._zoomT(1 / 1.5), "light-outline").pack(
            side="left", padx=(4, 0))
        self._btn(barre, "Ajuster Y", self._ajusterY, "light-outline").pack(
            side="left", padx=(4, 0))
        self._btn(barre, "Vue initiale", self._vueInitiale, "info-outline").pack(
            side="left", padx=(4, 0))
        self.lblVue = tk.Label(barre, fg=self.C["muted"], font=("Consolas", 8))
        self.lblVue.pack(side="right")
        self.GW, self.GH = 700, 330
        self.cv = tk.Canvas(droite, width=self.GW, height=self.GH, bg=self.C["bg"],
                            highlightthickness=0, cursor="crosshair")
        self.cv.pack()
        tk.Label(droite, fg=self.C["muted"], font=("Segoe UI", 8), anchor="w",
                 justify="left", wraplength=self.GW,
                 text="Molette : zoom temps · Maj+molette : zoom angle · glisser : déplacer · "
                      "clic droit glissé : zoom sur zone · double-clic : vue initiale · "
                      "F : figer").pack(fill="x")
        leg = ttk.Frame(droite)
        leg.pack(anchor="e")
        for k in "ABC":
            tk.Label(leg, text=f"━━ {k}", fg=self.COUL[k], font=("Segoe UI", 9, "bold")).pack(
                side="left", padx=6)
        tk.Label(leg, text=("━━ consigne   ┅┅ mesuré   ┄┄ butées" if AVEC_MESURE
                            else "┄┄ butées"), fg=self.C["muted"],
                 font=("Segoe UI", 9)).pack(side="left", padx=6)

        bas = ttk.Frame(droite)
        bas.pack(fill="x", pady=(6, 0))
        for i in range(3):
            bas.columnconfigure(i, weight=1, uniform="r")

        # profil
        f = ttk.Labelframe(bas, text="Profil de mouvement", padding=(8, 4))
        f.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        self.cVit = self._curseur(f, "Vitesse max", 1, 300, 60, 1, "°/s", length=200)
        self.cVit.pack(fill="x", pady=1)
        self.cAcc = self._curseur(f, "Accélération (0 = sans rampe)", 0, 2000, 300, 10,
                                  "°/s²", length=200)
        self.cAcc.pack(fill="x", pady=1)
        self.cJerk = self._curseur(f, "Jerk (0 = sans arrondi)", 0, 20000, 3000, 100,
                                   "°/s³", length=200)
        self.cJerk.pack(fill="x", pady=1)
        self.lblProfil = tk.Label(f, fg=self.C["muted"], font=("Segoe UI", 8),
                                  justify="left", anchor="w", wraplength=210)
        self.lblProfil.pack(fill="x", pady=(4, 0))
        lp = ttk.Frame(f)
        lp.pack(fill="x", pady=(6, 0))
        self._btn(lp, "Enregistrer pour interface.py", self._sauverProfil, "success").pack(
            side="left")
        self.lblProfilFichier = tk.Label(f, fg=self.C["muted"], font=("Segoe UI", 8),
                                         justify="left", anchor="w", wraplength=210)
        self.lblProfilFichier.pack(fill="x", pady=(4, 0))

        # gains PID
        f = ttk.Labelframe(bas, text="Gains PID de la balle", padding=(8, 4))
        f.grid(row=0, column=1, sticky="nsew", padx=6)
        self.cP = self._curseur(f, "P", 0, 30, GAINS_DEFAUT["P"], 0.01, "", True, 200)
        self.cP.pack(fill="x", pady=1)
        self.cI = self._curseur(f, "I", 0, 1, GAINS_DEFAUT["I"], 0.001, "", True, 200)
        self.cI.pack(fill="x", pady=1)
        self.cD = self._curseur(f, "D", 0, 10, GAINS_DEFAUT["D"], 0.01, "", True, 200)
        self.cD.pack(fill="x", pady=1)
        lg = ttk.Frame(f)
        lg.pack(fill="x", pady=(4, 0))
        self._btn(lg, "Enregistrer", self._sauverGains, "success").pack(side="left")
        self._btn(lg, "Défaut", self._gainsDefaut, "light-outline").pack(side="left", padx=4)
        self._btn(lg, "Relire", self._chargerGains, "light-outline").pack(side="left")
        self.lblGains = tk.Label(f, fg=self.C["muted"], font=("Segoe UI", 8),
                                 justify="left", anchor="w", wraplength=210,
                                 text="Utilisés par interface.py au prochain lancement.")
        self.lblGains.pack(fill="x", pady=(4, 0))

        # mesure / asservissement (créé même masqué : la logique reste en place)
        f = ttk.Labelframe(bas, text="Mesure et asservissement", padding=(8, 4))
        if AVEC_MESURE:
            f.grid(row=0, column=2, sticky="nsew", padx=(6, 0))
        else:
            bas.columnconfigure(2, weight=0, uniform="")
        self.varAsserv = tk.IntVar(value=0)
        self.asservOn = False
        self.varAsserv.trace_add("write", lambda *_: setattr(
            self, "asservOn", bool(self.varAsserv.get())))
        self._coche(f, "Asservissement externe", self.varAsserv,
                    self._razAsserv).pack(anchor="w", pady=(2, 2))
        self.cKp = self._curseur(f, "Kp (correction / erreur)", 0, 2, 0.4, 0.05, "",
                                 length=200)
        self.cKp.pack(fill="x", pady=1)
        self.cKi = self._curseur(f, "Ki", 0, 10, 2.0, 0.1, "/s", length=200)
        self.cKi.pack(fill="x", pady=1)
        self.btnEtal = self._btn(f, "Étalonner la mesure (30° / 70°)", self._etalonner,
                                 "warning-outline")
        self.btnEtal.pack(fill="x", pady=(4, 0))
        self.lblEtal = tk.Label(f, fg=self.C["muted"], font=("Segoe UI", 8),
                                justify="left", anchor="w", wraplength=210)
        self.lblEtal.pack(fill="x", pady=(4, 0))

    # ===== graphique =========================================================
    # Vue : fenêtre de temps [fin − durée, fin] (fin = maintenant si en direct)
    # et plage d'angle [yMin, yMax]. Tout est redessiné à chaque image en direct,
    # seulement sur interaction quand le graphique est figé.
    X0, Y0, X1M, Y1M = 46, 10, 12, 24

    def _plage(self, now):
        v = self.vue
        fin = (now - self.tOrig) if v["fin"] is None else v["fin"]
        return fin - v["duree"], fin

    def _x(self, t, t0, t1):
        return self.X0 + (t - t0) / (t1 - t0) * (self.GW - self.X0 - self.X1M)

    def _tDeX(self, x, t0, t1):
        return t0 + (x - self.X0) / (self.GW - self.X0 - self.X1M) * (t1 - t0)

    def _y(self, a):
        v = self.vue
        h = self.GH - self.Y0 - self.Y1M
        return self.Y0 + h - (a - v["yMin"]) / (v["yMax"] - v["yMin"]) * h

    def _aDeY(self, y):
        v = self.vue
        h = self.GH - self.Y0 - self.Y1M
        return v["yMin"] + (self.Y0 + h - y) / h * (v["yMax"] - v["yMin"])

    @staticmethod
    def _pasJoli(etendue, nMax):
        for p in (0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 15, 20, 30, 60, 120, 300):
            if etendue / p <= nMax:
                return p
        return 600

    def _dansZone(self, x, y):
        return self.X0 <= x <= self.GW - self.X1M and self.Y0 <= y <= self.GH - self.Y1M

    def _instantane(self, t0, t1):
        """Copie (sous verrou, très courte) de la partie visible de l'historique :
        le dessin travaille ensuite sur cette copie sans bloquer la commande."""
        with self.verrou:
            i0 = max(0, bisect.bisect_left(self.ht, t0) - 1)
            i1 = min(len(self.ht), bisect.bisect_right(self.ht, t1) + 1)
            return self.ht[i0:i1], self.hv[i0:i1]

    def _tracer(self, now):
        cv = self.cv
        cv.delete("all")
        t0, t1 = self._plage(now)
        ht, hv = self._instantane(t0, t1)
        xd, xf = self.X0, self.GW - self.X1M
        yh, yb = self.Y0, self.GH - self.Y1M
        v = self.vue
        mute, grille = self.C["muted"], self.C["grille"]

        # zone interdite + grille
        yS = self._y(ANGLE_MIN_SECU)
        if yS > yh:
            cv.create_rectangle(xd, max(yS, yh), xf, yb,
                                fill="#3b2226" if self.C["sombre"] else "#f8dede", outline="")
        pa = self._pasJoli(v["yMax"] - v["yMin"], 10)
        a = math.ceil(v["yMin"] / pa) * pa
        while a <= v["yMax"] + 1e-9:
            cv.create_line(xd, self._y(a), xf, self._y(a), fill=grille)
            a += pa
        pt = self._pasJoli(t1 - t0, 8)
        t = math.ceil(t0 / pt) * pt
        while t <= t1 + 1e-9:
            x = self._x(t, t0, t1)
            cv.create_line(x, yh, x, yb, fill=grille)
            t += pt
        for bv in (self._val(self.cBas), self._val(self.cHaut)):
            cv.create_line(xd, self._y(bv), xf, self._y(bv), fill=mute, dash=(4, 4))

        # courbes : seulement la partie visible, sous-échantillonnée si dense
        if len(ht) >= 2:
            i0, i1 = 0, len(ht)
            pas_ = max(1, (i1 - i0) // (xf - xd))
            idx = list(range(i0, i1, pas_))
            if idx and idx[-1] != i1 - 1:
                idx.append(i1 - 1)
            if len(idx) >= 2:
                xs = [self._x(ht[j], t0, t1) for j in idx]
                for i, k in enumerate("ABC"):
                    pts = []
                    for x, j in zip(xs, idx):
                        pts += (x, self._y(hv[j][i]))
                    cv.create_line(*pts, fill=self.COUL[k], width=2)
                    seg = []
                    for x, j in zip(xs, idx):
                        m = hv[j][3 + i]
                        if m == m:
                            seg += (x, self._y(m))
                        else:
                            if len(seg) >= 4:
                                cv.create_line(*seg, fill=self.COUL[k], dash=(3, 3))
                            seg = []
                    if len(seg) >= 4:
                        cv.create_line(*seg, fill=self.COUL[k], dash=(3, 3))

        # masques hors zone (le canvas ne découpe pas les tracés), puis axes
        bg = self.C["bg"]
        cv.create_rectangle(0, 0, self.GW, yh, fill=bg, outline="")
        cv.create_rectangle(0, yb, self.GW, self.GH, fill=bg, outline="")
        cv.create_rectangle(0, 0, xd, self.GH, fill=bg, outline="")
        cv.create_rectangle(xf, 0, self.GW, self.GH, fill=bg, outline="")
        cv.create_rectangle(xd, yh, xf, yb, outline=self.C["cadre"])
        dec = 0 if pa >= 1 else (1 if pa >= 0.1 else 2)
        a = math.ceil(v["yMin"] / pa) * pa
        while a <= v["yMax"] + 1e-9:
            cv.create_text(xd - 6, self._y(a), text=f"{a:.{dec}f}°", anchor="e", fill=mute,
                           font=("Segoe UI", 8))
            a += pa
        dect = 0 if pt >= 1 else (1 if pt >= 0.1 else 2)
        t = math.ceil(t0 / pt) * pt
        while t <= t1 + 1e-9:
            cv.create_text(self._x(t, t0, t1), yb + 4, anchor="n", fill=mute,
                           font=("Segoe UI", 8), text=f"{t:.{dect}f} s")
            t += pt
        if yS > yh and yS < yb:
            cv.create_text(xd + 4, yS + 3, anchor="nw", fill=self.C["danger"],
                           font=("Segoe UI", 8), text=f"zone interdite < {ANGLE_MIN_SECU}°")

        # rectangle de zoom en cours
        if self.drag and self.drag["type"] == "zone":
            cv.create_rectangle(self.drag["x0"], self.drag["y0"], self.drag["x"],
                                self.drag["y"], outline=self.C["info"], dash=(4, 2))

        # curseur de lecture : valeurs à l'instant pointé
        if self.souris and self._dansZone(*self.souris) and len(ht) >= 2 and not \
                (self.drag and self.drag["type"] == "zone"):
            xm, ym = self.souris
            tm = self._tDeX(xm, t0, t1)
            j = bisect.bisect_left(ht, tm)
            j = min(max(j, 0), len(ht) - 1)
            if j > 0 and abs(ht[j - 1] - tm) < abs(ht[j] - tm):
                j -= 1
            if t0 <= ht[j] <= t1:
                xj = self._x(ht[j], t0, t1)
                cv.create_line(xj, yh, xj, yb, fill=mute, dash=(2, 2))
                for i in range(3):
                    cv.create_oval(xj - 3, self._y(hv[j][i]) - 3, xj + 3,
                                   self._y(hv[j][i]) + 3, outline=self.COUL["ABC"[i]])
                txt = f"t = {ht[j]:.2f} s   curseur {self._aDeY(ym):.1f}°"
                vals = "   ".join(f"{k} {hv[j][i]:.2f}°" for i, k in enumerate("ABC"))
                tx = xd + 8
                cv.create_rectangle(tx - 4, yh + 4, tx + 300, yh + 40, fill=bg,
                                    outline=self.C["cadre"])
                cv.create_text(tx, yh + 8, anchor="nw", fill=self.C["fg"],
                               font=("Consolas", 9), text=txt)
                cv.create_text(tx, yh + 23, anchor="nw", fill=self.C["fg"],
                               font=("Consolas", 9, "bold"), text=vals)

        fige = v["fin"] is not None
        self.lblVue.config(text=f"{'FIGÉ' if fige else 'direct'} {v['duree']:.3g} s · "
                                f"{v['yMin']:.0f}–{v['yMax']:.0f}°",
                           fg=self.C["warning"] if fige else self.C["muted"])
        self.sale = False

    # ----- commandes de vue -------------------------------------------------
    def _maintenant(self):
        return time.monotonic() - self.tOrig

    def _figer(self, oui):
        v = self.vue
        if oui and v["fin"] is None:
            v["fin"] = self._maintenant()
        elif not oui:
            v["fin"] = None
        self.btnFige.config(text="▶ Reprendre" if oui else "⏸ Figer")
        self._style(self.btnFige, "success" if oui else "warning")
        self.sale = True

    def _basculerFige(self):
        self._figer(self.vue["fin"] is None)

    def _zoomT(self, f, tCentre=None):
        v = self.vue
        nouv = min(max(v["duree"] * f, 0.05), HIST_MAX_S)
        if v["fin"] is not None and tCentre is not None:
            # garde l'instant pointé à la même place à l'écran
            v["fin"] = tCentre + (v["fin"] - tCentre) * nouv / v["duree"]
        v["duree"] = nouv
        self.sale = True

    def _zoomY(self, f, aCentre=None):
        v = self.vue
        if aCentre is None:
            aCentre = (v["yMin"] + v["yMax"]) / 2
        e = min(max((v["yMax"] - v["yMin"]) * f, 0.2), 120)
        r = (aCentre - v["yMin"]) / (v["yMax"] - v["yMin"])
        v["yMin"] = aCentre - r * e
        v["yMax"] = v["yMin"] + e
        self.sale = True

    def _ajusterY(self):
        """Plage d'angle ajustée aux courbes visibles (+10 % de marge)."""
        t0, t1 = self._plage(time.monotonic())
        _, hv = self._instantane(t0, t1)
        vals = [a for h in hv for a in h if a == a]
        if not vals:
            return
        lo, hi = min(vals), max(vals)
        marge = max((hi - lo) * 0.1, 0.5)
        self.vue["yMin"], self.vue["yMax"] = lo - marge, hi + marge
        self.sale = True

    def _vueInitiale(self):
        self.vue.update(duree=FENETRE_S, yMin=0.0, yMax=90.0)
        self._figer(False)

    def _sourisGraphe(self, event, delta):
        """Molette au-dessus du graphique : zoom (temps, ou angle avec Maj)."""
        f = 1 / 1.25 if delta > 0 else 1.25
        if event.state & 0x0001:                       # Maj enfoncée
            self._zoomY(f, self._aDeY(event.y))
        else:
            t0, t1 = self._plage(time.monotonic())
            self._zoomT(f, self._tDeX(event.x, t0, t1))

    def _cvDown(self, e, type_):
        if not self._dansZone(e.x, e.y):
            return
        self._figer(True)                              # on fige pour explorer
        v = self.vue
        self.drag = {"type": type_, "x0": e.x, "y0": e.y, "x": e.x, "y": e.y,
                     "fin": v["fin"], "yMin": v["yMin"], "yMax": v["yMax"]}

    def _cvMove(self, e):
        self.souris = (e.x, e.y)
        d = self.drag
        if d:
            d["x"], d["y"] = e.x, e.y
            if d["type"] == "pan":
                v = self.vue
                larg = self.GW - self.X0 - self.X1M
                haut = self.GH - self.Y0 - self.Y1M
                v["fin"] = d["fin"] - (e.x - d["x0"]) / larg * v["duree"]
                dy = (e.y - d["y0"]) / haut * (d["yMax"] - d["yMin"])
                v["yMin"], v["yMax"] = d["yMin"] + dy, d["yMax"] + dy
        self.sale = True

    def _cvUp(self, e):
        d = self.drag
        self.drag = None
        if d and d["type"] == "zone" and abs(e.x - d["x0"]) > 8 and abs(e.y - d["y0"]) > 8:
            t0, t1 = self._plage(time.monotonic())
            ta, tb_ = sorted((self._tDeX(d["x0"], t0, t1), self._tDeX(e.x, t0, t1)))
            aa, ab = sorted((self._aDeY(d["y0"]), self._aDeY(e.y)))
            self.vue.update(fin=tb_, duree=max(tb_ - ta, 0.05), yMin=aa,
                            yMax=max(ab, aa + 0.2))
        self.sale = True

    def _cvLeave(self, e):
        self.souris = None
        self.sale = True

    # ===== logique de mouvement ==================================================
    def _indices(self):
        return [0, 1, 2] if self.selection == "TOUS" else ["ABC".index(self.selection)]

    def _bornes(self):
        b, h = self._val(self.cBas), self._val(self.cHaut)
        return max(ANGLE_MIN_SECU, min(b, h)), min(ANGLE_MAX_SECU, max(b, h))

    def _buteeIci(self, quoi, ecart=2.0):
        """Butées à partir de la position actuelle du (premier) moteur sélectionné."""
        pos = round(self.cmd[self._indices()[0]], 1)
        if quoi == "bas":
            self.cBas.var.set(self.cBas.borne(pos))
        elif quoi == "haut":
            self.cHaut.var.set(self.cHaut.borne(pos))
        else:
            self.cHaut.var.set(self.cHaut.borne(pos + ecart))
            self.cBas.var.set(self.cBas.borne(pos - ecart))

    def _butees_coherentes(self):
        if self._val(self.cBas) > self._val(self.cHaut):
            self.cHaut.var.set(self._val(self.cBas))

    def _borne(self, a):
        b, h = self._bornes()
        return min(max(a, b), h)

    # ----- aller-retour déphasé ------------------------------------------------
    @_sousVerrou
    def _changeDephase(self):
        self.dph["cle"] = None                 # recalcul + nouvelle approche
        if self.mode == "auto":
            self._setMode("auto")

    def _cleDephase(self):
        return (self._bornes(), self._val(self.cVit), self._val(self.cAcc),
                self._val(self.cJerk), self._val(self.cArret), self._val(self.cPhase))

    def _cycle(self):
        """Un cycle complet bas -> haut -> arrêt -> bas -> arrêt, échantillonné
        à 1 ms avec le MÊME profil que le mode normal (trapèze + lissage jerk,
        ici en moyenne glissante circulaire puisque le cycle se répète)."""
        b, h = self._bornes()
        vmax, acc = self._val(self.cVit), self._val(self.cAcc)
        dt = self.dph["dt"]
        nArret = int(round(self._val(self.cArret) / dt))
        pts = []
        for depart, arrivee in ((b, h), (h, b)):
            x, v = depart, 0.0
            while True:
                err = arrivee - x
                if abs(err) < 1e-6:
                    break
                if acc <= 0:
                    x += max(-vmax * dt, min(vmax * dt, err))
                else:
                    adt = acc * dt
                    vF = adt * (-0.5 + math.sqrt(0.25 + 2 * abs(err) / (adt * dt)))
                    vV = _signe(err) * min(vmax, vF)
                    v += max(-adt, min(adt, vV - v))
                    nx = x + v * dt
                    if _signe(arrivee - nx) != _signe(err):
                        nx = arrivee
                    x = nx
                pts.append(x)
                if len(pts) > 600000:
                    break
            pts += [arrivee] * max(nArret, 1)
        n = len(pts)
        w = int(round(self._tj() / dt))
        if 1 < w < n:                          # moyenne glissante circulaire
            ext = pts[-w:] + pts
            cum = [0.0]
            for x in ext:
                cum.append(cum[-1] + x)
            pts = [(cum[k + w] - cum[k]) / w for k in range(1, n + 1)]
        return pts, n * dt

    def _pCycle(self, tau):
        p, T, dt = self.dph["p"], self.dph["T"], self.dph["dt"]
        x = (tau % T) / dt
        k = int(x)
        f = x - k
        return p[k % len(p)] * (1 - f) + p[(k + 1) % len(p)] * f

    def _retard(self, i):
        """Retard du moteur i (A = 0, B = φ, C = 2φ) en secondes de cycle."""
        return i * self._val(self.cPhase) / 360.0 * self.dph["T"]

    def _autoDephase(self, now, dt):
        """Renvoie True quand le cycle tourne (sortie déjà lissée, pas de
        lissage supplémentaire), False pendant l'approche."""
        cle = self._cleDephase()
        if cle != self.dph["cle"]:
            b, h = self._bornes()
            if h - b < 0.5:
                return False
            self.dph["p"], self.dph["T"] = self._cycle()
            self.dph.update(cle=cle, etat="approche")
        d = self.dph
        if d["etat"] == "approche":
            arrive = all([self._profil(i, self._pCycle(-self._retard(i)), dt)
                          for i in range(3)])
            if arrive:
                d.update(etat="cycle", t0=now, tour=0)
            return False
        tau = now - d["t0"]
        tour = int(tau // d["T"])
        if tour > d["tour"]:
            d["tour"] = tour
            self.auto["cycles"] += 1
        for i in range(3):
            nouv = self._pCycle(tau - self._retard(i))
            self.vit[i] = (nouv - self.brutPos[i]) / dt
            self.brutPos[i] = nouv
        return True

    def _pointArret(self, i):
        """Position où le profil s'arrête s'il freine tout de suite (pas de retour
        en arrière quand on change de mode ou de moteur en plein mouvement)."""
        acc, v = self._val(self.cAcc), self.vit[i]
        p = self.brutPos[i]
        if acc > 0 and v:
            p += _signe(v) * v * v / (2 * acc)
        return max(ANGLE_MIN_SECU, min(ANGLE_MAX_SECU, p))

    def _tj(self):
        """Durée d'arrondi des rampes = accélération / jerk (0 = pas de lissage)."""
        acc, j = self._val(self.cAcc), self._val(self.cJerk)
        return min(acc / j, 2.0) if acc > 0 and j > 0 else 0.0

    @_sousVerrou
    def _setSelection(self, k):
        if self.etal:
            return
        self.selection = k
        for i in range(3):
            self.cibles[i] = self._pointArret(i)
        if self.mode == "auto":
            self._initAuto()
        self._majBoutons()

    @_sousVerrou
    def _setMode(self, m):
        if self.etal and m != "stop":
            return
        if self.etal:
            self.etal = None
            self.lblEtal.config(text="Étalonnage annulé", fg=self.C["warning"])
            self._style(self.btnEtal, "warning-outline")
        self.mode = m
        if m == "stop":
            # arrêt immédiat là où on est (pas de rampe), lissage remis à zéro
            self.vit = [0.0] * 3
            self.brutPos = list(self.angles)
            self.filtre = [[], [], []]
        for i in range(3):
            # changement de mode : le profil freine jusqu'à son point d'arrêt
            self.cibles[i] = self._pointArret(i)
        if m == "auto":
            self._initAuto()
            self.dph["cle"] = None             # déphasé : repartir par une approche
        self._majBoutons()

    def _initAuto(self):
        idx = self._indices()
        b, h = self._bornes()
        moy = sum(self.angles[i] for i in idx) / len(idx)
        self.auto["sens"] = +1 if (h - moy) >= (moy - b) else -1
        self.auto["pause_fin"] = 0.0

    def _setPas(self, p):
        self.pas = p
        self._majBoutons()

    @_sousVerrou
    def _pasManuel(self, d):
        if self.etal:
            return
        if self.mode != "manuel":
            self._setMode("manuel")
        for i in self._indices():
            self.cibles[i] = self._borne(round(self.cibles[i]) + d)

    @_sousVerrou
    def _allerA(self, quoi):
        if self.etal:
            return
        if self.mode != "manuel":
            self._setMode("manuel")
        b, h = self._bornes()
        v = b if quoi == "bas" else h if quoi == "haut" else quoi
        for i in self._indices():
            self.cibles[i] = max(ANGLE_MIN_SECU, min(ANGLE_MAX_SECU, float(v)))

    def _majBoutons(self):
        for k, b in self.btnSel.items():
            self._style(b, {"A": "success", "B": "danger", "C": "warning", "TOUS": "primary"}[k]
                        if k == self.selection else "light-outline")
        self._style(self.btnManuel, "primary" if self.mode == "manuel" else "light-outline")
        self._style(self.btnAuto, "info" if self.mode == "auto" else "light-outline")
        self._style(self.btnStop, "danger" if self.mode == "stop" else "danger-outline")
        for p, b in self.btnPas.items():
            self._style(b, "info" if p == self.pas else "light-outline")

    def _profil(self, i, cible, dt):
        """Avance le profil trapézoïdal du moteur i vers 'cible'.
        acc = 0 : vitesse constante. Sinon trapèze : vitesse visée
        min(vmax, sqrt(2·acc·distance)) -> freinage pile à l'arrivée.
        Le lissage jerk (_lisser) est appliqué ensuite sur ce profil.
        Renvoie True quand le moteur est arrivé ET immobile (lissage compris)."""
        vmax = self._val(self.cVit)
        acc = self._val(self.cAcc)
        a = self.brutPos[i]
        err = cible - a
        fini = False
        if acc <= 0:
            pas_ = max(-vmax * dt, min(vmax * dt, err))
            self.brutPos[i] = a + pas_
            self.vit[i] = pas_ / dt if dt > 0 else 0.0
            if abs(cible - self.brutPos[i]) < 1e-6:
                self.brutPos[i], self.vit[i], fini = cible, 0.0, True
        else:
            v = self.vit[i]
            # vitesse max permettant de s'arrêter pile en freinant à 'acc', version
            # discrète (pas de dt) de sqrt(2·acc·d) : évite le coup de frein final
            adt = acc * dt
            vFrein = adt * (-0.5 + math.sqrt(0.25 + 2 * abs(err) / (adt * dt)))
            vVisee = _signe(err) * min(vmax, vFrein)
            v += max(-acc * dt, min(acc * dt, vVisee - v))
            nouv = a + v * dt
            if _signe(cible - nouv) != _signe(err) or abs(err) < 0.02:
                if abs(v) <= acc * dt * 1.5 or abs(err) < 0.02:
                    nouv, v, fini = cible, 0.0, True
                else:
                    nouv = cible
            self.brutPos[i], self.vit[i] = nouv, v
        return fini and abs(self.angles[i] - cible) < 1e-3

    def _lisser(self, i, now):
        """Limitation du jerk : moyenne glissante (pondérée dans le temps) du
        profil trapézoïdal sur Tj = acc / jerk. L'accélération ne saute plus
        d'un coup de 0 à acc : elle monte en rampe pendant Tj (jerk = acc/Tj),
        d'où un profil en S. Ajoute Tj à la durée du mouvement, sans dépassement."""
        tj = self._tj()
        f = self.filtre[i]
        f.append((now, self.brutPos[i]))
        if tj <= 0.025:
            del f[:-1]
            return self.brutPos[i]
        t0 = now - tj
        k = 0
        while k + 1 < len(f) and f[k + 1][0] <= t0:
            k += 1
        del f[:k]                          # garde un point avant le début de fenêtre
        if len(f) == 1 or f[0][0] >= now:
            return f[-1][1]
        # intégrale de la courbe (linéaire par morceaux) sur [t0, now]
        surf, debut = 0.0, max(t0, f[0][0])
        if f[0][0] > t0:                   # historique plus court que Tj
            surf += f[0][1] * (f[0][0] - t0)
        for (ta, pa), (tb_, pb) in zip(f, f[1:]):
            if tb_ <= debut:
                continue
            xa = max(ta, debut)
            pxa = pa + (pb - pa) * (xa - ta) / (tb_ - ta) if tb_ > ta else pb
            surf += (pxa + pb) / 2 * (tb_ - xa)
        return surf / tj

    # ===== boucle principale ======================================================
    def _demanderUI(self, action):
        """Depuis le fil de commande : demande une action Tk (exécutée par le fil
        de l'interface, Tk n'acceptant pas d'appels depuis un autre fil)."""
        self.uiq.append(action)

    def _filCommande(self):
        """Fil de commande : calcul du mouvement + envoi série à cadence fixe,
        indépendant du dessin du graphique (qui peut prendre des dizaines de ms)."""
        prochain = time.monotonic()
        while self.actif:
            prochain += PERIODE_S
            attente = prochain - time.monotonic()
            if attente > 0:
                time.sleep(attente)
            else:
                prochain = time.monotonic()        # retard : on se recale sans rattrapage
            try:
                with self.verrou:
                    self._tick()
            except Exception as e:                  # ne jamais laisser mourir le fil
                self._demanderUI(lambda e=e: self.lblPort.config(text=f"●  Erreur commande : {e}",
                                                         fg=self.C["danger"]))
                time.sleep(0.2)

    def _tick(self):
        now = time.monotonic()
        self.periodes.append(now - self.tPrec)
        dt = max(1e-3, min(now - self.tPrec, 0.1))
        self.tPrec = now
        idx = self._indices()

        self._lireSerie(now)
        enCycle = False

        if self.etal:
            self._pasEtalonnage(now, dt)
        elif self.mode == "auto" and self.dephaseOn:
            enCycle = self._autoDephase(now, dt)
            for i in range(3):
                self.cibles[i] = self.brutPos[i]
        elif self.mode == "auto":
            b, h = self._bornes()
            if now >= self.auto["pause_fin"]:
                cible = h if self.auto["sens"] > 0 else b
                arrive = all([self._profil(i, cible, dt) for i in idx])
                if arrive:
                    self.auto["sens"] *= -1
                    self.auto["pause_fin"] = now + self._val(self.cArret)
                    if cible == b:
                        self.auto["cycles"] += 1
            for i in range(3):
                self.cibles[i] = self.brutPos[i]
        elif self.mode == "manuel":
            for i in range(3):
                self._profil(i, self.cibles[i], dt)

        for i in range(3):
            if enCycle:                       # cycle déphasé : déjà lissé
                self.filtre[i] = [(now, self.brutPos[i])]
                self.angles[i] = self.brutPos[i]
            else:
                self.angles[i] = self._lisser(i, now)
        self.angles = [max(ANGLE_MIN_SECU, min(ANGLE_MAX_SECU, a)) for a in self.angles]
        self._asservir(dt)
        self._envoyer()
        self._simuler(dt)

        self.ht.append(now - self.tOrig)
        self.hv.append((*self.angles, *self.mesure))
        if self.ht[-1] - self.ht[0] > HIST_MAX_S * 1.1:    # purge par paquets
            k = bisect.bisect_left(self.ht, self.ht[-1] - HIST_MAX_S)
            del self.ht[:k], self.hv[:k]

    def _boucleAffichage(self):
        """Fil de l'interface : graphique, textes, actions Tk en attente."""
        if not self.actif:
            return
        while self.uiq:
            try:
                self.uiq.pop(0)()
            except Exception:
                pass
        now = time.monotonic()
        if self.vue["fin"] is None or self.sale:
            self._tracer(now)
        self._majTextes(now)
        self._majStatBoucle()
        self.root.after(AFFICHAGE_MS, self._boucleAffichage)

    def _majStatBoucle(self):
        """Période réelle entre deux envois (moyenne / max sur ~2 s). Si le max
        dépasse ~40 ms, le PC n'envoie pas assez régulièrement -> à-coups."""
        p = self.periodes[-200:]
        self.periodes = p
        if len(p) < 10:
            return
        moy, pmax = 1000 * sum(p) / len(p), 1000 * max(p)
        col = (self.C["success"] if pmax < 30 else
               self.C["warning"] if pmax < 60 else self.C["danger"])
        self.lblBoucle.config(text=f"boucle {moy:4.1f} ms (max {pmax:3.0f})", fg=col)

    # ===== mesure / asservissement ==================================================
    def _lireSerie(self, now):
        if self.ser is not None:
            try:
                n = self.ser.in_waiting
                if n:
                    self.bufSerie += self.ser.read(n).decode("ascii", "ignore")
            except Exception as e:                  # carte débranchée ou réinitialisée
                self._perteConnexion(e)
            *lignes, self.bufSerie = self.bufSerie.split("\n")
            self.bufSerie = self.bufSerie[-200:]
            for l in lignes:
                l = l.strip()
                if AVEC_MESURE and l.startswith("P:"):
                    try:
                        v = [float(q) for q in l[2:].split(",")[:3]]
                    except ValueError:
                        continue
                    if len(v) == 3:
                        self._nouvelleMesure(v, now)
        if now - self.tMesure > MESURE_TIMEOUT_S:
            self.brut = [float("nan")] * 3
        for i, k in enumerate("ABC"):
            cal = self.calFb.get(k)
            r = self.brut[i]
            if cal and r == r and cal[1] != cal[0]:
                self.mesure[i] = CAL_ANGLES[0] + (r - cal[0]) * \
                    (CAL_ANGLES[1] - CAL_ANGLES[0]) / (cal[1] - cal[0])
            else:
                self.mesure[i] = float("nan")

    def _nouvelleMesure(self, v, now):
        for i in range(3):
            b = self.brut[i]
            self.brut[i] = v[i] if b != b else 0.6 * b + 0.4 * v[i]   # petit filtrage
        self.tMesure = now
        if self.etal and self.etal["phase"] == "moyenne":
            self.etal["acc"].append(list(v))

    def _razAsserv(self):
        self.integ = [0.0] * 3
        self.corr = [0.0] * 3

    def _asservir(self, dt):
        """cmd = consigne + Kp·e + Ki·∫e, e = consigne − mesure (borné ±CORR_MAX)."""
        actif = self.asservOn and not self.etal
        kp, ki = self._val(self.cKp), self._val(self.cKi)
        for i in range(3):
            m = self.mesure[i]
            if actif and m == m:
                e = self.angles[i] - m
                # intégrale seulement quand la consigne est immobile : pendant le
                # mouvement, l'écart vient surtout du retard du servo, pas d'une
                # erreur statique -> l'intégrer ferait dépasser en fin de course
                if ki > 0 and abs(self.vit[i]) < 1e-3 and \
                        abs(self.angles[i] - self.brutPos[i]) < 1e-3:
                    self.integ[i] += e * dt
                    lim = CORR_MAX / ki
                    self.integ[i] = max(-lim, min(lim, self.integ[i]))   # anti-emballement
                c = kp * e + ki * self.integ[i]
                self.corr[i] = max(-CORR_MAX, min(CORR_MAX, c))
            else:
                self.integ[i] = 0.0
                self.corr[i] = 0.0
            self.cmd[i] = max(ANGLE_MIN_SECU, min(ANGLE_MAX_SECU,
                                                  self.angles[i] + self.corr[i]))

    def _simuler(self, dt):
        """Sans Arduino : servo simulé (1er ordre, 80 ms, vitesse max 400°/s,
        erreur statique de charge sur B) et mesure brute simulée."""
        if self.ser is not None:
            return
        if not AVEC_MESURE:
            return
        charge = (0.0, -2.5, 1.0)
        for i in range(3):
            cible = (self.envoye[i] if self.envoye else self.cmd[i]) + charge[i]
            d = (cible - self.simServo[i]) * min(1.0, dt / 0.08)
            self.simServo[i] += max(-400 * dt, min(400 * dt, d))
        raw = [round(150 + 7.5 * a + random.gauss(0, 1.5)) for a in self.simServo]
        self._nouvelleMesure(raw, time.monotonic())

    def _chargerCalFb(self):
        try:
            with open(CALFB_FILE, "r", encoding="utf-8") as f:
                d = json.load(f)
            return {k: (float(v[0]), float(v[1])) for k, v in d.items() if k in "ABC"}
        except Exception:
            return {}

    @_sousVerrou
    def _etalonner(self):
        if self.etal:
            self._setMode("stop")
            return
        if self.brut[0] != self.brut[0]:
            messagebox.showinfo(
                "Étalonnage",
                "Aucune mesure reçue (trames \"P:ra,rb,rc\").\n\n"
                "Ajouter la lecture des potentiomètres au firmware et le câblage "
                "(voir feedback_servo_arduino.txt).", parent=self.root)
            return
        idx = self._indices()
        self.etal = {"moteurs": idx, "point": 0, "phase": "aller", "t": 0.0, "acc": [],
                     "raw": {i: [None, None] for i in idx}}
        self.mode = "manuel"
        self._razAsserv()
        self._style(self.btnEtal, "danger")
        self.lblEtal.config(text="Étalonnage en cours... (bouton = annuler)",
                            fg=self.C["warning"])
        self._majBoutons()

    def _pasEtalonnage(self, now, dt):
        e = self.etal
        cible = CAL_ANGLES[e["point"]]
        if e["phase"] == "aller":
            arrive = all([self._profil(i, cible, dt) for i in e["moteurs"]])
            if arrive:
                e["phase"], e["t"] = "attente", now + CAL_ATTENTE_S
        elif e["phase"] == "attente":
            if now >= e["t"]:
                e["phase"], e["t"], e["acc"] = "moyenne", now + CAL_MOYENNE_S, []
        elif e["phase"] == "moyenne":
            if now >= e["t"]:
                if len(e["acc"]) < 5:
                    self.etal = None
                    self._demanderUI(lambda: (self.lblEtal.config(
                        text="Étalonnage raté : trop peu de mesures", fg=self.C["danger"]),
                        self._style(self.btnEtal, "warning-outline")))
                    return
                for i in e["moteurs"]:
                    e["raw"][i][e["point"]] = sum(r[i] for r in e["acc"]) / len(e["acc"])
                if e["point"] == 0:
                    e["point"], e["phase"] = 1, "aller"
                else:
                    self._finEtalonnage()
        for i in range(3):
            self.cibles[i] = self.brutPos[i]

    def _finEtalonnage(self):
        e = self.etal
        self.etal = None
        self._demanderUI(lambda: self._style(self.btnEtal, "warning-outline"))
        msg = []
        for i in e["moteurs"]:
            k = "ABC"[i]
            r0, r1 = e["raw"][i]
            if abs(r1 - r0) < 20:
                msg.append(f"{k} : écart trop faible ({r0:.0f}→{r1:.0f}), câblage ?")
                continue
            self.calFb[k] = (r0, r1)
            pente = (r1 - r0) / (CAL_ANGLES[1] - CAL_ANGLES[0])
            msg.append(f"{k} : {r0:.0f}→{r1:.0f}  ({pente:.2f} pts/°)")
        try:
            with open(CALFB_FILE, "w", encoding="utf-8") as f:
                json.dump({k: list(v) for k, v in self.calFb.items()}, f, indent=2)
        except Exception as ex:
            msg.append(f"Sauvegarde impossible : {ex}")
        self._demanderUI(lambda: self.lblEtal.config(text="Étalonné : " + " · ".join(msg),
                                             fg=self.C["success"]))

    # ===== profil -> interface.py ===================================================
    def _chargerProfil(self):
        try:
            with open(PROFIL_FILE, "r", encoding="utf-8") as f:
                d = json.load(f)
            self.cVit.var.set(d.get("vitesse", self._val(self.cVit)))
            self.cAcc.var.set(d.get("acceleration", self._val(self.cAcc)))
            self.cJerk.var.set(d.get("jerk", self._val(self.cJerk)))
            self.lblProfilFichier.config(text="Repris de reglage_profil.json")
        except FileNotFoundError:
            self.lblProfilFichier.config(text="Pas encore enregistré pour interface.py")
        except Exception as e:
            self.lblProfilFichier.config(text=f"Lecture impossible : {e}")

    def _sauverProfil(self):
        d = {"vitesse": self._val(self.cVit), "acceleration": self._val(self.cAcc),
             "jerk": self._val(self.cJerk), "actif": True}
        try:
            with open(PROFIL_FILE, "w", encoding="utf-8") as f:
                json.dump(d, f, indent=2)
            self.lblProfilFichier.config(
                text=f"Enregistré : {d['vitesse']:g} °/s · {d['acceleration']:g} °/s² · "
                     f"{d['jerk']:g} °/s³ -> relancer interface.py (ou « Relire »)",
                fg=self.C["success"])
        except Exception as e:
            self.lblProfilFichier.config(text=f"Erreur : {e}", fg=self.C["danger"])

    # ===== gains PID =============================================================
    def _chargerGains(self):
        try:
            with open(GAINS_FILE, "r", encoding="utf-8") as f:
                g = json.load(f)
            src = "reglage_gains.json"
        except FileNotFoundError:
            g, src = GAINS_DEFAUT, "valeurs par défaut (pas de reglage_gains.json)"
        except Exception as e:
            g, src = GAINS_DEFAUT, f"lecture impossible ({e})"
        self.cP.var.set(g.get("P", GAINS_DEFAUT["P"]))
        self.cI.var.set(g.get("I", GAINS_DEFAUT["I"]))
        self.cD.var.set(g.get("D", GAINS_DEFAUT["D"]))
        self.lblGains.config(text=f"Chargés : {src}. Utilisés par interface.py au "
                                  "prochain lancement.", fg=self.C["muted"])

    def _gainsDefaut(self):
        for c, k in ((self.cP, "P"), (self.cI, "I"), (self.cD, "D")):
            c.var.set(GAINS_DEFAUT[k])
        self.lblGains.config(text="Défaut affiché (pas encore enregistré)",
                             fg=self.C["warning"])

    def _sauverGains(self):
        g = {"P": self._val(self.cP), "I": self._val(self.cI), "D": self._val(self.cD)}
        try:
            with open(GAINS_FILE, "w", encoding="utf-8") as f:
                json.dump(g, f, indent=2)
            self.lblGains.config(text=f"Enregistré : P={g['P']} I={g['I']} D={g['D']}\n"
                                      "-> relancer interface.py", fg=self.C["success"])
        except Exception as e:
            self.lblGains.config(text=f"Erreur : {e}", fg=self.C["danger"])

    # ===== affichage ==============================================================
    def _majTextes(self, now):
        for i, k in enumerate("ABC"):
            m = self.mesure[i]
            if not AVEC_MESURE:
                self.lblAng[k].config(text=f"{k} {self.angles[i]:5.1f}°")
                continue
            ligne2 = f"mes {m:5.1f}°" if m == m else "mes   —  "
            if self.asservOn and m == m:
                ligne2 += f"\ncor {self.corr[i]:+5.1f}°"
            self.lblAng[k].config(text=f"{k} {self.angles[i]:5.1f}°\n{ligne2}")
        if self.etal:
            e = self.etal
            etat = (f"●  Étalonnage — point {e['point'] + 1}/2 "
                    f"({CAL_ANGLES[e['point']]:g}°) : {e['phase']}")
            col = self.C["warning"]
        elif self.mode == "auto" and self.dephaseOn:
            d = self.dph
            ph = self._val(self.cPhase)
            if d["etat"] == "approche":
                etat = f"●  Auto déphasé {ph:g}° — mise en position de départ"
            else:
                etat = (f"●  Auto déphasé {ph:g}° — cycle {d['T']:.2f} s, "
                        f"B retard {ph / 360 * d['T']:.2f} s, C {2 * ph / 360 * d['T']:.2f} s")
            col = self.C["info"]
        elif self.mode == "auto":
            if now < self.auto["pause_fin"]:
                etat = f"●  Auto — arrêt en butée ({self.auto['pause_fin'] - now:.1f} s)"
            else:
                etat = "●  Auto — " + ("montée" if self.auto["sens"] > 0 else "descente")
            col = self.C["info"]
        elif self.mode == "manuel":
            etat, col = "●  Manuel — roulette active", self.C["success"]
        else:
            etat, col = "●  STOP", self.C["danger"]
        if self.asservOn:
            etat += "   · asservi"
        self.lblEtat.config(text=etat, fg=col)

        if not AVEC_MESURE:
            self.lblMes.config(text="")
        elif self.brut[0] == self.brut[0]:
            nCal = sum(1 for k in "ABC" if k in self.calFb)
            self.lblMes.config(text=("mesure simulée" if self.ser is None else "mesure reçue")
                               + (f", {nCal}/3 étalonnés" if nCal < 3 else ""),
                               fg=self.C["info"] if nCal == 3 else self.C["warning"])
        else:
            self.lblMes.config(text="pas de mesure", fg=self.C["muted"])

        b, h = self._bornes()
        vmax, acc = self._val(self.cVit), self._val(self.cAcc)
        course = h - b
        if course > 0 and vmax > 0:
            if acc > 0:
                dAcc = vmax ** 2 / acc                  # distance accél. + freinage
                if dAcc >= course:                      # profil triangulaire
                    tAller = 2 * math.sqrt(course / acc)
                    vAtteinte = math.sqrt(course * acc)
                else:
                    tAller = course / vmax + vmax / acc
                    vAtteinte = vmax
                tj = self._tj()
                tAller += tj
                txt = (f"Rampe {vAtteinte / acc * 1000:.0f} ms · vitesse atteinte "
                       f"{vAtteinte:.0f}°/s")
                if tj > 0:
                    tAcc = vAtteinte / acc
                    accEff = acc if tj <= tAcc else vAtteinte / tj
                    txt += (f"\nArrondi en S : {tj * 1000:.0f} ms" +
                            ("" if tj <= tAcc else
                             f" (> rampe : accél. réduite à {accEff:.0f}°/s²)"))
                elif self._val(self.cJerk) > 0:
                    txt += "\nJerk inactif : rampe d'arrondi < 25 ms"
                self.lblProfil.config(text=txt)
            else:
                tAller = course / vmax
                self.lblProfil.config(text="Sans rampe : démarrage et arrêt instantanés"
                                           + ("\n(le jerk demande une accélération > 0)"
                                              if self._val(self.cJerk) > 0 else ""))
            cycle = 2 * tAller + 2 * self._val(self.cArret)
            if self.dephaseOn and self.dph["T"] > 0 and self.dph["cle"]:
                cycle = self.dph["T"]           # cycle déphasé (arrondi jerk inclus)
            self.lblInfo.config(text=f"Course {course:g}° · aller {tAller:.2f} s · cycle "
                                     f"{cycle:.2f} s\nCycles effectués : {self.auto['cycles']}")
        else:
            self.lblInfo.config(text="Course nulle : écarter les butées")
        if not self.etal and not self.lblEtal.cget("text"):
            self.lblEtal.config(text=("Étalonnage chargé (etalonnage_mesure.json)"
                                      if self.calFb else "Pas encore étalonné"))

    def _envoyer(self):
        # Le firmware accepte les décimales (toFloat) et pilote en PWM matériel
        # (~10 µs par degré, résolution 1 µs ≈ 0,1°) : on envoie au 1/100 de
        # degré, ce qui supprime l'effet "escalier" des degrés entiers.
        trip = tuple(round(a, 2) for a in self.cmd)
        if trip == self.envoye:
            return
        self.envoye = trip
        if self.ser is None:
            return
        try:
            self.ser.write(("(%.2f,%.2f,%.2f)\n" % trip).encode("ascii"))
        except Exception as e:                      # débranchée, reset, ou sketch bloqué
            self._perteConnexion(e)

    # ===== connexion série ===========================================================
    # Un fil dédié cherche la carte et ouvre le port ; le fil de commande ne fait
    # que lire/écrire et, en cas d'erreur, rend le port (_perteConnexion). Les
    # moteurs continuent donc en simulation pendant une déconnexion, et la carte
    # est reprise automatiquement dès que le port du SKETCH réapparaît.
    def _etatPort(self, etat, port=None, detail=""):
        """Met à jour l'indicateur de connexion (seulement s'il change)."""
        cle = (etat, port)
        if cle == self.etatPort:
            return
        self.etatPort = cle
        txt, col = {
            "ok":       (f"●  {port} @ {BAUDRATE}", "success"),
            "absent":   ("●  Pas d'Arduino : simulation, recherche…", "warning"),
            "attente":  (f"●  {port} détecté, stabilisation…", "info"),
            "occupe":   (f"●  {port} occupé (IDE, interface.py ?) : nouvel essai…", "warning"),
            "perdu":    ("●  Arduino déconnecté : simulation, recherche…", "danger"),
            "libere":   ("●  Port libéré : téléversement possible", "info"),
            "sans_pyserial": ("●  pyserial absent : simulation", "warning"),
        }[etat]
        if detail:
            txt += f"  ({detail})"
        self._demanderUI(lambda: self.lblPort.config(text=txt, fg=self.C[col]))

    def _perteConnexion(self, err=None):
        """Appelé sous verrou par le fil de commande quand le port ne répond plus."""
        s, self.ser = self.ser, None
        self.envoye = None                          # renvoyer la position à la reprise
        self.bufSerie = ""
        if s is not None:
            try:
                s.close()
            except Exception:
                pass
        self._etatPort("perdu")

    def _filConnexion(self):
        while self.actif:
            if self.ser is None and self.autoConnexion:
                try:
                    self._essaiConnexion()
                except Exception as e:              # ne jamais laisser mourir le fil
                    self._etatPort("absent", detail=str(e)[:40])
            time.sleep(RECHERCHE_S)

    def _essaiConnexion(self):
        port = trouver_port_leonardo()
        if port is None:
            if self.etatPort and self.etatPort[0] not in ("perdu",):
                self._etatPort("absent")
            return
        # Le port du sketch doit rester présent un moment : juste après un reset
        # ou un téléversement, la carte peut encore disparaître (boucle de reset,
        # baisse de tension) et l'ouvrir trop tôt ne sert à rien.
        self._etatPort("attente", port)
        time.sleep(STABLE_S)
        if not (self.actif and self.autoConnexion) or trouver_port_leonardo() != port:
            return
        try:
            # write_timeout : si le sketch ne lit plus le port (planté mais encore
            # visible), l'écriture échoue au lieu de bloquer le fil de commande.
            s = serial.Serial(port, BAUDRATE, timeout=0.2, write_timeout=0.5)
        except Exception:
            self._etatPort("occupe", port)
            return
        time.sleep(0.5)                             # laisse le sketch prendre la liaison
        with self.verrou:
            if not (self.actif and self.autoConnexion):
                s.close()
                return
            try:
                s.reset_input_buffer()
            except Exception:
                pass
            self.ser = s
            self.envoye = None                      # position actuelle renvoyée tout de suite
            self.bufSerie = ""
        self._etatPort("ok", port)

    def _basculerPort(self):
        """Libère le port (pour téléverser un sketch sans fermer le programme) ou
        relance la connexion automatique."""
        if self.autoConnexion:
            self.autoConnexion = False
            with self.verrou:
                s, self.ser = self.ser, None
                self.envoye = None
            if s is not None:
                try:
                    s.close()
                except Exception:
                    pass
            self.btnPort.config(text="Reconnecter")
            self._style(self.btnPort, "success")
            self._etatPort("libere")
        else:
            self.autoConnexion = True
            self.btnPort.config(text="Libérer le port")
            self._style(self.btnPort, "secondary-outline")
            self._etatPort("absent")

    # ===== événements ================================================================

    def _bind(self):
        r = self.root
        r.bind_all("<MouseWheel>", self._roulette)
        r.bind_all("<Button-4>", lambda e: self._roulette(e, +1))
        r.bind_all("<Button-5>", lambda e: self._roulette(e, -1))
        for touche, k in (("1", "A"), ("2", "B"), ("3", "C"), ("t", "TOUS"), ("T", "TOUS")):
            r.bind(touche, lambda e, k=k: self._setSelection(k))
        for touche in ("m", "M"):
            r.bind(touche, lambda e: self._setMode("manuel"))
        for touche in ("a", "A"):
            r.bind(touche, lambda e: self._setMode("auto"))
        r.bind("<space>", lambda e: self._setMode("stop"))
        for touche in ("f", "F"):
            r.bind(touche, lambda e: self._basculerFige())
        cv = self.cv
        cv.bind("<ButtonPress-1>", lambda e: self._cvDown(e, "pan"))
        cv.bind("<ButtonPress-3>", lambda e: self._cvDown(e, "zone"))
        cv.bind("<B1-Motion>", self._cvMove)
        cv.bind("<B3-Motion>", self._cvMove)
        cv.bind("<Motion>", self._cvMove)
        cv.bind("<ButtonRelease-1>", self._cvUp)
        cv.bind("<ButtonRelease-3>", self._cvUp)
        cv.bind("<Double-Button-1>", lambda e: self._vueInitiale())
        cv.bind("<Leave>", self._cvLeave)
        r.bind("<Escape>", lambda e: self._quitter())
        r.protocol("WM_DELETE_WINDOW", self._quitter)

    def _roulette(self, event, delta=None):
        if delta is None:
            delta = +1 if event.delta > 0 else -1
        # molette au-dessus du graphique = zoom (test par la position du pointeur :
        # sous Windows l'événement peut arriver au widget qui a le focus)
        try:
            sous = self.root.winfo_containing(event.x_root, event.y_root)
        except Exception:
            sous = None
        if sous is self.cv:
            event.x = event.x_root - self.cv.winfo_rootx()
            event.y = event.y_root - self.cv.winfo_rooty()
            self._sourisGraphe(event, delta)
            return
        if self.mode != "manuel":
            return
        self._pasManuel(delta * self.pas)

    def _quitter(self):
        self.actif = False
        try:
            self.filCmd.join(timeout=0.5)
        except Exception:
            pass
        _minuteur_windows(False)
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.root.destroy()


def _minuteur_windows(actif):
    """Windows cadence par défaut ses minuteurs à 15,6 ms : after(10) tombe alors
    à 15,6 ou 31 ms au hasard. timeBeginPeriod(1) passe la résolution à 1 ms
    pendant que le programme tourne (rétabli à la sortie)."""
    if os.name != "nt":
        return
    try:
        import ctypes
        f = ctypes.windll.winmm.timeBeginPeriod if actif else ctypes.windll.winmm.timeEndPeriod
        f(1)
    except Exception:
        pass


if __name__ == "__main__":
    _minuteur_windows(True)
    root = tb.Window(themename=THEME) if tb is not None else tk.Tk()
    root.resizable(0, 0)
    Balayage(root)
    root.mainloop()
