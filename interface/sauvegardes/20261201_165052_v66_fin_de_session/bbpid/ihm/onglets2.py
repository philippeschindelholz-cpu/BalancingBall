# -*- coding: utf-8 -*-
"""Pages « Niveau » (accéléromètre), « Axes » (offsets à la molette, orientation des
axes caméra / plateau) et « Saut »."""
import tkinter as tk
from tkinter import ttk

from ..cinematique import SERVO_MIN
from ..servos import OFFSET_MAX
from .theme import UI, Bouton, Cadre, Coche, Curseur, Texte, styleBouton

LARG = 330
_TITRE = ("Segoe UI", 10, "bold")


# ======================================================================================
class OngletReglageFin(ttk.Frame):
    """Page « Axes ». Offsets par servo (firmware : « oA 1.5 »), utilisables pendant la régulation :
    poser la balle, observer de quel côté elle dérive, corriger le bras. Mode ANGLE :
    pilotage direct des servos, bloqué pendant la régulation. Molette = 1 cran quand
    la souris est sur cet onglet."""

    def __init__(self, parent, app):
        super().__init__(parent, padding=(8, 6))
        self.app = app
        self.sel = "TOUS"
        self.mode = "offset"
        self.pas = 0.5
        self.manuel = [45, 45, 45]
        CS = ({"A": "#38d9a9", "B": "#f783ac", "C": "#ffd43b"} if UI["sombre"]
              else {"A": "#1baf7a", "B": "#e87ba4", "C": "#c98500"})

        Texte(self, "Servo piloté par la molette :", font=_TITRE).pack(anchor="w", pady=(10, 0))
        fr = ttk.Frame(self)
        fr.pack(fill="x", pady=(4, 6))
        self.BSel = {}
        for k in ("A", "B", "C", "TOUS"):
            b = Bouton(fr, text=k, width=6, command=lambda k=k: self.choisir(k))
            b.pack(side="left", padx=(0, 6), ipady=4)
            self.BSel[k] = b
        fr = ttk.Frame(self)
        fr.pack(fill="x", pady=2)
        Texte(fr, "Molette :", font=_TITRE, width=9).pack(side="left")
        self.BOff = Bouton(fr, text="OFFSET", width=8, command=lambda: self.choisirMode("offset"))
        self.BAng = Bouton(fr, text="ANGLE", width=8, command=lambda: self.choisirMode("angle"))
        self.BOff.pack(side="left", padx=(0, 6))
        self.BAng.pack(side="left")
        fr = ttk.Frame(self)
        fr.pack(fill="x", pady=2)
        Texte(fr, "Pas offset :", font=_TITRE, width=9).pack(side="left")
        self.BPas = {}
        for v in (0.1, 0.5, 1.0):
            b = Bouton(fr, text=f"{v:.1f}°", width=6, command=lambda v=v: self.choisirPas(v))
            b.pack(side="left", padx=(0, 6))
            self.BPas[v] = b

        ttk.Separator(self).pack(fill="x", pady=8)
        fr = ttk.Frame(self)
        fr.pack(fill="x")
        self.lblOff = [tk.Label(fr, font=("Consolas", 13, "bold"), fg=CS[k]) for k in "ABC"]
        for l in self.lblOff:
            l.pack(side="left", padx=(0, 14))
        fr = ttk.Frame(self)
        fr.pack(fill="x")
        self.lblAng = [Texte(fr, "", font=("Consolas", 9), fg=UI["muted"]) for _ in range(3)]
        for l in self.lblAng:
            l.pack(side="left", padx=(0, 18))
        ttk.Separator(self).pack(fill="x", pady=8)

        fr = ttk.Frame(self)
        fr.pack(fill="x", pady=2)
        Texte(fr, "Crans :", font=_TITRE, width=9).pack(side="left")
        for t, n in (("−10", -10), ("−1", -1), ("+1", 1), ("+10", 10)):
            Bouton(fr, text=t, width=4, style="light-outline",
                   command=lambda n=n: self.pasMolette(n)).pack(side="left", padx=(0, 4))
        fr = ttk.Frame(self)
        fr.pack(fill="x", pady=2)
        Texte(fr, "Axes φ0 :", font=_TITRE, width=9).pack(side="left")
        for t, dv in (("−5°", -5), ("−1°", -1)):
            Bouton(fr, text=t, width=3, style="light-outline",
                   command=lambda v=dv: self._phi0(v)).pack(side="left", padx=(0, 3))
        # (v53 : ce libellé s'appelait lblRot, comme celui de la rotation de l'image)
        self.lblAxes = Texte(fr, "", font=("Consolas", 9), width=10, anchor="center")
        self.lblAxes.pack(side="left", padx=1)
        for t, dv in (("+1°", 1), ("+5°", 5)):
            Bouton(fr, text=t, width=3, style="light-outline",
                   command=lambda v=dv: self._phi0(v)).pack(side="left", padx=(0, 3))
        Texte(self, "φ0 : si la balle tourne en rond au lieu d'aller à la consigne", discret=True,
              petit=True).pack(anchor="w")
        fa = ttk.Frame(self)
        fa.pack(fill="x", pady=(4, 0))
        self.BAxes = Bouton(fa, text="Calibrer les axes (auto)", command=app.calibrerAxes, style="info")
        self.BAxes.pack(side="left")
        self.lblAxesCal = Texte(fa, "", discret=True, petit=True, wraplength=LARG - 170, justify="left")
        self.lblAxesCal.pack(side="left", padx=(8, 0), fill="x", expand=True)

        fr = ttk.Frame(self)
        fr.pack(fill="x", pady=(10, 4))
        fr.columnconfigure(0, weight=1)
        fr.columnconfigure(1, weight=1)
        Bouton(fr, text="Plateau à plat", command=self._plat).grid(row=0, column=0, sticky="ew", padx=(0, 3), pady=2)
        Bouton(fr, text="Servos 45°", command=self._45).grid(row=0, column=1, sticky="ew", padx=(3, 0), pady=2)
        Bouton(fr, text="Reset offsets sél.", style="warning-outline",
               command=self._resetOffsets).grid(row=1, column=0, sticky="ew", padx=(0, 3), pady=2)
        Bouton(fr, text="Renvoyer offsets", style="info-outline",
               command=self._renvoyer).grid(row=1, column=1, sticky="ew", padx=(3, 0), pady=2)
        Texte(self, discret=True, petit=True, justify="left", wraplength=LARG,
              text="Molette = 1 cran (souris sur cet onglet) · touches 1/2/3/T sélection · "
                   f"O/G mode offset/angle · offsets bornés à ±{OFFSET_MAX:g}°, sauvegardés et "
                   "renvoyés à chaque connexion.").pack(anchor="w", pady=(4, 0))
        self.lblStatut = Texte(self, "", font=("Consolas", 9), fg=UI["success"])
        self.lblStatut.pack(anchor="w", pady=(6, 0))
        self.maj()

    # -------------------------------------------------------------------------------
    def statut(self, txt, coul):
        self.lblStatut.config(text=txt, fg=coul)

    def indices(self):
        return [0, 1, 2] if self.sel == "TOUS" else ["ABC".index(self.sel)]

    def choisir(self, k):
        self.sel = k
        self.maj()

    def choisirMode(self, m):
        self.mode = m
        self.maj()

    def choisirPas(self, v):
        self.pas = v
        self.maj()

    def pasMolette(self, n):
        b = self.app.b
        s = b.servos
        if self.mode == "offset":
            if not s.connecte:
                self.statut("(Arduino non connecté — offset enregistré seulement)", UI["warning"])
            for i in self.indices():
                s.reglerOffset(i, s.offsets[i] + n * self.pas)
            if s.connecte:
                self.statut("→ " + "  ".join(f"o{'ABC'[i]} {s.offsets[i]:.1f}" for i in self.indices()),
                            UI["success"])
        else:
            if b.enMarche:
                self.statut("Mode ANGLE bloqué pendant la régulation", UI["danger"])
                return
            if not s.connecte:
                self.statut("(Arduino non connecté)", UI["danger"])
                return
            for i in self.indices():
                self.manuel[i] = max(int(SERVO_MIN), min(90, int(self.manuel[i] + n)))
            s.commander(self.manuel)
            self.statut("→ ({},{},{})".format(*self.manuel), UI["success"])
        self.maj()

    def _phi0(self, dv):
        ax = self.app.b.axes
        ax.regler(phi0=ax.phi0 + dv)
        self.app.majAxes()

    def _horsRegul(self):
        b = self.app.b
        if b.enMarche:
            self.statut("Arrêter la régulation d'abord", UI["danger"])
            return False
        if not b.servos.connecte:
            self.statut("(Arduino non connecté)", UI["danger"])
            return False
        return True

    def _plat(self):
        if self._horsRegul():
            self.app.b.servos.plat()
            self.statut("→ plateau à plat (data.txt, α = 0)", UI["success"])

    def _45(self):
        if self._horsRegul():
            self.manuel = [45, 45, 45]
            self.app.b.servos.commander(self.manuel)
            self.statut("→ (45,45,45)", UI["success"])
            self.maj()

    def _resetOffsets(self):
        s = self.app.b.servos
        for i in self.indices():
            s.reglerOffset(i, 0.0)
        self.maj()

    def _renvoyer(self):
        s = self.app.b.servos
        if s.connecte:
            s.envoyerTousOffsets()
            self.statut("offsets renvoyés", UI["success"])
        else:
            self.statut("(Arduino non connecté)", UI["danger"])

    def touche(self, e):
        k = e.keysym
        if k in ("1", "2", "3"):
            self.choisir("ABC"[int(k) - 1])
        elif k in ("t", "T"):
            self.choisir("TOUS")
        elif k in ("o", "O"):
            self.choisirMode("offset")
        elif k in ("g", "G"):
            self.choisirMode("angle")

    def maj(self):
        sty = {"A": "success", "B": "danger", "C": "warning", "TOUS": "primary"}
        for k, b in self.BSel.items():
            styleBouton(b, sty[k] if k == self.sel else "light-outline")
        styleBouton(self.BOff, "warning" if self.mode == "offset" else "light-outline")
        styleBouton(self.BAng, "primary" if self.mode == "angle" else "light-outline")
        for v, b in self.BPas.items():
            styleBouton(b, "info" if abs(v - self.pas) < 1e-9 else "light-outline")
        s = self.app.b.servos
        for i, k in enumerate("ABC"):
            self.lblOff[i].config(text=f"off{k} {s.offsets[i]:+.1f}°")
            self.lblAng[i].config(text=f"manuel {k} {self.manuel[i]:3d}°")
        ax = self.app.b.axes
        self.lblAxes.config(text=f"{ax.S:+d}×β + {ax.phi0:.0f}°")
        if hasattr(self, "lblAxesCal") and not self.app.seq.get("axes"):
            self.majAxes()

    def majAxes(self, txt=None, niv=None):
        """Libellé de la calibration automatique des axes (séquence ou résultat)."""
        ax = self.app.b.axes
        self.lblAxesCal.config(text=txt or f"actuel : {ax.S:+d} × β + {ax.phi0:.0f}°",
                               fg=UI.get(niv, UI["muted"]) if niv else UI["muted"])

# ======================================================================================
class OngletNiveau(ttk.Frame):
    """Page « Niveau » : accéléromètre ADXL335 sous le plateau.
    1. sans balle : Zéro ici (plateau à niveau), Orienter, Niveau AUTO ;
    2. pendant la régulation : une correction au choix (aucune, niveau corrigé
       lentement dans les offsets, ou inclinaison asservie = cascade)."""

    def __init__(self, parent, app):
        super().__init__(parent, padding=(8, 6))
        self.app = app
        acc = app.b.accel

        f = Cadre(self, "Accéléromètre ADXL335 (sous le plateau)")
        f.pack(fill="x")
        fr = ttk.Frame(f)
        fr.pack(fill="x")
        self.varAcc = tk.IntVar(value=int(acc.actif))
        Coche(fr, "Actif", self.varAcc, command=lambda: app.accActif(bool(self.varAcc.get()))).pack(side="left")
        Bouton(fr, text="Étalonner (6 faces)…", command=app.ouvrirEtalonnageAccel,
               style="light-outline").pack(side="right")
        Bouton(fr, text="Valeurs X Y Z…", command=app.ouvrirVueAccel,
               style="info-outline").pack(side="right", padx=(0, 6))
        self.lblAcc = Texte(f, "—", font=("Consolas", 14, "bold"), fg=UI["muted"], justify="left",
                            wraplength=LARG)
        self.lblAcc.pack(anchor="w", pady=(6, 0))
        self.lblAccDet = Texte(f, "", discret=True, petit=True, justify="left", wraplength=LARG)
        self.lblAccDet.pack(anchor="w")

        f = Cadre(self, "Mise à niveau (sans balle)")
        f.pack(fill="x", pady=(8, 0))
        fr = ttk.Frame(f)
        fr.pack(fill="x")
        for c in range(3):
            fr.columnconfigure(c, weight=1, uniform="acc")
        Bouton(fr, text="1. Zéro ici", command=app.zeroAccel,
               style="secondary").grid(row=0, column=0, sticky="ew", padx=(0, 3))
        self.BOrient = Bouton(fr, text="2. Orienter", command=app.orienterAccel, style="info-outline")
        self.BOrient.grid(row=0, column=1, sticky="ew", padx=3)
        self.BNivAcc = Bouton(fr, text="3. Niveau AUTO", command=app.niveauAccel, style="success")
        self.BNivAcc.grid(row=0, column=2, sticky="ew", padx=(3, 0))
        self.lblAccStatut = Texte(f, "", font=("Consolas", 9), justify="left", wraplength=LARG,
                                  fg=UI["muted"])
        self.lblAccStatut.pack(anchor="w", pady=(4, 0))
        Texte(f, "1. plateau réglé à niveau (niveau à bulle), une fois.  2. une fois après le "
                 "zéro.  3. autant que voulu : remet le plateau à niveau par les offsets.",
              discret=True, petit=True, wraplength=LARG, justify="left").pack(fill="x", pady=(2, 0))

        f = Cadre(self, "Pendant la régulation")
        f.pack(fill="x", pady=(8, 0))
        self.varCorr = tk.StringVar(value=self.mode())
        for val, txt in (("aucune", "Aucune correction"),
                         ("lent", "Niveau corrigé lentement (offsets, toutes les ~5 s)"),
                         ("cascade", "Inclinaison asservie à l'accéléromètre (cascade)")):
            ttk.Radiobutton(f, text=txt, value=val, variable=self.varCorr,
                            command=lambda: app.accCorrection(self.varCorr.get())).pack(anchor="w", pady=1)
        self.fCasc = ttk.Frame(f)
        self.fCasc.pack(fill="x", pady=(4, 0))
        cs = acc.casc

        def curseur(cle, label, a, b, res):
            c = Curseur(self.fCasc, from_=a, to=b, resolution=res, label=label, length=LARG)
            c.set(cs[cle])
            c.config(command=lambda v, k=cle: app.accCascade(**{k: float(v)}))
            c.pack(fill="x")
        curseur("casc_tau", "Cascade : constante de temps (s), plus petit = plus vif", 0.1, 3.0, 0.05)
        curseur("casc_retard", "Cascade : retard des servos (ms)", 20, 200, 5)
        curseur("casc_max", "Cascade : correction maximale (°)", 0.5, 6.0, 0.5)
        Bouton(self.fCasc, text="Remettre la correction à zéro", command=lambda: app.accCascade(raz=True),
               style="light-outline").pack(anchor="e", pady=(2, 0))
        self.lblCorr = Texte(f, "", font=("Consolas", 9), justify="left", wraplength=LARG, fg=UI["muted"])
        self.lblCorr.pack(anchor="w", pady=(4, 0))
        self.majAccel()

    def mode(self):
        acc = self.app.b.accel
        return "cascade" if acc.casc["cascade"] else "lent" if acc.nivContinu else "aucune"

    def statutAccel(self, txt, niv):
        self.lblAccStatut.config(text=txt, fg=UI.get(niv, UI["fg"]))

    def majBoutonsAccel(self, seq):
        """seq : None, "orient" ou "niveau_acc" (séquence en cours)."""
        self.BOrient.config(text="Arrêter" if seq == "orient" else "2. Orienter")
        styleBouton(self.BOrient, "danger" if seq == "orient" else "info-outline")
        self.BNivAcc.config(text="Arrêter" if seq == "niveau_acc" else "3. Niveau AUTO")
        styleBouton(self.BNivAcc, "danger" if seq == "niveau_acc" else "success")

    def maj(self):
        self.majAccel()

    def majAccel(self):
        b = self.app.b
        acc = b.accel
        self.varAcc.set(int(acc.actif))
        if acc.actif and acc.present:
            col = UI["success"] if acc.alpha < 0.3 else UI["warning"] if acc.alpha < 1.5 else UI["danger"]
            self.lblAcc.config(text=f"{acc.alpha:5.2f}°  vers β {acc.beta:5.1f}°", fg=col)
            g = (acc.brut - acc.zero) / acc.sens
            self.lblAccDet.config(text=(
                f"|g| {(g @ g) ** 0.5:4.2f} · "
                + ("étalonné" if acc.etalonne else "étalonnage nominal") + " · "
                + ("zéro fait" if acc.ref is not None else "PAS de zéro") + " · "
                + ("orienté" if acc.oriente else "PAS orienté")))
        else:
            self.lblAcc.config(text=acc.texte(), fg=UI["muted"] if not acc.actif else UI["warning"])
            self.lblAccDet.config(text="")
        m = self.mode()
        if self.varCorr.get() != m:
            self.varCorr.set(m)
        if m == "cascade":
            if not self.fCasc.winfo_ismapped():
                self.fCasc.pack(fill="x", pady=(4, 0), before=self.lblCorr)
            info = b.cascade.info or "en attente de la régulation"
        else:
            if self.fCasc.winfo_ismapped():
                self.fCasc.pack_forget()
            info = b.nivCont.info if m == "lent" else ""
            if m == "lent" and not info:
                info = "en attente de la régulation"
        mauvais = any(k in info for k in ("pause", "pas de", "faire", "anormal"))
        self.lblCorr.config(text=info, fg=UI["warning"] if mauvais else
                            UI["success"] if info else UI["muted"])


# ======================================================================================
class OngletSaut(ttk.Frame):
    """Saut à la demande (touche S), sauts répétés, rebond continu."""

    def __init__(self, parent, app):
        super().__init__(parent, padding=(8, 6))
        self.app = app
        dr = app.dribble
        p = dr.saut.p

        def curseur(f, cle, label, a, b, res):
            c = Curseur(f, from_=a, to=b, resolution=res, label=label, length=LARG)
            c.set(p[cle])

            def cb(v, cle=cle):
                try:
                    p[cle] = float(v)
                except ValueError:
                    return
                dr.saut.sauver()
            c.configure(command=cb)
            c.pack(fill="x", pady=1)
            return c

        f = Cadre(self, "Rebond continu")
        f.pack(fill="x")
        Bouton(f, text="Ouvrir la fenêtre « Rebond de la balle »", command=app.ouvrirVueRebond,
               style="info").pack(fill="x", pady=(0, 4))
        fr = ttk.Frame(f)
        fr.pack(fill="x")
        self.varRebond = tk.IntVar(value=0)
        self.varSync = tk.IntVar(value=int(dr.sync))
        Coche(fr, "Rebond continu", self.varRebond,
              command=lambda: setattr(dr, "rebond", bool(self.varRebond.get()))).pack(side="left")
        Coche(fr, "Synchroniser (accéléromètre)", self.varSync,
              command=lambda: setattr(dr, "sync", bool(self.varSync.get()))).pack(side="left", padx=(12, 0))
        self.lblRebond = Texte(f, "", font=("Consolas", 9), discret=True, justify="left",
                               wraplength=LARG)
        self.lblRebond.pack(anchor="w", pady=(4, 0))
        Texte(f, "Hauteur, amplitudes, montée et seuil des chocs : dans la fenêtre.",
              discret=True, petit=True).pack(anchor="w")

        f = Cadre(self, "Rebond : réglages avancés")
        f.pack(fill="x", pady=(8, 0))
        self.varProg = tk.IntVar(value=int(p.get("prog", 1) >= 0.5))

        def prog():
            p["prog"] = float(self.varProg.get())
            dr.saut.sauver()
        Coche(f, "Démarrage progressif (crescendo)", self.varProg, command=prog).pack(anchor="w")
        curseur(f, "debutMs", "Période de départ (ms, 0 = rythme de la hauteur visée)", 0, 300, 5)
        curseur(f, "rebondMs", "Période sans crescendo ou hauteur visée à 0 (ms)", 60, 600, 5)
        curseur(f, "avanceMs", "Avance : ordre avant l'atterrissage (ms)", 0, 120, 5)
        curseur(f, "accMasque", "Chocs des servos ignorés après chaque mouvement (ms)", 0, 60, 5)

        f = Cadre(self, "Saut à la demande")
        f.pack(fill="x", pady=(8, 0))
        curseur(f, "amp", "Amplitude montée (°) — aussi le maximum du rebond", 2, 30, 0.5)
        curseur(f, "imp", "Durée impulsion (ms)", 20, 200, 5)
        curseur(f, "elan", "Élan : descente avant (°, 0 = sans)", 0, 15, 0.5)
        curseur(f, "elanMs", "Durée élan (ms)", 20, 200, 5)
        curseur(f, "periode", "Période sauts répétés (s)", 0.4, 5, 0.1)
        fr = ttk.Frame(f)
        fr.pack(fill="x", pady=(6, 2))
        Bouton(fr, text="Faire sauter  (S)", command=app.sauter, style="success").pack(side="left")
        self.varRep = tk.IntVar(value=0)
        Coche(fr, "Sauts répétés", self.varRep,
              command=lambda: setattr(dr, "repetes", bool(self.varRep.get()))).pack(side="left", padx=(12, 0))
        Texte(f, "Plateau à plat ≈ 46° ; butée haute de sécurité 85°.", discret=True,
              petit=True).pack(anchor="w")

    def maj(self):
        dr = self.app.dribble
        self.varRep.set(int(dr.repetes))
        self.varRebond.set(int(dr.rebond))
        self.varSync.set(int(dr.sync))
        self.lblRebond.config(text=dr.info())
