# -*- coding: utf-8 -*-
"""Graphiques temps réel en onglets (Position, Erreur, Inclinaison, Moteurs, Courants,
Qualité), redimensionnables, échelle automatique sur chacun.

Les valeurs sont enregistrées à CHAQUE image traitée dans un tampon circulaire
(Historique) ; seul l'onglet visible est redessiné (~20 fois / s), en entier :
une ligne par courbe, réduite à ~1 point par pixel."""
import math
import time
import tkinter as tk
from tkinter import ttk

import numpy as np

from .. import config
from .theme import UI, Bouton, Coche, Texte

N_HIST = 1 << 14             # ~2 min à 120 im/s
DUREES = (5, 10, 20, 60)     # s visibles
REDESSIN_HZ = 20

CANAUX = ("t", "x", "y", "cx", "cy", "err", "tol", "alpha", "comp", "A", "B", "C",
          "iA", "iB", "iC", "vue", "remp", "solid", "r", "per", "lum", "masque", "refus", "accA")


class Historique:
    def __init__(self):
        self.d = {k: np.full(N_HIST, np.nan) for k in CANAUX}
        self.i = 0           # prochain indice
        self.n = 0

    def ajouter(self, b):
        """Une image traitée (b = Boucle)."""
        r, s, q = b.reg, b.servos, b.det.qual
        i, d, mm = self.i, self.d, config.MM_PAR_PX
        vue = b.balle is not None and b.balle[1] > 10
        d["t"][i] = time.time()
        d["x"][i] = (b.x - config.CX) * mm
        d["y"][i] = (b.y - config.CY) * mm
        d["cx"][i] = (r.cx - config.CX) * mm
        d["cy"][i] = (r.cy - config.CY) * mm
        d["err"][i] = math.hypot(b.x - r.cx, b.y - r.cy) * mm if vue else np.nan
        d["tol"][i] = r.toleranceActive() * mm
        d["alpha"][i] = r.alpha
        d["comp"][i] = r.compActuelle
        for k, v in zip("ABC", s.cmd):
            d[k][i] = v
        for k, v in zip(("iA", "iB", "iC"), s.courants):
            d[k][i] = v
        d["vue"][i] = 1.0 if vue else 0.0
        d["remp"][i] = 100 * q["remp"] if q["remp"] is not None else np.nan
        d["solid"][i] = 100 * q["solid"] if q["solid"] is not None else np.nan
        d["r"][i] = (q["r"] / q["rmed"] - 0.5) * 100 if q["r"] is not None and q["rmed"] else np.nan
        d["per"][i] = q["periode"] if q["periode"] is not None else np.nan
        d["lum"][i] = q["lum"] / 2.55 if q["lum"] is not None else np.nan
        d["masque"][i] = q["masque"] * 5 if q["masque"] is not None else np.nan
        d["refus"][i] = 1.0 if q.get("refusImg") else 0.0
        acc = b.accel
        d["accA"][i] = acc.alpha if acc.present else np.nan
        self.i = (i + 1) % N_HIST
        self.n = min(self.n + 1, N_HIST)

    def vider(self):
        for v in self.d.values():
            v[:] = np.nan
        self.i = self.n = 0

    def fenetre(self, duree, maintenant):
        """Indices (ordre chronologique) des points des 'duree' dernières secondes."""
        if self.n == 0:
            return np.array([], int)
        idx = (np.arange(self.i - self.n, self.i)) % N_HIST
        t = self.d["t"][idx]
        return idx[t >= maintenant - duree]


def _pasJoli(etendue, n=5):
    if etendue <= 0:
        return 1.0
    brut = etendue / n
    p = 10 ** math.floor(math.log10(brut))
    for m in (1, 2, 2.5, 5, 10):
        if m * p >= brut:
            return m * p
    return 10 * p


class Trace:
    """Un graphique : séries (canal, nom, couleur, tirets), échelle auto."""

    def __init__(self, cle, titre, unite, series, fixe, mini, extra=None):
        self.cle, self.titre, self.unite = cle, titre, unite
        self.series = series          # [(canal, nom, couleur, dash)]
        self.fixe = fixe              # (min, max) échelle fixe
        self.mini = mini              # étendue minimale en échelle auto
        self.extra = extra            # fonction(canvas, ...) : dessin en plus
        self.cache = set()            # canaux masqués (clic sur la légende)
        self.lim = None               # échelle auto lissée

    def echelle(self, vals, auto):
        if not auto or not vals:
            return self.fixe
        lo = min(np.nanmin(v) for v in vals)
        hi = max(np.nanmax(v) for v in vals)
        if not np.isfinite(lo) or not np.isfinite(hi):
            return self.lim or self.fixe
        c, e = (lo + hi) / 2, max(hi - lo, self.mini) * 1.15
        lo, hi = c - e / 2, c + e / 2
        if self.lim is None:
            self.lim = (lo, hi)
        else:   # s'élargit tout de suite, se resserre doucement (pas de sautillement)
            plo, phi = self.lim
            lo = lo if lo < plo else plo + 0.08 * (lo - plo)
            hi = hi if hi > phi else phi + 0.08 * (hi - phi)
            self.lim = (lo, hi)
        return self.lim


class Graphiques(ttk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent)
        self.app = app
        self.h = Historique()
        sombre = UI["sombre"]
        CS = ({"A": "#38d9a9", "B": "#f783ac", "C": "#ffd43b"} if sombre
              else {"A": "#1baf7a", "B": "#e87ba4", "C": "#c98500"})
        G = (dict(x="#ff6b6b", y="#4dabf7", alpha="#c77dff", err="#ffa94d", cx="#ffa8a8", cy="#a5d8ff",
                  tol="#69db7c", comp="#ffd43b")
             if sombre else
             dict(x="#b20000", y="#0069b5", alpha="#8f0caf", err="#e07b00", cx="#ff7777", cy="#6f91f7",
                  tol="#2b8a3e", comp="#c98500"))
        self.couleurs = dict(fond=UI["bg"], cadre="#5c636a" if sombre else "#999999",
                             grille="#33383d" if sombre else "#e6e6e6", texte=UI["muted"])
        QC = {"remp": "#7ee081", "solid": "#2fa36b", "r": "#4dd0e1", "per": "#ffd54f",
              "lum": "#bdbdbd", "masque": "#e573d6"}
        self.traces = [
            Trace("position", "Position", "mm", [("x", "X", G["x"], None), ("y", "Y (vers le bas)", G["y"], None),
                                                 ("cx", "consigne X", G["cx"], (4, 3)),
                                                 ("cy", "consigne Y", G["cy"], (4, 3))], (-135, 135), 10),
            Trace("erreur", "Erreur", "mm", [("err", "distance à la consigne", G["err"], None),
                                             ("tol", "zone morte", G["tol"], (4, 3))], (0, 100), 5),
            Trace("incl", "Inclin.", "°", [("alpha", "inclinaison α commandée", G["alpha"], None),
                                           ("accA", "mesurée (ADXL335)", "#20c997", None),
                                               ("comp", "poussée anti-collage", G["comp"], (4, 3))], (0, 21), 1),
            Trace("moteurs", "Moteurs", "°", [(k, f"servo {k}", CS[k], None) for k in "ABC"], (20, 90), 2),
            Trace("courants", "Courants", "mA", [(f"i{k}", f"courant {k}", CS[k], None) for k in "ABC"],
                  (0, 1000), 50),
            Trace("qualite", "Qualité", "%", [("remp", "rondeur", QC["remp"], None), ("solid", "solidité", QC["solid"], None),
                                              ("r", "rayon (50 = appris)", QC["r"], None),
                                              ("per", "période ms", QC["per"], None), ("lum", "luminosité", QC["lum"], None),
                                              ("masque", "masque %×5", QC["masque"], None)], (0, 100), 10),
        ]
        ihm = app.ihm
        self.auto = tk.IntVar(value=int(ihm.get("graph_auto", 1)))
        self.duree = tk.StringVar(value=str(ihm.get("graph_duree", 10)))
        self.pause = False
        self._tPause = None

        self.nb = ttk.Notebook(self, style="Graph.TNotebook")
        self.nb.pack(side="top", fill="x")
        self._pages = []
        for tr in self.traces:
            f = ttk.Frame(self.nb)
            self.nb.add(f, text=tr.titre)
            self._pages.append(f)
        self.nb.bind("<<NotebookTabChanged>>", lambda e: self.redessiner(force=True))
        self.c = tk.Canvas(self, bg=UI["bg"], highlightthickness=0, width=480, height=420)
        self.c.pack(side="top", fill="both", expand=True)
        self.c.bind("<Configure>", lambda e: self.redessiner(force=True))
        self.c.bind("<Button-1>", self._clicLegende)
        bas = ttk.Frame(self)
        bas.pack(side="top", fill="x", pady=(4, 0))
        Coche(bas, "Échelle auto", self.auto, command=lambda: self.redessiner(force=True)).pack(side="left")
        Texte(bas, "Durée (s)").pack(side="left", padx=(12, 4))
        cb = ttk.Combobox(bas, textvariable=self.duree, values=[str(d) for d in DUREES], width=4,
                          state="readonly")
        cb.pack(side="left")
        cb.bind("<<ComboboxSelected>>", lambda e: self.redessiner(force=True))
        self.BPause = Bouton(bas, text="Pause", command=self.basculerPause, style="light-outline")
        self.BPause.pack(side="left", padx=(12, 0))
        Bouton(bas, text="Effacer", command=self.effacer, style="light-outline").pack(side="left", padx=(6, 0))
        try:
            self.nb.select(int(ihm.get("graph_onglet", 0)))
        except Exception:
            pass
        self._legende = []
        self._tDessin = 0.0

    # --- commandes ---------------------------------------------------------------------
    def effacer(self, *_):
        self.h.vider()
        for tr in self.traces:
            tr.lim = None
        self.redessiner(force=True)

    def basculerPause(self):
        self.pause = not self.pause
        self._tPause = time.time() if self.pause else None
        self.BPause.configure(text="Reprendre" if self.pause else "Pause")

    def trace(self):
        try:
            return self.traces[self.nb.index(self.nb.select())]
        except Exception:
            return self.traces[0]

    def etat(self):
        try:
            onglet = self.nb.index(self.nb.select())
        except Exception:
            onglet = 0
        return {"graph_auto": int(self.auto.get()), "graph_duree": int(float(self.duree.get())),
                "graph_onglet": onglet}

    def _clicLegende(self, e):
        for (x0, y0, x1, y1, canal) in self._legende:
            if x0 <= e.x <= x1 and y0 <= e.y <= y1:
                tr = self.trace()
                tr.cache.symmetric_difference_update({canal})
                tr.lim = None
                self.redessiner(force=True)
                return

    # --- enregistrement / dessin --------------------------------------------------------
    def ajouter(self, b):
        if not self.pause:
            self.h.ajouter(b)

    def redessiner(self, force=False):
        now = time.perf_counter()
        if not force and now - self._tDessin < 1.0 / REDESSIN_HZ:
            return False
        self._tDessin = now
        c, C = self.c, self.couleurs
        W, H = max(c.winfo_width(), 50), max(c.winfo_height(), 50)
        tr = self.trace()
        c.delete("all")
        try:
            duree = float(self.duree.get())
        except ValueError:
            duree = 10.0
        tFin = self._tPause or time.time()
        idx = self.h.fenetre(duree, tFin)
        t = self.h.d["t"][idx]
        g, d, bb = 46, W - 10, H - 22                 # zone du tracé
        # légende (cliquable) + dernière valeur
        self._legende = []
        x = g + 6
        y = 4
        idxL = idx
        for canal, nom, coul, dash in tr.series:
            dern = self.h.d[canal][idxL]
            dern = dern[np.isfinite(dern)]
            txt = nom + (f" {dern[-1]:.1f}" if dern.size and canal not in tr.cache else "")
            cache = canal in tr.cache
            it = c.create_text(x + 16, y, text=txt, anchor="nw", font=("Segoe UI", 8),
                               fill=C["texte"] if cache else UI["fg"])
            x0, y0, x1, y1 = c.bbox(it)
            c.create_line(x, y + 7, x + 12, y + 7, fill=C["grille"] if cache else coul, width=3,
                          dash=dash or "")
            self._legende.append((x - 2, y0 - 2, x1 + 2, y1 + 2, canal))
            x = x1 + 12
            if x > d - 120:
                x, y = g + 6, y + 14
        hh = y + (30 if x > g + 6 else 16)
        visibles = [s for s in tr.series if s[0] not in tr.cache]
        vals = [self.h.d[s[0]][idx] for s in visibles]
        vals = [v for v in vals if v.size and np.isfinite(v).any()]
        lo, hi = tr.echelle(vals, bool(self.auto.get()))
        if hi - lo < 1e-9:
            hi = lo + 1

        def X(tt):
            return d - (tFin - tt) / duree * (d - g)

        def Y(v):
            return bb - (v - lo) / (hi - lo) * (bb - hh)
        # grille + graduations
        pas = _pasJoli(hi - lo)
        v = math.ceil(lo / pas) * pas
        while v <= hi + 1e-9:
            y = Y(v)
            c.create_line(g, y, d, y, fill=C["grille"], dash=(2, 4))
            c.create_text(g - 4, y, text=f"{v:g}", anchor="e", fill=C["texte"], font=("Arial", 8))
            v += pas
        pt = _pasJoli(duree, 5)
        k = 0.0
        while k <= duree + 1e-9:
            x = X(tFin - k)
            c.create_line(x, bb, x, bb + 4, fill=C["cadre"])
            c.create_text(x, bb + 6, text=f"-{k:g}" if k else "0 s", anchor="n", fill=C["texte"],
                          font=("Arial", 8))
            k += pt
        c.create_rectangle(g, hh, d, bb, outline=C["cadre"])
        c.create_text(g - 4, hh - 4, text=tr.unite, anchor="se", fill=C["texte"], font=("Arial", 8))
        # perte de balle / refus : traits en bas
        if tr.cle in ("position", "erreur", "qualite") and t.size:
            vue = self.h.d["vue"][idx]
            perdu = t[vue < 0.5]
            for tt in perdu[:: max(1, len(perdu) // 300)]:
                x = X(tt)
                c.create_line(x, bb - 1, x, bb - 7, fill="#ff5252")
        # courbes (≈ 1 point par pixel)
        n = len(idx)
        pasP = max(1, n // max(1, int(d - g)))
        for canal, nom, coul, dash in visibles:
            yv = self.h.d[canal][idx][::pasP]
            tv = t[::pasP]
            ok = np.isfinite(yv)
            if ok.sum() < 2:
                continue
            # coupe la ligne là où il manque des valeurs
            coupures = np.where(~ok)[0]
            debut = 0
            for fin in list(coupures) + [len(yv)]:
                seg = slice(debut, fin)
                if fin - debut >= 2:
                    pts = np.empty(2 * (fin - debut))
                    pts[0::2] = X(tv[seg])
                    pts[1::2] = np.clip(Y(yv[seg]), hh - 2, bb + 2)
                    c.create_line(*pts.tolist(), fill=coul, width=2 if dash is None else 1,
                                  dash=dash or "")
                debut = fin + 1
        if tr.cle == "courants" and not any(v.size and np.isfinite(v).any() for v in vals):
            c.create_text((g + d) / 2, (hh + bb) / 2, fill=C["texte"], font=("Segoe UI", 10),
                          text="pas de mesure de courant\n(lignes « I:ia,ib,ic » de l'Arduino)")
        if self.pause:
            c.create_text(d - 4, hh + 4, text="PAUSE", anchor="ne", fill=UI["warning"],
                          font=("Segoe UI", 9, "bold"))
        return True

