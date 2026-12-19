# -*- coding: utf-8 -*-
"""Fenêtre « Rebond de la balle » : tout le rebond continu dans une fenêtre à part.

En haut : bouton Démarrer / Arrêter, état (départ, la balle saute…), amplitude et
hauteur en grand. Au milieu : courbe des 30 dernières secondes (amplitude des
impulsions, hauteur mesurée à chaque atterrissage, hauteur visée). En bas : les
réglages utiles pendant un essai. Fermer la fenêtre arrête le rebond."""
import time
import tkinter as tk
from collections import deque
from tkinter import ttk

from .theme import UI, Bouton, Coche, Curseur

HIST_S = 30.0
C_AMP, C_H, C_VISEE, C_CHOC = "#4dabf7", "#ffd43b", "#51cf66", "#ff8787"
L, H = 720, 260            # taille de la courbe


class FenetreRebond:
    def __init__(self, app):
        self.app = app
        self.dr = app.dribble
        self.p = self.dr.saut.p
        self.actif = True
        self.amps = deque()                  # (t, amplitude °) une valeur par impulsion
        self.hauts = deque()                 # (t, hauteur cm) une valeur par atterrissage
        self._dernierTir = self._dernierAtt = 0.0
        w = self.win = tk.Toplevel(app.root)
        w.title("Rebond de la balle")
        w.configure(bg=UI["bg"])
        w.protocol("WM_DELETE_WINDOW", self.fermer)
        w.bind("<space>", lambda e: self.basculer())

        # --- bandeau : bouton + grands chiffres ---------------------------------------------
        top = tk.Frame(w, bg=UI["bg"], padx=12, pady=10)
        top.pack(fill="x")
        self.bMarche = tk.Button(top, text="DÉMARRER", font=("Segoe UI", 14, "bold"), width=11,
                                 relief="flat", fg="white", cursor="hand2", command=self.basculer)
        self.bMarche.pack(side="left", padx=(0, 16))
        self.grands = {}
        for cle, titre in (("etat", "état"), ("amp", "amplitude"), ("h", "hauteur"), ("chocs", "atterrissages")):
            f = tk.Frame(top, bg=UI["bg"])
            f.pack(side="left", padx=10)
            tk.Label(f, text=titre, font=("Segoe UI", 9), fg=UI["muted"], bg=UI["bg"]).pack(anchor="w")
            l = tk.Label(f, text="—", font=("Consolas", 18, "bold"), fg=UI["fg"], bg=UI["bg"])
            l.pack(anchor="w")
            self.grands[cle] = l
        self.barre = tk.Canvas(w, width=L, height=14, bg="#1a1d20", highlightthickness=0)
        self.barre.pack(padx=12)
        self.lblDetail = tk.Label(w, text="", font=("Consolas", 10), fg=UI["muted"], bg=UI["bg"],
                                  justify="left", anchor="w")
        self.lblDetail.pack(fill="x", padx=12, pady=(4, 0))

        # --- courbe ---------------------------------------------------------------------
        self.cv = tk.Canvas(w, width=L, height=H, bg="#1a1d20", highlightthickness=0)
        self.cv.pack(padx=12, pady=8)
        leg = tk.Frame(w, bg=UI["bg"])
        leg.pack()
        for txt, c in (("amplitude (°)", C_AMP), ("hauteur mesurée (cm)", C_H),
                       ("hauteur visée", C_VISEE), ("atterrissage", C_CHOC)):
            tk.Label(leg, text="■ " + txt, fg=c, bg=UI["bg"], font=("Segoe UI", 9)).pack(side="left", padx=8)

        # --- réglages -------------------------------------------------------------------
        bas = tk.Frame(w, bg=UI["bg"], padx=12, pady=6)
        bas.pack(fill="x")
        g1, g2 = ttk.Frame(bas), ttk.Frame(bas)
        g1.pack(side="left", fill="both", expand=True, padx=(0, 10))
        g2.pack(side="left", fill="both", expand=True)
        self._curseur(g1, "hauteur", "Hauteur visée (cm)", 2, 20, 0.5)
        self._curseur(g1, "amp", "Amplitude maximale (°)", 2, 30, 0.5)
        self._curseur(g1, "ampDebut", "Amplitude de départ (°)", 0.5, 15, 0.5)
        self._curseur(g2, "pasDebut", "Montée avant que la balle saute (° / impulsion)", 0.1, 2, 0.1)
        self._curseur(g2, "pasVol", "Montée quand la balle saute (° / impulsion)", 0.5, 5, 0.5)
        self._curseur(g2, "accK", "Seuil de détection des chocs (× bruit de fond)", 3, 40, 1)
        opt = tk.Frame(w, bg=UI["bg"], padx=12)
        opt.pack(fill="x", pady=(0, 10))
        self.varSync = tk.IntVar(value=int(self.dr.sync))
        Coche(opt, "Synchroniser aux atterrissages (accéléromètre)", self.varSync,
              command=lambda: setattr(self.dr, "sync", bool(self.varSync.get()))).pack(side="left")
        Bouton(opt, text="Fermer", command=self.fermer, style="secondary").pack(side="right")
        tk.Label(opt, text="Espace = démarrer / arrêter", fg=UI["muted"], bg=UI["bg"],
                 font=("Segoe UI", 9)).pack(side="right", padx=10)
        self.maj()

    # -------------------------------------------------------------------------------------
    def _curseur(self, parent, cle, label, a, b, res):
        c = Curseur(parent, from_=a, to=b, resolution=res, label=label, length=330)
        c.set(self.p[cle])

        def cb(v, c=c):
            try:
                self.p[c.cle] = float(v)
            except ValueError:
                return
            self.dr.saut.sauver()
        c.cle = cle
        c.configure(command=cb)
        c.pack(fill="x", pady=1)
        return c

    def basculer(self):
        dr = self.dr
        if dr.rebond:
            dr.rebond = False
        else:
            if not self.app.b.servos.connecte:
                self.grands["etat"].config(text="Arduino ?", fg=UI["danger"])
                return
            self.amps.clear()
            self.hauts.clear()
            dr.rebond = True
        try:
            self.app.onglets["saut"].maj()
        except Exception:
            pass

    # -------------------------------------------------------------------------------------
    def _relever(self, now):
        """Nouvelles impulsions et nouveaux atterrissages depuis le dernier passage."""
        dr, rb = self.dr, self.dr.rb
        dec = now - time.monotonic()                       # monotonic -> time.time
        for t in rb["tirs"]:
            if t > self._dernierTir:
                self._dernierTir = t
                # amplitude de l'impulsion en cours (figée à son départ)
                self.amps.append((t + dec, dr.saut.p["amp"] * dr.saut.gainActif))
        att = list(rb["atterr"])
        for k, t in enumerate(att):
            if t <= self._dernierAtt:
                continue
            self._dernierAtt = t
            v = None
            if k > 0 and 0.05 < t - att[k - 1] < 1.6 * rb["T"]:
                v = 9.81 * (t - att[k - 1]) ** 2 / 8 * 100
            self.hauts.append((t + dec, v))
        for q in (self.amps, self.hauts):
            while q and q[0][0] < now - HIST_S:
                q.popleft()

    def maj(self):
        if not self.actif:
            return
        try:
            self._maj()
        except Exception as e:
            print("Fenêtre rebond :", e)
        self.win.after(100, self.maj)

    def _maj(self):
        dr, rb, p, now = self.dr, self.dr.rb, self.p, time.time()
        self._relever(now)
        en = dr.rebond
        self.bMarche.config(text="ARRÊTER" if en else "DÉMARRER",
                            bg=UI["danger"] if en else UI["success"],
                            activebackground=UI["danger"] if en else UI["success"])
        cible = p["amp"]
        amp = rb["amp"] if (en and rb["phase"]) else (cible if en else 0.0)
        h, hc = dr.hauteur(), p.get("hauteur", 0.0)
        if not en and not self.app.b.servos.connecte:
            etat, ce = "Arduino non connecté", UI["danger"]
        elif not en:
            etat, ce = "arrêté", UI["muted"]
        elif not rb["phase"]:
            etat, ce = "sans crescendo", UI["info"]
        elif rb["phase"] == "vol":
            etat, ce = "la balle saute", UI["success"]
        else:
            etat, ce = "départ", UI["warning"]
        self.grands["etat"].config(text=etat, fg=ce)
        self.grands["amp"].config(text=f"{amp:4.1f}° / {cible:g}°" if en else "—")
        self.grands["h"].config(text=(f"{h:4.1f} cm" if h is not None else "— cm")
                                + (f" / {hc:g}" if hc > 0 else ""),
                                fg=UI["fg"] if h is None or hc <= 0 else
                                (UI["success"] if abs(h - hc) < 1.0 else UI["warning"]))
        cap = dr.chocs
        self.grands["chocs"].config(text=f"{rb['nCorr']}" if en else "—")
        # barre de progression de l'amplitude
        b = self.barre
        b.delete("all")
        if en and cible > 0:
            x = L * min(1.0, amp / cible)
            b.create_rectangle(0, 0, x, 14, fill=C_AMP, width=0)
            b.create_text(L - 4, 7, text=f"{100 * amp / cible:.0f} %", anchor="e", fill="white",
                          font=("Segoe UI", 8))
        T = rb["T"] if en else (dr.periodeVisee() if p.get("prog", 0) >= 0.5 else p["rebondMs"] / 1000)
        det = (f"période {T * 1000:.0f} ms ({1 / max(T, 1e-3):.1f} impulsions / s)"
               f" · impulsion {dr.saut.imp() * 1000:.0f} ms")
        if dr.sync:
            det += " · accéléromètre : " + (f"{cap.n} chocs" if cap.ok else cap.err)
            if dr.nMasques:
                det += f" ({dr.nMasques} des servos ignorés)"
        else:
            det += " · sans synchronisation (montée lente jusqu'au bout)"
        self.lblDetail.config(text=det)
        self._courbe(now, hc)

    def _courbe(self, now, hc):
        cv = self.cv
        cv.delete("all")
        g, d, hb, bb = 40, 40, 10, 22                       # marges gauche, droite, haut, bas
        X = lambda t: g + (L - g - d) * (1 - (now - t) / HIST_S)
        aMax = max(5.0, self.p["amp"] * 1.1)
        hMax = max(12.0, (hc or 0) * 1.4)
        Ya = lambda a: hb + (H - hb - bb) * (1 - a / aMax)
        Yh = lambda v: hb + (H - hb - bb) * (1 - min(v, hMax) / hMax)
        for k in range(0, int(HIST_S) + 1, 5):           # secondes
            x = X(now - k)
            cv.create_line(x, hb, x, H - bb, fill="#2b3035")
            cv.create_text(x, H - 10, text=f"-{k} s" if k else "0", fill="#868e96", font=("Consolas", 8))
        for a in range(0, int(aMax) + 1, 5):
            cv.create_text(g - 6, Ya(a), text=f"{a}°", fill=C_AMP, anchor="e", font=("Consolas", 8))
        for v in range(0, int(hMax) + 1, 4):
            cv.create_text(L - d + 6, Yh(v), text=f"{v}", fill=C_H, anchor="w", font=("Consolas", 8))
        if hc > 0:
            y = Yh(hc)
            cv.create_line(g, y, L - d, y, fill=C_VISEE, dash=(4, 3))
            cv.create_text(g + 4, y - 7, text=f"visée {hc:g} cm", fill=C_VISEE, anchor="w",
                           font=("Segoe UI", 8))
        pts = [(X(t), Ya(a)) for t, a in self.amps]
        if len(pts) >= 2:
            xy = []
            for (x0, y0), (x1, _y1) in zip(pts, pts[1:] + [(X(now), pts[-1][1])]):
                xy += [x0, y0, x1, y0]                   # marches : une amplitude par impulsion
            cv.create_line(*xy, fill=C_AMP, width=2)
        for t, v in self.hauts:
            x = X(t)
            cv.create_line(x, H - bb, x, H - bb - 6, fill=C_CHOC)
            if v is not None:
                y = Yh(v)
                cv.create_oval(x - 3, y - 3, x + 3, y + 3, fill=C_H, outline="")

    def fermer(self):
        self.actif = False
        if self.dr.rebond:
            self.dr.rebond = False                         # fenêtre fermée : on arrête
        try:
            self.win.destroy()
        except Exception:
            pass
        self.app.vueRebond = None
