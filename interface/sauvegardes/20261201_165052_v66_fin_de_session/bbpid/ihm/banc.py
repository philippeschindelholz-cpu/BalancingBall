# -*- coding: utf-8 -*-
"""Banc de test des servos (balayage_servos.py, v44) intégré : il passe par la
liaison série du programme (un seul programme sur le port). Fenêtre ouverte =
régulation arrêtée et bloquée ; seul le banc commande les servos. Les envois
passent par Servos.envoyerTriplet : la compensation du jeu s'applique."""
import os
import sys
import tkinter as tk
from tkinter import ttk

from .. import config
from .theme import UI, Bouton, Coche, Saisie

NOM = "banc de test servos"

try:
    sys.path.insert(0, config.DOSSIER)
    import balayage_servos as _bs
    ERREUR = ""
except Exception as _e:          # fichier absent ou en erreur
    _bs, ERREUR = None, str(_e)


def ouvrir(app):
    """Crée la fenêtre du banc ; renvoie (fenêtre, objet) ou (None, message d'erreur)."""
    if _bs is None:
        return None, ("balayage_servos.py introuvable ou en erreur (il doit être dans le dossier "
                      f"{os.path.basename(config.DOSSIER)}) :\n{ERREUR}")

    b = app.b
    s = b.servos

    class BancServos(_bs.Balayage):
        def __init__(self, root):
            super().__init__(root)
            root.title("Banc de test des servos — via Ball Balancing")
            try:
                self.btnPort.config(state="disabled")
            except Exception:
                pass
            self._panneauReglages()
            self._majPort()

        def _filConnexion(self):
            return

        def _etatPort(self, *a, **k):
            return

        def _majPort(self):
            if not self.actif:
                return
            ok = s.connecte
            self.lblPort.config(text="●  Arduino via Ball Balancing" if ok
                                else "●  Arduino non connecté (simulation)",
                                fg=self.C["success"] if ok else self.C["warning"])
            self.root.after(1000, self._majPort)

        def _lireSerie(self, now):
            self.mesure = [float("nan")] * 3

        def _envoyer(self):
            trip = tuple(round(a, 2) for a in self.cmd)
            if trip == self.envoye:
                return
            self.envoye = trip
            if not s.connecte:
                return
            try:
                s.envoyerTriplet(trip)
            except Exception as e:
                print("Banc servos : envoi impossible :", e)

        def _basculerPort(self):
            return

        def _sauverGains(self):
            super()._sauverGains()
            try:
                app.rechargerGains()
                self.lblGains.config(text=self.lblGains.cget("text").replace(
                    "-> relancer interface.py", "-> appliqué"))
            except Exception:
                pass

        def _sauverProfil(self):
            super()._sauverProfil()
            try:
                s.profil.charger()
                app.onglets["servos"].lblProfil.config(text=s.profil.info)
            except Exception:
                pass

        def _bind(self):
            r = self.root
            r.bind("<MouseWheel>", self._roulette)
            r.bind("<Button-4>", lambda e: self._roulette(e, +1))
            r.bind("<Button-5>", lambda e: self._roulette(e, -1))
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

        def _quitter(self):
            self.actif = False
            try:
                self.filCmd.join(timeout=0.5)
            except Exception:
                pass
            try:
                self.root.destroy()
            except Exception:
                pass
            app.bancFerme(self.cmd)

        # --- jeu + offsets -------------------------------------------------------------
        def _panneauReglages(self):
            p = ttk.Labelframe(self.root, text="Réglages Ball Balancing : jeu et offsets", padding=(10, 6))
            p.pack(fill="x", padx=12, pady=(0, 10))
            l1 = ttk.Frame(p)
            l1.pack(fill="x")
            self._varJeu = tk.IntVar(value=int(s.jeu.actif))

            def jeuActif():
                s.jeu.actif = bool(self._varJeu.get())
                s.jeu.reinit()
                s.jeu.sauver()
                app.onglets["servos"].majJeu()
            Coche(l1, "Compensation du jeu (°)", self._varJeu, command=jeuActif).pack(side="left")
            self._varJ = []
            for i, k in enumerate("ABC"):
                tk.Label(l1, text=k, fg=UI["muted"]).pack(side="left", padx=(10, 2))
                v = tk.StringVar(value=f"{s.jeu.jeu[i]:.1f}")
                e = Saisie(l1, v, width=4)
                e.pack(side="left")

                def saisie(_e=None, i=i, v=v):
                    try:
                        s.jeu.jeu[i] = max(0.0, min(6.0, float(v.get().replace(",", "."))))
                        s.jeu.sauver()
                        app.onglets["servos"].majJeu()
                    except ValueError:
                        pass
                    v.set(f"{s.jeu.jeu[i]:.1f}")
                for ev in ("<Return>", "<KP_Enter>", "<FocusOut>"):
                    e.bind(ev, saisie)
                self._varJ.append(v)
            tk.Label(l1, text="seuil / transition : onglet « Servos »", fg=UI["muted"]).pack(side="left", padx=(14, 0))
            l2 = ttk.Frame(p)
            l2.pack(fill="x", pady=(6, 0))
            tk.Label(l2, text="Offsets (pas 0,1°) :").pack(side="left")
            self._lblOff = []
            for i, k in enumerate("ABC"):
                Bouton(l2, text="−", width=2, style="secondary-outline",
                       command=lambda i=i: self._offset(i, -0.1)).pack(side="left", padx=(12 if i else 8, 2))
                lb = tk.Label(l2, text="", width=9, font=("Consolas", 10))
                lb.pack(side="left")
                Bouton(l2, text="+", width=2, style="secondary-outline",
                       command=lambda i=i: self._offset(i, +0.1)).pack(side="left", padx=(2, 0))
                self._lblOff.append(lb)
            self._majOffsets()

        def _offset(self, i, d):
            s.reglerOffset(i, s.offsets[i] + d)
            app.onglets["fin"].maj()
            self._majOffsets()

        def _majOffsets(self):
            for i, k in enumerate("ABC"):
                self._lblOff[i].config(text=f"{k} {s.offsets[i]:+.1f}°")

    win = tk.Toplevel(app.root)
    win.resizable(0, 0)
    try:
        obj = BancServos(win)
    except Exception as e:
        import traceback
        traceback.print_exc()
        win.destroy()
        return None, f"Ouverture impossible : {e}"
    return win, obj
