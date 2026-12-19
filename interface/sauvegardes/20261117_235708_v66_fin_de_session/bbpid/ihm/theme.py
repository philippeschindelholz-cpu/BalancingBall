# -*- coding: utf-8 -*-
"""Thème (ttkbootstrap sombre si installé, sinon tkinter clair) et widgets communs :
Bouton, Coche, Curseur (glissière + saisie clavier), Cadre, Saisie, dialogues."""
import tkinter as tk
import tkinter.messagebox
from math import floor, log10
from tkinter import ttk

try:
    import ttkbootstrap as tb
except ImportError:
    tb = None
    print("(ttkbootstrap absent : thème clair par défaut — pip install ttkbootstrap)")

THEME = "darkly"
UI = {}
_racine = [None]


def creerRacine():
    """Fenêtre principale du thème ; remplit UI (couleurs)."""
    if tb is not None:
        root = tb.Window(themename=THEME)
        c = tb.Style().colors
        UI.update(bg=c.bg, panel=c.inputbg, fg=c.fg, muted="#9aa3ab", border=c.border,
                  select=c.selectbg, primary=c.primary, success=c.success, info=c.info,
                  warning=c.warning, danger=c.danger, grid="#3a3f44", sombre=True)
    else:
        root = tk.Tk()
        UI.update(bg=ttk.Style().lookup("TFrame", "background") or "#f0f0f0", panel="#ffffff",
                  fg="#222222", muted="#666666", border="#cccccc", select="#dddddd",
                  primary="#0066cc", success="#1a8a1a", info="#0066cc", warning="#cc6600",
                  danger="#cc2222", grid="#e6e6e6", sombre=False)
    for pat, val in (("*Background", UI["bg"]), ("*Foreground", UI["fg"]),
                     ("*activeBackground", UI["select"]), ("*activeForeground", UI["fg"]),
                     ("*troughColor", UI["panel"]), ("*selectColor", UI["panel"]),
                     ("*highlightBackground", UI["bg"]), ("*highlightColor", UI["primary"]),
                     ("*insertBackground", UI["fg"]), ("*selectBackground", UI["select"]),
                     ("*Canvas.highlightThickness", 0), ("*Text.Background", UI["panel"]),
                     ("*Text.relief", "flat")):
        root.option_add(pat, val)
    _racine[0] = root
    return root


def Bouton(parent, text="", command=None, style="secondary", width=None, **_ignore):
    kw = dict(text=text, command=command)
    if width:
        kw["width"] = width
    if tb is not None:
        return tb.Button(parent, bootstyle=style, **kw)
    return ttk.Button(parent, **kw)


def styleBouton(b, style):
    if tb is not None:
        b.configure(bootstyle=style)


def Coche(parent, text, variable, command=None, interrupteur=True):
    kw = dict(text=text, variable=variable)
    if command is not None:
        kw["command"] = command
    if tb is not None:
        return tb.Checkbutton(parent, bootstyle="round-toggle" if interrupteur else "primary", **kw)
    return ttk.Checkbutton(parent, **kw)


def Saisie(parent, variable, width=6, **kw):
    if tb is not None:
        return tb.Entry(parent, textvariable=variable, width=width, justify="right", **kw)
    return ttk.Entry(parent, textvariable=variable, width=width, justify="right", **kw)


def Texte(parent, text="", petit=False, discret=False, **kw):
    """Label tk aux couleurs du thème."""
    kw.setdefault("anchor", "w")
    if petit:
        kw.setdefault("font", ("Segoe UI", 8))
    if discret:
        kw.setdefault("fg", UI["muted"])
    return tk.Label(parent, text=text, **kw)


def Cadre(parent, text):
    return ttk.Labelframe(parent, text=text, padding=(8, 4))


def sep(parent):
    ttk.Separator(parent).pack(fill="x", pady=6)


def _devant():
    r = _racine[0]
    if r is not None:
        try:
            r.lift()
            r.focus_force()
        except Exception:
            pass
    return r


def confirmer(titre, message):
    return tkinter.messagebox.askokcancel(titre, message, parent=_devant())


def avertir(titre, message):
    tkinter.messagebox.showwarning(titre, message, parent=_devant())


def erreur(titre, message):
    tkinter.messagebox.showerror(titre, message, parent=_devant())


def informer(titre, message):
    tkinter.messagebox.showinfo(titre, message, parent=_devant())


class Curseur(ttk.Frame):
    """Remplace tk.Scale (mêmes options utiles : from_, to, resolution, label,
    length, tickinterval, command, orient ignoré) avec un rendu moderne :
    titre à gauche, valeur à droite, glissière du thème, graduations dessous.
    get() / set() / configure(command=...) se comportent comme tk.Scale
    (la commande reçoit la valeur en texte et est appelée aussi par set())."""

    def __init__(self, parent, from_=0, to=100, resolution=1, label="", length=300,
                 tickinterval=None, command=None, orient=None, **_ignore):
        super().__init__(parent)
        self._min, self._max, self._res = float(from_), float(to), float(resolution)
        self._cmd = command
        self._dec = 0 if self._res >= 1 else max(0, -floor(log10(self._res) + 1e-9))
        self._var = tk.DoubleVar(value=self._min)
        self._last = self._min           # pas de commande à la création (comme tk.Scale)
        self._lock = False
        self._attente = False
        tete = ttk.Frame(self)
        tete.pack(fill="x")
        tk.Label(tete, text=label, fg=UI["fg"], font=("Segoe UI", 9)).pack(side="left")
        # v33 : valeur SAISISSABLE au clavier (taper la valeur puis Entrée ;
        # Échap = annuler ; virgule ou point acceptés ; bornée à la plage).
        self._txt = tk.StringVar()
        ekw = dict(textvariable=self._txt, width=8, justify="right",
                   font=("Consolas", 10, "bold"))
        self._entree = (tb.Entry(tete, bootstyle="info", **ekw) if tb is not None
                        else ttk.Entry(tete, **ekw))
        self._entree.pack(side="right")
        for ev in ("<Return>", "<KP_Enter>"):
            self._entree.bind(ev, self._saisie)
        self._entree.bind("<FocusOut>", self._saisie)
        self._entree.bind("<Escape>", self._annulerSaisie)
        kw = dict(from_=self._min, to=self._max, orient="horizontal", length=length,
                  variable=self._var)
        self._sc = (tb.Scale(self, bootstyle="info", **kw) if tb is not None
                    else ttk.Scale(self, **kw))
        self._sc.pack(fill="x", pady=(1, 0))
        if tickinterval:
            gr = tk.Frame(self, height=15)
            gr.pack(fill="x")
            n = int(round((self._max - self._min) / tickinterval))
            for i in range(n + 1):
                v = self._min + i * tickinterval
                f = (v - self._min) / (self._max - self._min)
                txt = f"{v:g}" if abs(v) >= 1 or v == 0 else f"{v:.1f}"
                tk.Label(gr, text=txt, fg=UI["muted"], font=("Segoe UI", 7)).place(
                    relx=f, x=9 - 18 * f, y=0, anchor="n")
        self._var.trace_add("write", self._change)
        self._change()

    def _arrondi(self, v):
        v = min(max(v, self._min), self._max)
        v = self._min + round((v - self._min) / self._res) * self._res
        return round(v, self._dec)

    def _change(self, *_):
        if self._lock:
            return
        try:
            brut = float(self._var.get())
        except (tk.TclError, ValueError):
            return
        v = self._arrondi(brut)
        if abs(v - brut) > 1e-12:
            self._lock = True
            self._var.set(v)
            self._lock = False
        self._afficher(v)
        if v != self._last:
            self._last = v
            # comme tk.Scale : commande appelée "plus tard" (au repos de Tk)
            if self._cmd is not None and not self._attente:
                self._attente = True
                self.after_idle(self._appeler)

    def _afficher(self, v):
        # ne pas écraser ce que l'utilisateur est en train de taper
        try:
            if self.focus_get() is self._entree:
                return
        except Exception:
            pass
        self._txt.set(f"{v:.{self._dec}f}")

    def _saisie(self, _e=None):
        txt = self._txt.get().strip().replace(",", ".")
        try:
            v = float(txt)
        except ValueError:
            self._annulerSaisie()
            return "break"
        self.set(v)
        self._txt.set(f"{self._arrondi(v):.{self._dec}f}")   # valeur bornée/arrondie
        if _e is not None and getattr(_e, "keysym", "") in ("Return", "KP_Enter"):
            self._entree.selection_range(0, "end")
        return "break"

    def _annulerSaisie(self, _e=None):
        self._txt.set(f"{self._arrondi(float(self._var.get())):.{self._dec}f}")
        return "break"

    def _appeler(self):
        self._attente = False
        if self._cmd is not None:
            self._cmd(str(self.get()))

    def get(self):
        v = self._arrondi(float(self._var.get()))
        return int(v) if self._dec == 0 else v

    def set(self, v):
        self._var.set(self._arrondi(float(v)))

    def configure(self, cnf=None, **kw):
        if "command" in kw:
            self._cmd = kw.pop("command")
        if "state" in kw:
            # comme tk.Scale : "disabled" bloque la glissière (auto-réglage PID)
            etat = kw.pop("state")
            try:
                self._sc.state(["disabled"] if etat == "disabled" else ["!disabled"])
                self._entree.state(["disabled"] if etat == "disabled" else ["!disabled"])
            except Exception:
                pass
        if kw or cnf:
            return super().configure(cnf, **kw)
    config = configure
