# -*- coding: utf-8 -*-
"""Caméra : ouverture DirectShow en MJPG, lecture de l'image la plus FRAÎCHE.

Leçons des versions 49 à 50e (conservées ici) :
  - la caméra est lue dans la boucle principale (fil de l'interface) : lue depuis un
    autre fil, DirectShow ralentissait tout le fil de l'interface (v50c : 5 à 26
    images traitées par seconde au lieu de ~110) ;
  - à 120 im/s, les images s'empilent dans le pilote dès qu'un tour de boucle
    dépasse 8 ms : une image déjà en attente est rendue instantanément, on la jette
    (grab sans décodage) et on ne décode que la plus récente (v50e) ;
  - sous Windows, minuteries Tk à 1 ms (timeBeginPeriod), sinon ~16 ms.

v64 : choix de la caméra (Arducam B0332 ou webcam classique), mémorisé dans
reglage_camera.json par son NOM (DirectShow, si « pip install pygrabber ») et son
numéro : si Windows renumérote les caméras, on la retrouve par son nom. Chaque
caméra a son profil de réglages (voir config.SPECIFIQUES_CAMERA).
"""
import os
import re
import threading
import time
import unicodedata

import cv2
import numpy as np

from . import config

WINDOWS = os.name == "nt"
BACKEND = cv2.CAP_DSHOW if WINDOWS else cv2.CAP_ANY

LECT_FRAICHE = 0.002      # lecture plus rapide que 2 ms = image qui attendait déjà
LECT_JETER_MAX = 6        # au plus 6 images jetées par lecture

try:
    if os.name == "nt":
        import ctypes
        ctypes.windll.winmm.timeBeginPeriod(1)
except Exception as _e:
    print("timeBeginPeriod indisponible :", _e)


# ======================================================================================
# Liste des caméras et choix mémorisé
# ======================================================================================
def nomsCameras():
    """Noms DirectShow dans l'ordre des numéros OpenCV (Windows + pygrabber), sinon None."""
    if not WINDOWS:
        return None
    try:
        from pygrabber.dshow_graph import FilterGraph
        return list(FilterGraph().get_input_devices())
    except Exception:
        return None


def suffixeProfil(nom):
    """« Arducam OV9281 USB Camera » -> « arducam_ov9281_usb_camera » (noms de fichiers)."""
    n = unicodedata.normalize("NFKD", str(nom)).encode("ascii", "ignore").decode().lower()
    return re.sub(r"[^a-z0-9]+", "_", n).strip("_")[:40] or "camera"


def estMono(img):
    """Image en niveaux de gris (caméra monochrome) même si elle arrive en BGR."""
    if img is None or img.ndim < 3 or img.shape[2] < 3:
        return True
    p = img[::2, ::2].astype(np.int16)
    ecart = p.max(axis=2) - p.min(axis=2)          # 0 partout pour une caméra mono
    return bool(np.mean(ecart > 12) < 0.0005)


def sonder(index, nImages=20, delai=2.5):
    """Ouvre la caméra `index` un instant : débit, taille, mono / couleur. dict ou None."""
    cap = None
    try:
        cap = cv2.VideoCapture(index, BACKEND)
        if not cap.isOpened():
            return None
        _configurerCapture(cap, verbeux=False)
        img, t0, n, tPremiere = None, time.time(), 0, None
        while n < nImages and time.time() - t0 < delai:
            ok, fr = cap.read()
            if ok and fr is not None:
                if tPremiere is None:
                    tPremiere = time.time()
                    n = 0
                img = fr
                n += 1
        if img is None:
            return None
        dt = time.time() - (tPremiere or t0)
        return {"index": index, "fps": (n - 1) / dt if n > 1 and dt > 0 else 0.0,
                "taille": (img.shape[1], img.shape[0]), "mono": estMono(img)}
    except Exception as e:
        print(f"Caméra {index} : sondage impossible ({e})")
        return None
    finally:
        try:
            if cap is not None:
                cap.release()
        except Exception:
            pass


def _configurerCapture(c, verbeux=True):
    c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    c.set(cv2.CAP_PROP_FRAME_WIDTH, config.CAM_W)
    c.set(cv2.CAP_PROP_FRAME_HEIGHT, config.CAM_H)
    c.set(cv2.CAP_PROP_FPS, config.CAM_FPS)
    c.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if _fourcc(c) != "MJPG":
        # avec DirectShow certains pilotes n'acceptent MJPG qu'APRÈS la taille
        c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        c.set(cv2.CAP_PROP_FPS, config.CAM_FPS)
    if verbeux:
        print("Caméra : {}x{} {:.0f} fps annoncés, format {}".format(
            int(c.get(cv2.CAP_PROP_FRAME_WIDTH)), int(c.get(cv2.CAP_PROP_FRAME_HEIGHT)),
            c.get(cv2.CAP_PROP_FPS), _fourcc(c)))


def _fourcc(c):
    f = int(c.get(cv2.CAP_PROP_FOURCC))
    return "".join(chr((f >> 8 * i) & 0xFF) for i in range(4))


def choixMemorise():
    """(index, nom, suffixe de profil) d'après reglage_camera.json ; si le nom mémorisé
    est retrouvé à un autre numéro (Windows a renuméroté), c'est ce numéro qui est pris."""
    v = config.lire("camera")
    index = int(v.get("index", 0))
    nom = v.get("nom", "")
    suffixe = v.get("profil", "")
    noms = nomsCameras()
    if nom and noms:
        if index < len(noms) and noms[index] == nom:
            pass
        elif nom in noms:
            nouv = noms.index(nom)
            print(f"Caméra « {nom} » retrouvée au numéro {nouv} (au lieu de {index})")
            index = nouv
        else:
            print(f"⚠ Caméra « {nom} » introuvable : numéro {index} utilisé")
    return index, nom, suffixe


def memoriserChoix(index, nom, suffixe):
    v = config.lire("camera")
    v.update(index=int(index), nom=nom or "", profil=suffixe or "")
    config.ecrire("camera", v)


# ======================================================================================
class Camera:
    def __init__(self, index=0, source=None, nom=""):
        """source : objet de type cv2.VideoCapture déjà ouvert (tests, simulation)."""
        self.cap = None
        self.ok = False
        self.index = index
        self.nom = nom or f"caméra {index}"
        self.mono = None             # déterminé sur la première image
        self.taille = None
        self.verrou = threading.Lock()
        self.fps = 0.0               # débit réel de la caméra (images lues + jetées)
        self.jetees = 0.0            # images jetées par lecture (moyenne glissante)
        self._n, self._tStat = 0, time.time()
        self.image = None            # dernière image brute (calibrations)
        self.num = 0
        try:
            if source is not None:
                self.cap = source
            else:
                self.cap = cv2.VideoCapture(index, BACKEND)
            if self.cap.isOpened():
                if source is None:
                    _configurerCapture(self.cap)
                self.ok = True
            else:
                print(f"Avertissement : caméra {index} non disponible. L'interface fonctionnera "
                      "sans vidéo (choisir une autre caméra dans « Caméra »).")
        except Exception as e:
            print("Avertissement : caméra non disponible :", e)

    def fourcc(self):
        return _fourcc(self.cap)

    def lire(self):
        """Image la plus récente (BGR), ou None si aucune nouvelle image."""
        if not self.ok:
            return None
        ok, nJ = False, 0
        for _ in range(LECT_JETER_MAX + 1):
            t0 = time.perf_counter()
            ok = self.cap.grab()
            if not ok or time.perf_counter() - t0 >= LECT_FRAICHE:
                break
            nJ += 1
        self.jetees = 0.9 * self.jetees + 0.1 * nJ
        self._n += nJ
        fr = None
        if ok:
            ok, fr = self.cap.retrieve()
        now = time.time()
        if now - self._tStat >= 1.0:
            self.fps = self._n / (now - self._tStat)
            self._n, self._tStat = 0, now
        if not ok or fr is None:
            return None
        self._n += 1
        if self.mono is None:
            self.mono = estMono(fr)
            self.taille = (fr.shape[1], fr.shape[0])
            print(f"Caméra {self.index} ({self.nom}) : {self.taille[0]}x{self.taille[1]}, "
                  + ("monochrome" if self.mono else "couleur"))
        self.image = fr
        self.num += 1
        return fr

    def mesurerDebit(self, n=30):
        """Débit réel de la caméra seule (sans traitement)."""
        if not self.ok:
            return 0.0
        for _ in range(5):
            self.cap.read()
        t0 = time.time()
        for _ in range(n):
            self.cap.read()
        return n / max(time.time() - t0, 1e-6)

    def regler(self, figer, expo, wb):
        """Exposition / balance des blancs manuelles si 'figer', sinon automatiques."""
        if not self.ok:
            return
        try:
            with self.verrou:
                if figer:
                    self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)     # DSHOW : 0.25 = manuel
                    self.cap.set(cv2.CAP_PROP_EXPOSURE, float(expo))
                    self.cap.set(cv2.CAP_PROP_AUTO_WB, 0)
                    self.cap.set(cv2.CAP_PROP_WB_TEMPERATURE, float(wb))
                else:
                    self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.75)     # auto
                    self.cap.set(cv2.CAP_PROP_AUTO_WB, 1)
        except Exception as e:
            print("Réglage caméra refusé par le pilote :", e)

    def ouvrirReglagesPilote(self):
        """Fenêtre de propriétés DirectShow du pilote (Windows)."""
        if self.ok:
            self.cap.set(cv2.CAP_PROP_SETTINGS, 1)

    def liberer(self):
        try:
            if self.cap is not None:
                self.cap.release()
        except Exception:
            pass
        self.ok = False
