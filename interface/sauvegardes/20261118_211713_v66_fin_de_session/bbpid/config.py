# -*- coding: utf-8 -*-
"""Chemins, constantes communes et fichiers de réglages (json).

Les fichiers de réglages sont ceux d'interface.py (mêmes noms, mêmes clés) : la
nouvelle version reprend les réglages existants sans conversion.
"""
import json
import os

# Dossier du projet : celui qui contient ballbalancing.py, data.txt et les reglage_*.json
DOSSIER = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.path.join(DOSSIER, "logs")
SAUVEGARDES = os.path.join(DOSSIER, "sauvegardes")

FICHIERS = {
    "data": "data.txt",
    "calibration": "calibration.npz",
    "video": "reglage_video.json",
    "perspective": "reglage_perspective.json",
    "rotation": "reglage_rotation.json",
    "axes": "reglage_axes.json",
    "gains": "reglage_gains.json",
    "jeu": "reglage_jeu.json",
    "regulation": "reglage_regulation.json",
    "profil": "reglage_profil.json",
    "cible": "reglage_cible.json",
    "trajectoire": "reglage_trajectoire.json",
    "saut": "reglage_saut.json",
    "offsets": "reglage_offsets.json",
    "ihm": "reglage_ihm.json",
    "camera": "reglage_camera.json",
    "accel": "reglage_accel.json",
    "plateau": "reglage_plateau.json",
}

# v64 : réglages PROPRES À CHAQUE CAMÉRA (objectif, perspective, rotation, couleur de la
# balle / exposition). La caméra principale (Arducam) garde les noms historiques ; une
# autre caméra (webcam…) a ses fichiers suffixés : calibration_webcam.npz,
# reglage_video_webcam.json… L'orientation des axes (phi0) reste commune.
SPECIFIQUES_CAMERA = ("calibration", "perspective", "rotation", "video")
PROFIL = {"suffixe": ""}


def cheminProfil(nom, suffixe):
    f = FICHIERS.get(nom, nom)
    if nom in SPECIFIQUES_CAMERA and suffixe:
        base, ext = os.path.splitext(f)
        f = f"{base}_{suffixe}{ext}"
    return os.path.join(DOSSIER, f)


def chemin(nom):
    """Chemin complet d'un fichier du projet (nom court de FICHIERS ou nom de fichier) ;
    pour les réglages propres à la caméra, celui du profil de la caméra choisie."""
    return cheminProfil(nom, PROFIL["suffixe"])


def lire(nom, defaut=None):
    """Contenu d'un réglage json, ou `defaut` (dict vide) s'il n'existe pas / est illisible."""
    try:
        with open(chemin(nom), "r", encoding="utf-8") as f:
            return json.load(f)
    except FileNotFoundError:
        return {} if defaut is None else defaut
    except Exception as e:
        print(f"Lecture {FICHIERS.get(nom, nom)} impossible :", e)
        return {} if defaut is None else defaut


def ecrire(nom, valeurs):
    try:
        with open(chemin(nom), "w", encoding="utf-8") as f:
            json.dump(valeurs, f, indent=2)
        return True
    except Exception as e:
        print(f"Sauvegarde {FICHIERS.get(nom, nom)} impossible :", e)
        return False


# --- Image ----------------------------------------------------------------------
CAM_W, CAM_H = 640, 480
CAM_FPS = 120             # Arducam B0332 (OV9281, obturateur global), MJPG
CAM_MONO = True           # caméra monochrome : la détection se fait sur V (luminosité)
IMG = 480                 # image du plateau : carré IMG x IMG
CX = CY = 240             # centre du plateau dans l'image
PLATEAU_R_IMG = 220       # rayon du plateau dans l'image corrigée (px)
# v65 : diamètre réel du plateau (reglage_plateau.json, page Outils) : Ø270 d'origine,
# Ø250 pour le plateau v3 imprimable sur une Bambu Lab P2S (256 × 256 mm). Le bord du
# plateau est toujours ramené à PLATEAU_R_IMG px par la perspective : seule l'échelle
# mm/px change (zone morte, rayon du cercle, graphiques en mm).
def _diametrePlateau():
    try:
        with open(os.path.join(DOSSIER, "reglage_plateau.json"), encoding="utf-8") as f:
            d = float(json.load(f).get("diametre_mm", 270.0))
        return d if 100.0 <= d <= 400.0 else 270.0
    except (OSError, ValueError, AttributeError):
        return 270.0


PLATEAU_D_MM = _diametrePlateau()
MM_PAR_PX = PLATEAU_D_MM / 2 / PLATEAU_R_IMG     # Ø270 mm = 440 px -> 0,614 mm/px
PX_PAR_MM = PLATEAU_R_IMG / (PLATEAU_D_MM / 2)

# --- Affichage --------------------------------------------------------------------
AFF_HZ = 30               # vidéo affichée au plus (le traitement suit la caméra, jusqu'à 120 im/s)
AFF_PART = 0.20           # v64 : l'affichage vidéo prend au plus ~20 % du temps de boucle
AFF_LEGER_MS = 20.0       # au-delà (par image affichée) : affichage allégé (sans mise à l'échelle fine)
GRAPH_PART = 0.15         # graphiques : au plus ~15 % du temps de boucle
GRAPH_HZ = 30             # graphique
MOT_HZ = 15               # graphique moteurs
