# -*- coding: utf-8 -*-
"""Sauvegardes des réglages : sauvegardes/AAAAMMJJ_HHMMSS_<version>_<raison>/

Contient tous les reglage_*.json, calibration.npz, une copie du code (dossier bbpid
+ lanceur) et resume.txt. Automatique au premier lancement d'une nouvelle version et
à chaque fermeture (les 30 dernières sauvegardes auto sont gardées)."""
import glob
import os
import shutil
import time

from . import VERSION, config

AUTO_MAX = 30
AUTO_SUFFIXES = ("_fin_de_session", "_avant_restauration")


def fichiersReglages():
    f = sorted(glob.glob(os.path.join(config.DOSSIER, "reglage_*.json")))
    # calibration.npz et celles des autres caméras (v64), pas les copies « _avant_ »
    f += sorted(p for p in glob.glob(os.path.join(config.DOSSIER, "calibration*.npz"))
                if "_avant_" not in os.path.basename(p))
    return f


def _versionCourte():
    p = VERSION.split()
    return p[1] if len(p) > 1 else "v"


def sauvegarder(raison="manuel", resume=None):
    """resume : liste de lignes en plus (gains, offsets…). Renvoie le dossier ou None."""
    nom = time.strftime("%Y%m%d_%H%M%S") + f"_{_versionCourte()}_{raison}"
    dossier = os.path.join(config.SAUVEGARDES, nom)
    try:
        os.makedirs(dossier, exist_ok=True)
        for f in fichiersReglages():
            shutil.copy2(f, dossier)
        for f in ("ballbalancing.py", "balayage_servos.py"):
            p = os.path.join(config.DOSSIER, f)
            if os.path.isfile(p):
                shutil.copy2(p, dossier)
        code = os.path.dirname(os.path.abspath(__file__))
        shutil.copytree(code, os.path.join(dossier, "bbpid"),
                        ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        lignes = [f"Version : {VERSION}", f"Date : {time.strftime('%Y-%m-%d %H:%M:%S')}",
                  f"Raison : {raison}"] + list(resume or [])
        with open(os.path.join(dossier, "resume.txt"), "w", encoding="utf-8") as fh:
            fh.write("\n".join(lignes) + "\n")
        with open(os.path.join(config.SAUVEGARDES, "derniere_version.txt"), "w",
                  encoding="utf-8") as fh:
            fh.write(VERSION)
        purgerAuto()
        print("Réglages sauvegardés :", nom)
        return dossier
    except Exception as e:
        print("Sauvegarde des réglages impossible :", e)
        return None


def purgerAuto():
    try:
        auto = sorted(d for d in os.listdir(config.SAUVEGARDES)
                      if os.path.isdir(os.path.join(config.SAUVEGARDES, d))
                      and d.endswith(AUTO_SUFFIXES))
        for d in auto[:-AUTO_MAX]:
            shutil.rmtree(os.path.join(config.SAUVEGARDES, d), ignore_errors=True)
    except Exception:
        pass


def siNouvelleVersion(resume=None):
    try:
        with open(os.path.join(config.SAUVEGARDES, "derniere_version.txt"), encoding="utf-8") as fh:
            if fh.read().strip() == VERSION:
                return None
    except FileNotFoundError:
        pass
    return sauvegarder("nouvelle_version", resume)


def liste():
    """Noms des sauvegardes, la plus récente d'abord."""
    if not os.path.isdir(config.SAUVEGARDES):
        return []
    return sorted((d for d in os.listdir(config.SAUVEGARDES)
                   if os.path.isdir(os.path.join(config.SAUVEGARDES, d))), reverse=True)


def resume(nom):
    try:
        with open(os.path.join(config.SAUVEGARDES, nom, "resume.txt"), encoding="utf-8") as fh:
            return fh.read().strip()
    except Exception:
        return "(pas de résumé)"


def restaurer(nom, resumeActuel=None):
    """Remet les réglages d'une sauvegarde (pas le code) ; renvoie le nombre de fichiers."""
    src = os.path.join(config.SAUVEGARDES, nom)
    sauvegarder("avant_restauration", resumeActuel)
    n = 0
    for f in (glob.glob(os.path.join(src, "reglage_*.json"))
              + [p for p in glob.glob(os.path.join(src, "calibration*.npz"))
                 if "_avant_" not in os.path.basename(p)]):
        shutil.copy2(f, config.DOSSIER)
        n += 1
    print(f"Restauration : {n} fichiers de {nom}")
    return n
