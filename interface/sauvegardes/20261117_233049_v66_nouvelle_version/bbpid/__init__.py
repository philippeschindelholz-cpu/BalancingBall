# -*- coding: utf-8 -*-
"""Ball Balancing PID — v66, version propre (paquet bbpid).

Organisation :
    config.py       chemins, constantes, lecture / écriture des réglages json
    cinematique.py  data.txt -> angles des 3 servos pour une inclinaison (alpha, beta)
    camera.py       caméra (DirectShow, MJPG 120 im/s), lecture de l'image la plus fraîche
    vision.py       correction objectif + perspective + rotation, détection de la balle
                    (couleur, forme, diamètre)
    servos.py       liaison série, profil de mouvement, compensation du jeu, saut, offsets
    regulation.py   PID, anticipation, zone morte, collage, trajectoires, orientation des axes
    accel.py        accéléromètre ADXL335 : zéro, orientation, niveau AUTO, jeu des servos,
                    niveau corrigé en continu, cascade, chocs (atterrissages)
    dribble.py      sauts répétés, rebond continu (atterrissages vus par l'accéléromètre)
    journal.py      enregistrement CSV
    boucle.py       traitement d'une image : vision -> régulation -> servos (sans Tk)
    sauvegardes.py  sauvegarde / restauration des réglages
    calib_axes.py   calibration des axes caméra <-> plateau (avec la balle)
    ihm/            interface Tk (fenêtre unique à pages, fenêtres Rebond / accéléromètre)
"""

VERSION = "2026-11-17 v66 (version propre : micro et calibration du jeu par la balle retirés, pages Niveau et Axes séparées)"
