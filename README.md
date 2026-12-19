# Ball Balancing PID

Plateau à trois servos qui maintient une balle en équilibre, piloté par une caméra et un régulateur PID en Python. Projet personnel, pièces imprimées en 3D.

## Principe

1. Une caméra filme le plateau par-dessus.
2. Le programme Python (OpenCV) repère la balle et calcule sa position.
3. Un régulateur PID calcule l'inclinaison nécessaire du plateau.
4. Un Arduino Leonardo reçoit les consignes et commande les trois servos (moteurs A, B, C).

## Matériel

| Élément | Modèle |
|---|---|
| Servos | 3 × AMXRacing 6208MG (Amewi) |
| Microcontrôleur | Arduino Leonardo (portage ESP32 envisagé) |
| Caméra | Arducam B0332 (OV9281, obturateur global, USB) ou webcam classique |
| Accéléromètre (option) | Adafruit ADXL335, sous le plateau |
| Éclairage | Anneau de 8 LED WS2812 |
| Rotules | Billes d'acier Ø10 mm + aimants NdFeB |
| Impression 3D | Bambu Lab A1, puis Bambu Lab P2S Combo |

## Logiciel

- `interface.py` : interface principale (fenêtre à onglets : vidéo, régulation, calibration, tableau de bord)
- `plateau_avec_alveoles.py` : génération paramétrique du plateau en STL (trimesh, manifold3d)
- Sketch Arduino : commande des servos et lecture de l'accéléromètre

### Installation

Python 3.12 recommandé (3.14 incompatible avec certaines bibliothèques scientifiques).

```bash
python -m venv venv
venv\Scripts\activate
pip install opencv-python numpy scipy matplotlib pyserial trimesh manifold3d shapely
```

### Lancement

```bash
python interface.py
```

## Fonctions principales

- Détection de la balle par blob, avec contrôle du diamètre
- Arrêt automatique si la balle sort du plateau
- Compensation du jeu mécanique des servos
- Calibration de l'objectif au damier
- Sélection de la caméra dans l'interface
- Mode rebond piloté par l'accéléromètre (expérimental)

## Versions du montage

- **V1** : base et pied caméra séparés
- **V2** : base refaite, passages de câbles, accéléromètre sous le plateau, pied caméra détaché de la base

## Référence

Inspiré du projet [JohanLink / Ball-Balancing-PID-System](https://github.com/JohanLink/Ball-Balancing-PID-System).

## Auteur

Philippe Schindelholz
