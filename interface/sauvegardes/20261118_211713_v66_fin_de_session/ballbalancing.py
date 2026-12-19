# -*- coding: utf-8 -*-
"""Ball Balancing PID — lanceur de la version restructurée (dossier bbpid/).

Lancer :  python ballbalancing.py      (ou double-clic sur LANCER.bat)
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from bbpid.ihm.fenetre import main  # noqa: E402

if __name__ == "__main__":
    main()
