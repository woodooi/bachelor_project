import sys
import os

# --- ПАРАМЕТРИ ЗВ'ЯЗКУ ---
BAUD_RATE = 115200 
STEPS_PER_REV = 3200

# --- ГЕОГРАФІЧНІ ДАНІ (Lviv за дефолтом) ---
LAT, LON, ALT = 49.83, 24.02, 296 


def resource_path(relative_path):
    """ Отримує абсолютний шлях до ресурсу для dev та PyInstaller """
    try:
        base_path = sys._MEIPASS
    except Exception:
        base_path = os.path.abspath(".")
    return os.path.join(base_path, relative_path)
