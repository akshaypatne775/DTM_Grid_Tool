import json
import logging
from pathlib import Path


CONFIG_FILE = Path(__file__).resolve().parent / "config.json"
LOG_FILE = Path(__file__).resolve().parent / "process_log.txt"


DEFAULT_CONFIG = {
    "DEFAULT_GRID_SIZE": 5.0,
    "TARGET_AREA_SQKM": 0.8,
    "SAFETY_BUFFER_M": 30,
    "INTERNAL_OVERLAP_M": 15,
    "OFFSET_DIST": 30,
    "EXTENSION_DIST": 30,
    "OVERPASS_API_URL": "http://overpass-api.de/api/interpreter",
    "OPEN_ELEVATION_API_URL": "https://api.open-elevation.com/api/v1/lookup",
}


def load_config():
    try:
        with CONFIG_FILE.open("r", encoding="utf-8") as fh:
            loaded = json.load(fh)
        if not isinstance(loaded, dict):
            raise ValueError("config.json root must be an object")
        cfg = DEFAULT_CONFIG.copy()
        cfg.update(loaded)
        return cfg
    except Exception:
        return DEFAULT_CONFIG.copy()


def setup_logger(name):
    logger = logging.getLogger(name)
    if logger.handlers:
        return logger

    logger.setLevel(logging.INFO)
    handler = logging.FileHandler(LOG_FILE, encoding="utf-8")
    handler.setFormatter(
        logging.Formatter("%(asctime)s | %(levelname)s | %(name)s | %(message)s")
    )
    logger.addHandler(handler)
    logger.propagate = False
    return logger
