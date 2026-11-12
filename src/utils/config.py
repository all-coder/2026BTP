from pathlib import Path

import yaml


# load shared robot parameters relative to this file
CONFIG_PATH = Path(__file__).resolve().parents[1] / "config.yaml"
CONFIG = yaml.safe_load(CONFIG_PATH.read_text())
