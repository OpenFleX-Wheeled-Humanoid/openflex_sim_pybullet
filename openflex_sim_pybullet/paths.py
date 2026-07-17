from __future__ import annotations

from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parent
MODEL_PATH = PACKAGE_ROOT / "models" / "openflex_pybullet.urdf"
COLLISION_MODEL_PATH = PACKAGE_ROOT / "models" / "openflex_pybullet_collision.urdf"
ASSETS_DIR = PACKAGE_ROOT / "assets"
