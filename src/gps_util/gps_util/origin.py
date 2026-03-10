"""Load GPS origin (lat0, lon0, h0) from YAML or use default (Peckham)."""

from __future__ import annotations

import os
from typing import Tuple

# Default: Peckham, London SE15 6JG (matches outdoor_world.sdf)
DEFAULT_LAT_DEG = 51.4777
DEFAULT_LON_DEG = -0.0756
DEFAULT_ELEVATION_M = 15.0


def load_origin_from_yaml(path: str) -> Tuple[float, float, float]:
    """
    Load (latitude_deg, longitude_deg, elevation_m) from a YAML file.

    Expected keys: latitude_deg, longitude_deg, elevation (or elevation_m).
    Returns (lat_deg, lon_deg, height_m).
    """
    try:
        import yaml
    except ImportError:
        raise ImportError("python3-yaml required for load_origin_from_yaml")
    with open(path, "r") as f:
        data = yaml.safe_load(f)
    if not data:
        return (DEFAULT_LAT_DEG, DEFAULT_LON_DEG, DEFAULT_ELEVATION_M)
    lat = float(data.get("latitude_deg", DEFAULT_LAT_DEG))
    lon = float(data.get("longitude_deg", DEFAULT_LON_DEG))
    elev = data.get("elevation", data.get("elevation_m", DEFAULT_ELEVATION_M))
    return (lat, lon, float(elev))


def get_origin(
    yaml_path: str | None = None,
) -> Tuple[float, float, float]:
    """
    Get GPS origin (lat_deg, lon_deg, height_m).

    If yaml_path is set and the file exists, load from it; otherwise use default.
    """
    if yaml_path and os.path.isfile(yaml_path):
        return load_origin_from_yaml(yaml_path)
    return (DEFAULT_LAT_DEG, DEFAULT_LON_DEG, DEFAULT_ELEVATION_M)
