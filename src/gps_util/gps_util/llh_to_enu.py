"""
WGS84 geodetic (lat, lon, height) to local ENU conversion.

Matches Gazebo's spherical_coordinates (EARTH_WGS84, ENU). Use a single origin
(lat0, lon0, h0) so that ENU (0, 0, 0) corresponds to that point.
"""

from __future__ import annotations

import math
from typing import Tuple

# WGS84 ellipsoid
_WGS84_A = 6378137.0
_WGS84_E2 = 0.00669437999014


def _ecef_from_llh(lat_rad: float, lon_rad: float, height: float) -> Tuple[float, float, float]:
    """Convert geodetic (lat, lon, h) in radians/metres to ECEF (x, y, z) in metres."""
    sin_lat = math.sin(lat_rad)
    cos_lat = math.cos(lat_rad)
    sin_lon = math.sin(lon_rad)
    cos_lon = math.cos(lon_rad)
    n = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
    x = (n + height) * cos_lat * cos_lon
    y = (n + height) * cos_lat * sin_lon
    z = (n * (1.0 - _WGS84_E2) + height) * sin_lat
    return (x, y, z)


def _enu_from_ecef_delta(
    dx: float, dy: float, dz: float,
    lat0_rad: float, lon0_rad: float,
) -> Tuple[float, float, float]:
    """Convert ECEF delta (from origin) to local ENU at origin (lat0, lon0)."""
    sin_lat = math.sin(lat0_rad)
    cos_lat = math.cos(lat0_rad)
    sin_lon = math.sin(lon0_rad)
    cos_lon = math.cos(lon0_rad)
    # Rotation from ECEF to ENU at (lat0, lon0)
    e = -sin_lon * dx + cos_lon * dy
    n = -sin_lat * cos_lon * dx - sin_lat * sin_lon * dy + cos_lat * dz
    u = cos_lat * cos_lon * dx + cos_lat * sin_lon * dy + sin_lat * dz
    return (e, n, u)


def llh_to_enu(
    lat_deg: float, lon_deg: float, height: float,
    lat0_deg: float, lon0_deg: float, h0: float,
) -> Tuple[float, float, float]:
    """
    Convert WGS84 (lat, lon, height) to local ENU (east, north, up) in metres.

    Origin is (lat0_deg, lon0_deg, h0). Angles in degrees, heights in metres.
    Returns (east, north, up).
    """
    lat_rad = math.radians(lat_deg)
    lon_rad = math.radians(lon_deg)
    lat0_rad = math.radians(lat0_deg)
    lon0_rad = math.radians(lon0_deg)
    x, y, z = _ecef_from_llh(lat_rad, lon_rad, height)
    x0, y0, z0 = _ecef_from_llh(lat0_rad, lon0_rad, h0)
    return _enu_from_ecef_delta(x - x0, y - y0, z - z0, lat0_rad, lon0_rad)


def enu_to_llh(
    east: float, north: float, up: float,
    lat0_deg: float, lon0_deg: float, h0: float,
) -> Tuple[float, float, float]:
    """
    Convert local ENU (east, north, up) in metres to WGS84 (lat_deg, lon_deg, height).

    Origin is (lat0_deg, lon0_deg, h0). Returns (latitude_deg, longitude_deg, height_m).
    """
    lat0_rad = math.radians(lat0_deg)
    lon0_rad = math.radians(lon0_deg)
    # Rotation from ENU to ECEF delta at (lat0, lon0)
    sin_lat = math.sin(lat0_rad)
    cos_lat = math.cos(lat0_rad)
    sin_lon = math.sin(lon0_rad)
    cos_lon = math.cos(lon0_rad)
    dx = -sin_lon * east - sin_lat * cos_lon * north + cos_lat * cos_lon * up
    dy = cos_lon * east - sin_lat * sin_lon * north + cos_lat * sin_lon * up
    dz = cos_lat * north + sin_lat * up
    x0, y0, z0 = _ecef_from_llh(lat0_rad, lon0_rad, h0)
    x, y, z = x0 + dx, y0 + dy, z0 + dz
    # ECEF to geodetic (iterative)
    p = math.sqrt(x * x + y * y)
    lon_rad = math.atan2(y, x)
    lat_rad = math.atan2(z, p * (1.0 - _WGS84_E2))
    for _ in range(10):
        sin_lat = math.sin(lat_rad)
        n = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
        lat_rad = math.atan2(z + _WGS84_E2 * n * sin_lat, p)
    height = p / math.cos(lat_rad) - n
    return (math.degrees(lat_rad), math.degrees(lon_rad), height)
