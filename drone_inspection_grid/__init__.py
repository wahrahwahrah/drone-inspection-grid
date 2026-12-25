"""drone-inspection-grid: GSD math and grid mission planning for drone inspections."""

from .grid import (
    FlightLine,
    LocalProjection,
    Mission,
    Waypoint,
    bbox_to_polygon,
    build_mission,
)
from .optics import CameraSpec, Footprint, altitude_for_gsd, footprint_for, gsd_cm_per_px
from .presets import PRESETS, get_preset

__version__ = "0.1.0"

__all__ = [
    "CameraSpec",
    "FlightLine",
    "Footprint",
    "LocalProjection",
    "Mission",
    "PRESETS",
    "Waypoint",
    "__version__",
    "altitude_for_gsd",
    "bbox_to_polygon",
    "build_mission",
    "footprint_for",
    "get_preset",
    "gsd_cm_per_px",
]
