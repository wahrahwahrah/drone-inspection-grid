"""Optical geometry: ground sample distance (GSD), footprint and overlap spacing.

All formulas assume a nadir (straight-down) camera and a flat ground plane.
That is the standard assumption for facade, wall and deck inspections; add the
height difference between take-off point and surface when the site is sloped.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


def _positive(name: str, value: float) -> float:
    if value is None or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be a positive number, got {value!r}")
    return float(value)


@dataclass(frozen=True)
class CameraSpec:
    """Physical camera parameters needed to compute GSD.

    ``focal_length_mm`` is the real (not 35 mm equivalent) focal length,
    measured against ``sensor_width_mm``.
    """

    name: str
    sensor_width_mm: float
    sensor_height_mm: float
    image_width_px: int
    image_height_px: int
    focal_length_mm: float
    notes: str = ""

    def __post_init__(self) -> None:
        _positive("sensor_width_mm", self.sensor_width_mm)
        _positive("sensor_height_mm", self.sensor_height_mm)
        _positive("image_width_px", self.image_width_px)
        _positive("image_height_px", self.image_height_px)
        _positive("focal_length_mm", self.focal_length_mm)

    @property
    def megapixels(self) -> float:
        return self.image_width_px * self.image_height_px / 1_000_000.0

    @property
    def crop_factor(self) -> float:
        """Diagonal-based crop factor relative to a 36 x 24 mm full frame."""
        diagonal = math.hypot(self.sensor_width_mm, self.sensor_height_mm)
        return math.hypot(36.0, 24.0) / diagonal

    @property
    def focal_length_equiv_mm(self) -> float:
        return self.focal_length_mm * self.crop_factor

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "sensor_width_mm": self.sensor_width_mm,
            "sensor_height_mm": self.sensor_height_mm,
            "image_width_px": self.image_width_px,
            "image_height_px": self.image_height_px,
            "focal_length_mm": self.focal_length_mm,
            "megapixels": round(self.megapixels, 2),
            "focal_length_equiv_mm": round(self.focal_length_equiv_mm, 2),
            "notes": self.notes,
        }


def gsd_cm_per_px(
    *,
    altitude_m: float,
    sensor_width_mm: float,
    image_width_px: int,
    focal_length_mm: float,
) -> float:
    """Ground sample distance in centimetres per pixel.

    GSD = (sensor_width / image_width) * (altitude / focal_length)
    """

    altitude_m = _positive("altitude_m", altitude_m)
    sensor_width_mm = _positive("sensor_width_mm", sensor_width_mm)
    image_width_px = _positive("image_width_px", image_width_px)
    focal_length_mm = _positive("focal_length_mm", focal_length_mm)
    return (sensor_width_mm / image_width_px) * (altitude_m / focal_length_mm) * 100.0


def camera_gsd(camera: CameraSpec, altitude_m: float) -> float:
    """GSD in cm/px for a :class:`CameraSpec` at the given height above ground."""

    return gsd_cm_per_px(
        altitude_m=altitude_m,
        sensor_width_mm=camera.sensor_width_mm,
        image_width_px=camera.image_width_px,
        focal_length_mm=camera.focal_length_mm,
    )


def altitude_for_gsd(
    target_gsd_cm: float,
    *,
    sensor_width_mm: float,
    image_width_px: int,
    focal_length_mm: float,
) -> float:
    """Height above ground (metres) that yields ``target_gsd_cm``."""

    target_gsd_cm = _positive("target_gsd_cm", target_gsd_cm)
    sensor_width_mm = _positive("sensor_width_mm", sensor_width_mm)
    image_width_px = _positive("image_width_px", image_width_px)
    focal_length_mm = _positive("focal_length_mm", focal_length_mm)
    return (target_gsd_cm / 100.0) * image_width_px * focal_length_mm / sensor_width_mm


def camera_altitude_for_gsd(camera: CameraSpec, target_gsd_cm: float) -> float:
    return altitude_for_gsd(
        target_gsd_cm,
        sensor_width_mm=camera.sensor_width_mm,
        image_width_px=camera.image_width_px,
        focal_length_mm=camera.focal_length_mm,
    )


@dataclass(frozen=True)
class Footprint:
    """Ground footprint of one photo at nadir."""

    across_m: float
    along_m: float
    gsd_cm_per_px: float
    altitude_m: float
    orientation: str


def footprint_for(camera: CameraSpec, altitude_m: float, orientation: str = "landscape") -> Footprint:
    """Footprint of a nadir photo.

    ``across_m`` is perpendicular to the flight line, ``along_m`` is parallel
    to it. ``landscape`` maps image width to the across-track side,
    ``portrait`` swaps the two (use portrait when a sensor is much wider than
    it is tall and the payload camera is turned 90 degrees).
    """

    if orientation not in ("landscape", "portrait"):
        raise ValueError("orientation must be 'landscape' or 'portrait'")
    gsd = camera_gsd(camera, altitude_m)
    gsd_m = gsd / 100.0
    width_m = camera.image_width_px * gsd_m
    height_m = camera.image_height_px * gsd_m
    across, along = (width_m, height_m) if orientation == "landscape" else (height_m, width_m)
    return Footprint(
        across_m=across,
        along_m=along,
        gsd_cm_per_px=gsd,
        altitude_m=float(altitude_m),
        orientation=orientation,
    )


@dataclass(frozen=True)
class OverlapPlan:
    """Line spacing and trigger distance derived from overlap settings."""

    footprint: Footprint
    front_overlap: float
    side_overlap: float
    line_spacing_m: float
    trigger_distance_m: float

    def photos_for_area(self, length_m: float, width_m: float) -> int:
        """Rough photo count for a rectangle, before polygon clipping."""

        length_m = _positive("length_m", length_m)
        width_m = _positive("width_m", width_m)
        lines = max(1, math.ceil(width_m / self.line_spacing_m - 1e-9))
        per_line = max(1, math.ceil(length_m / self.trigger_distance_m - 1e-9) + 1)
        return lines * per_line


def overlap_plan(
    footprint: Footprint,
    front_overlap: float,
    side_overlap: float,
) -> OverlapPlan:
    """Convert overlap percentages (fractions in 0..1) into ground distances.

    * side overlap shrinks the distance between flight lines
      (``line_spacing = across_m * (1 - side_overlap)``)
    * front overlap shrinks the distance between triggers
      (``trigger_distance = along_m * (1 - front_overlap)``)
    """

    for label, value in (("front_overlap", front_overlap), ("side_overlap", side_overlap)):
        if not 0.0 <= value < 1.0:
            raise ValueError(f"{label} must be a fraction in [0, 1), got {value!r}")
    return OverlapPlan(
        footprint=footprint,
        front_overlap=front_overlap,
        side_overlap=side_overlap,
        line_spacing_m=footprint.across_m * (1.0 - side_overlap),
        trigger_distance_m=footprint.along_m * (1.0 - front_overlap),
    )
