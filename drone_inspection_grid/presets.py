"""Built-in camera presets.

Values are the physical sensor size and focal length published for the wide
4/3 CMOS camera used by the DJI Mavic 3E / Mavic 3M and the wide camera of
the Mavic 3 Pro. Always confirm against your own aircraft's spec sheet or
EXIF data, and pass ``--sensor``, ``--res`` and ``--focal`` for any other
camera.
"""

from __future__ import annotations

from typing import Dict, Optional

from .optics import CameraSpec

_M3_WIDE = dict(
    sensor_width_mm=17.3,
    sensor_height_mm=13.0,
    image_width_px=5280,
    image_height_px=3956,
    focal_length_mm=12.29,
)

PRESETS: Dict[str, CameraSpec] = {
    "mavic-3e-wide": CameraSpec(
        name="DJI Mavic 3E / 3M wide camera (24 mm equiv)",
        notes="4/3 CMOS, 20 MP, 24 mm equivalent",
        **_M3_WIDE,
    ),
    "mavic-3-pro-wide": CameraSpec(
        name="DJI Mavic 3 Pro wide camera (24 mm equiv)",
        notes="4/3 CMOS, 20 MP, 24 mm equivalent",
        **_M3_WIDE,
    ),
}


def get_preset(name: str) -> CameraSpec:
    try:
        return PRESETS[name]
    except KeyError:
        known = ", ".join(sorted(PRESETS))
        raise KeyError(f"unknown camera preset {name!r}; choose one of: {known}") from None


def parse_size(text: str) -> tuple[float, float]:
    """Parse ``"17.3x13.0"`` into ``(17.3, 13.0)``."""

    cleaned = text.lower().replace("×", "x").replace(" ", "")
    parts = cleaned.split("x")
    if len(parts) != 2:
        raise ValueError(f"expected WIDTHxHEIGHT, got {text!r}")
    w, h = float(parts[0]), float(parts[1])
    if w <= 0 or h <= 0:
        raise ValueError(f"dimensions must be positive, got {text!r}")
    return w, h


def parse_resolution(text: str) -> tuple[int, int]:
    w, h = parse_size(text)
    if w != int(w) or h != int(h):
        raise ValueError(f"resolution must be whole pixels, got {text!r}")
    return int(w), int(h)


def build_camera(
    preset: Optional[str] = None,
    sensor: Optional[str] = None,
    resolution: Optional[str] = None,
    focal_mm: Optional[float] = None,
) -> CameraSpec:
    """Resolve CLI camera options into a :class:`CameraSpec`.

    A preset can be overridden field by field (for example another resolution
    of the same sensor).
    """

    base: Optional[CameraSpec] = get_preset(preset) if preset else None
    if base is None and not (sensor and resolution and focal_mm):
        raise ValueError(
            "provide --camera PRESET or all of --sensor, --res and --focal"
        )
    sensor_w, sensor_h = parse_size(sensor) if sensor else (base.sensor_width_mm, base.sensor_height_mm)
    res_w, res_h = parse_resolution(resolution) if resolution else (base.image_width_px, base.image_height_px)
    focal = float(focal_mm) if focal_mm is not None else base.focal_length_mm
    name = base.name if base is not None and not (sensor or resolution or focal_mm) else "Custom camera"
    return CameraSpec(
        name=name,
        sensor_width_mm=sensor_w,
        sensor_height_mm=sensor_h,
        image_width_px=res_w,
        image_height_px=res_h,
        focal_length_mm=focal,
        notes=base.notes if base is not None else "",
    )
