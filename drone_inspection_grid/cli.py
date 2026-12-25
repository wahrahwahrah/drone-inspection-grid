"""Command line interface for drone-inspection-grid."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

from . import __version__
from .export import write_all
from .grid import bbox_to_polygon, build_mission, validate_polygon
from .optics import camera_altitude_for_gsd, camera_gsd, footprint_for, overlap_plan
from .presets import PRESETS, build_camera

LonLat = Tuple[float, float]


# ---------------------------------------------------------------------------
# Argument helpers
# ---------------------------------------------------------------------------


def _add_camera_args(parser: argparse.ArgumentParser) -> None:
    group = parser.add_argument_group("camera")
    group.add_argument("--camera", choices=sorted(PRESETS), help="built-in camera preset")
    group.add_argument("--sensor", metavar="WxH", help="sensor size in mm, e.g. 17.3x13.0")
    group.add_argument("--res", metavar="WxH", help="image size in pixels, e.g. 5280x3956")
    group.add_argument("--focal", type=float, metavar="MM", help="physical focal length in mm, e.g. 12.29")


def _camera_from_args(args: argparse.Namespace):
    return build_camera(preset=args.camera, sensor=args.sensor, resolution=args.res, focal_mm=args.focal)


def parse_bbox_text(text: str) -> List[LonLat]:
    parts = [p.strip() for p in text.split(",")]
    if len(parts) != 4:
        raise ValueError("--bbox expects MIN_LON,MIN_LAT,MAX_LON,MAX_LAT (GeoJSON order)")
    try:
        min_lon, min_lat, max_lon, max_lat = (float(p) for p in parts)
    except ValueError:
        raise ValueError(f"--bbox values must be numbers, got {text!r}") from None
    return bbox_to_polygon(min_lon, min_lat, max_lon, max_lat)


def parse_polygon_text(text: str) -> List[LonLat]:
    pts: List[LonLat] = []
    for chunk in text.split(";"):
        chunk = chunk.strip()
        if not chunk:
            continue
        parts = chunk.split(",")
        if len(parts) != 2:
            raise ValueError(f"--polygon vertices must be lon,lat pairs, got {chunk!r}")
        pts.append((float(parts[0]), float(parts[1])))
    return validate_polygon(pts)


def polygon_from_json(data) -> List[LonLat]:
    if isinstance(data, list):
        return validate_polygon(data)
    if isinstance(data, dict):
        if "bbox" in data:
            box = data["bbox"]
            if len(box) != 4:
                raise ValueError("'bbox' must be [min_lon, min_lat, max_lon, max_lat]")
            return bbox_to_polygon(*(float(v) for v in box))
        if "polygon" in data:
            return validate_polygon(data["polygon"])
        if data.get("type") == "Feature":
            return polygon_from_json(data.get("geometry"))
        if data.get("type") == "Polygon":
            rings = data.get("coordinates") or []
            if not rings:
                raise ValueError("GeoJSON Polygon has no coordinates")
            return validate_polygon(rings[0])
        if "geometry" in data:
            return polygon_from_json(data["geometry"])
    raise ValueError(
        "area file must be [[lon,lat],...], a GeoJSON Polygon/Feature, or an object with 'bbox' or 'polygon'"
    )


def _fmt(value: float, digits: int = 2) -> str:
    return f"{value:,.{digits}f}"


def _print_kv(rows: Sequence[Tuple[str, str]]) -> None:
    width = max(len(k) for k, _ in rows) + 2
    for key, value in rows:
        print(f"{(key + ':'):<{width}} {value}")


# ---------------------------------------------------------------------------
# Commands
# ---------------------------------------------------------------------------


def cmd_presets(args: argparse.Namespace) -> int:
    rows = []
    for key, cam in PRESETS.items():
        rows.append((key, f"{cam.name} — {cam.sensor_width_mm:g}×{cam.sensor_height_mm:g} mm, "
                          f"{cam.image_width_px}×{cam.image_height_px} px ({cam.megapixels:.1f} MP), "
                          f"{cam.focal_length_mm:g} mm ({cam.focal_length_equiv_mm:.1f} mm equiv)"))
    for key, text in rows:
        print(f"{key:<18} {text}")
    print("\nFor any other camera pass --sensor WxH_mm --res WxH_px --focal MM.")
    return 0


def cmd_gsd(args: argparse.Namespace) -> int:
    camera = _camera_from_args(args)
    if args.altitude is None and args.target_gsd is None:
        raise ValueError("provide --altitude or --target-gsd")
    if args.altitude is not None and args.target_gsd is not None:
        raise ValueError("use either --altitude or --target-gsd, not both")

    if args.target_gsd is not None:
        altitude = camera_altitude_for_gsd(camera, args.target_gsd)
    else:
        altitude = float(args.altitude)

    gsd = camera_gsd(camera, altitude)
    footprint = footprint_for(camera, altitude, args.orientation)
    plan = overlap_plan(footprint, args.front_overlap / 100.0, args.side_overlap / 100.0)

    if args.json:
        print(
            json.dumps(
                {
                    "camera": camera.to_dict(),
                    "altitude_m": round(altitude, 3),
                    "gsd_cm_per_px": round(gsd, 4),
                    "footprint_across_m": round(footprint.across_m, 3),
                    "footprint_along_m": round(footprint.along_m, 3),
                    "orientation": args.orientation,
                    "front_overlap": args.front_overlap / 100.0,
                    "side_overlap": args.side_overlap / 100.0,
                    "line_spacing_m": round(plan.line_spacing_m, 3),
                    "trigger_distance_m": round(plan.trigger_distance_m, 3),
                },
                indent=2,
            )
        )
        return 0

    rows = [
        ("Camera", f"{camera.name}"),
        (
            "Sensor",
            f"{camera.sensor_width_mm:g} × {camera.sensor_height_mm:g} mm, "
            f"{camera.image_width_px} × {camera.image_height_px} px ({camera.megapixels:.1f} MP), "
            f"{camera.focal_length_mm:g} mm ({camera.focal_length_equiv_mm:.1f} mm equiv)",
        ),
        ("Altitude AGL", f"{altitude:.2f} m" + (f" (solved for target GSD {args.target_gsd:g} cm/px)" if args.target_gsd else "")),
        ("GSD", f"{gsd:.3f} cm/px"),
        ("Footprint", f"{footprint.across_m:.1f} m across × {footprint.along_m:.1f} m along ({args.orientation})"),
        ("Overlap", f"front {args.front_overlap:g}% / side {args.side_overlap:g}%"),
        ("Line spacing", f"{plan.line_spacing_m:.2f} m"),
        ("Trigger distance", f"{plan.trigger_distance_m:.2f} m between photos"),
    ]
    _print_kv(rows)
    return 0


def _resolve_area(args: argparse.Namespace) -> List[LonLat]:
    if args.bbox:
        return parse_bbox_text(args.bbox)
    if args.polygon:
        return parse_polygon_text(args.polygon)
    if args.area_file:
        data = json.loads(Path(args.area_file).read_text(encoding="utf-8"))
        return polygon_from_json(data)
    raise ValueError("provide a survey area with --bbox, --polygon or --area-file")


def cmd_plan(args: argparse.Namespace) -> int:
    camera = _camera_from_args(args)
    if args.altitude is None and args.target_gsd is None:
        raise ValueError("provide --altitude or --target-gsd")
    if args.altitude is not None and args.target_gsd is not None:
        raise ValueError("use either --altitude or --target-gsd, not both")

    polygon = _resolve_area(args)
    mission = build_mission(
        polygon,
        camera,
        altitude_m=args.altitude,
        target_gsd_cm=args.target_gsd,
        heading_deg=args.heading,
        front_overlap=args.front_overlap / 100.0,
        side_overlap=args.side_overlap / 100.0,
        orientation=args.orientation,
        turn_extension_m=args.turn_extension,
        speed_mps=args.speed,
        gimbal_pitch_deg=args.gimbal_pitch,
        min_line_length_m=args.min_line_length,
        name=args.name,
    )
    outputs = write_all(mission, Path(args.out_dir), prefix=args.prefix)

    minutes = mission.estimated_duration_s / 60.0
    rows = [
        ("Mission", mission.name),
        ("Area", f"{_fmt(mission.area_m2, 0)} m²"),
        ("GSD", f"{mission.gsd_cm_per_px:.3f} cm/px at {mission.altitude_m:.2f} m AGL"),
        ("Footprint", f"{mission.footprint_across_m:.1f} m across × {mission.footprint_along_m:.1f} m along"),
        (
            "Overlap",
            f"front {mission.front_overlap * 100:g}% / side {mission.side_overlap * 100:g}% → "
            f"line spacing {mission.line_spacing_m:.2f} m, trigger {mission.trigger_distance_m:.2f} m "
            f"({mission.trigger_interval_s:.1f} s at {mission.speed_mps:g} m/s)",
        ),
        ("Grid", f"{mission.line_count} lines, {mission.photo_count} photos, heading {mission.heading_deg:g}°"),
        (
            "Flight path",
            f"{_fmt(mission.flight_distance_m, 0)} m (transit {_fmt(mission.transit_distance_m, 0)} m), "
            f"≈ {minutes:.1f} min",
        ),
        ("Outputs", " ".join(f"{k}={v}" for k, v in outputs.items())),
    ]
    _print_kv(rows)
    return 0


# ---------------------------------------------------------------------------
# Parser
# ---------------------------------------------------------------------------


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="drone-inspection-grid",
        description="GSD/overlap calculator and inspection grid mission exporter (JSON, CSV, GeoJSON, HTML).",
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    sub = parser.add_subparsers(dest="command", required=True)

    p_presets = sub.add_parser("presets", help="list built-in camera presets")
    p_presets.set_defaults(func=cmd_presets)

    p_gsd = sub.add_parser("gsd", help="compute GSD, footprint and overlap spacing (no mission generated)")
    _add_camera_args(p_gsd)
    p_gsd.add_argument("--altitude", type=float, metavar="M", help="height above ground in metres")
    p_gsd.add_argument("--target-gsd", type=float, metavar="CM", help="solve altitude for this GSD (cm/px)")
    p_gsd.add_argument("--orientation", choices=["landscape", "portrait"], default="landscape")
    p_gsd.add_argument("--front-overlap", type=float, default=80.0, metavar="PCT", help="front overlap percent (default 80)")
    p_gsd.add_argument("--side-overlap", type=float, default=70.0, metavar="PCT", help="side overlap percent (default 70)")
    p_gsd.add_argument("--json", action="store_true", help="print machine-readable JSON")
    p_gsd.set_defaults(func=cmd_gsd)

    p_plan = sub.add_parser("plan", help="plan a grid mission over a survey area and export JSON/CSV/GeoJSON/HTML")
    area = p_plan.add_mutually_exclusive_group(required=True)
    area.add_argument("--bbox", metavar="MIN_LON,MIN_LAT,MAX_LON,MAX_LAT", help="rectangular area (GeoJSON order)")
    area.add_argument("--polygon", metavar="LON,LAT;LON,LAT;...", help="polygon vertices (GeoJSON order)")
    area.add_argument("--area-file", metavar="JSON", help="JSON file: [[lon,lat],...], GeoJSON Polygon/Feature, or {'bbox':[...]}")
    _add_camera_args(p_plan)
    p_plan.add_argument("--altitude", type=float, metavar="M", help="height above ground in metres")
    p_plan.add_argument("--target-gsd", type=float, metavar="CM", help="solve altitude for this GSD (cm/px)")
    p_plan.add_argument("--heading", type=float, default=0.0, metavar="DEG", help="flight line bearing, 0=N, 90=E (default 0)")
    p_plan.add_argument("--front-overlap", type=float, default=80.0, metavar="PCT")
    p_plan.add_argument("--side-overlap", type=float, default=70.0, metavar="PCT")
    p_plan.add_argument("--orientation", choices=["landscape", "portrait"], default="landscape")
    p_plan.add_argument("--turn-extension", type=float, default=5.0, metavar="M", help="lead-in/lead-out per line (default 5)")
    p_plan.add_argument("--speed", type=float, default=3.0, metavar="MPS", help="ground speed (default 3.0)")
    p_plan.add_argument("--gimbal-pitch", type=float, default=-90.0, metavar="DEG")
    p_plan.add_argument("--min-line-length", type=float, default=1.0, metavar="M")
    p_plan.add_argument("--name", default="Drone inspection mission")
    p_plan.add_argument("--out-dir", default="mission-output")
    p_plan.add_argument("--prefix", default="mission", help="file name prefix (default 'mission')")
    p_plan.set_defaults(func=cmd_plan)

    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return int(args.func(args) or 0)
    except KeyError as exc:
        print(f"error: {exc.args[0] if exc.args else exc}", file=sys.stderr)
        return 2
    except (ValueError, OSError, json.JSONDecodeError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
