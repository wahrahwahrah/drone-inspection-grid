"""Lawnmower (grid) flight planning clipped to a survey polygon."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from .optics import (
    CameraSpec,
    OverlapPlan,
    camera_altitude_for_gsd,
    footprint_for,
    overlap_plan,
)

LonLat = Tuple[float, float]  # (longitude, latitude) in WGS84 degrees

SCHEMA = "drone-inspection-grid/mission@1"
CREATED_BY = "drone-inspection-grid"


def _r(value: float, digits: int) -> float:
    return float(round(value, digits))


# ---------------------------------------------------------------------------
# Local tangent-plane projection
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class LocalProjection:
    """Equirectangular local frame centred on the survey area (metres, x=east, y=north).

    Uses the WGS84 series for metres-per-degree. Accurate to well under a
    metre for areas up to a few kilometres across, which covers bridge, wall
    and building inspections.
    """

    lat0: float
    lon0: float
    m_per_deg_lat: float
    m_per_deg_lon: float

    @classmethod
    def from_points(cls, points: Sequence[LonLat]) -> "LocalProjection":
        if not points:
            raise ValueError("need at least one point")
        lon0 = sum(p[0] for p in points) / len(points)
        lat0 = sum(p[1] for p in points) / len(points)
        phi = math.radians(lat0)
        m_per_deg_lat = (
            111132.92
            - 559.82 * math.cos(2 * phi)
            + 1.175 * math.cos(4 * phi)
            - 0.0023 * math.cos(6 * phi)
        )
        m_per_deg_lon = (
            111412.84 * math.cos(phi)
            - 93.5 * math.cos(3 * phi)
            + 0.118 * math.cos(5 * phi)
        )
        return cls(lat0=lat0, lon0=lon0, m_per_deg_lat=m_per_deg_lat, m_per_deg_lon=m_per_deg_lon)

    def to_local(self, lon: float, lat: float) -> Tuple[float, float]:
        return ((lon - self.lon0) * self.m_per_deg_lon, (lat - self.lat0) * self.m_per_deg_lat)

    def to_lonlat(self, x: float, y: float) -> LonLat:
        return (self.lon0 + x / self.m_per_deg_lon, self.lat0 + y / self.m_per_deg_lat)

    def to_dict(self) -> dict:
        return {
            "type": "local-tangent-plane",
            "lat0": self.lat0,
            "lon0": self.lon0,
            "m_per_deg_lat": self.m_per_deg_lat,
            "m_per_deg_lon": self.m_per_deg_lon,
        }

    @classmethod
    def from_dict(cls, data: dict) -> "LocalProjection":
        return cls(
            lat0=float(data["lat0"]),
            lon0=float(data["lon0"]),
            m_per_deg_lat=float(data["m_per_deg_lat"]),
            m_per_deg_lon=float(data["m_per_deg_lon"]),
        )


# ---------------------------------------------------------------------------
# Data model
# ---------------------------------------------------------------------------


@dataclass
class Waypoint:
    index: int
    latitude: float
    longitude: float
    altitude_m: float
    action: str  # "entry" | "photo" | "exit"
    segment: str  # "start" | "transit" | "line"
    line_index: Optional[int]
    photo_index: Optional[int]


@dataclass
class FlightLine:
    index: int
    direction: str  # "forward" | "reverse" relative to heading
    travel_heading_deg: float
    length_m: float
    capture_count: int
    entry_latitude: float
    entry_longitude: float
    exit_latitude: float
    exit_longitude: float
    start_latitude: float
    start_longitude: float
    end_latitude: float
    end_longitude: float


@dataclass
class Mission:
    schema: str
    name: str
    created_by: str
    polygon: List[List[float]]
    heading_deg: float
    altitude_m: float
    altitude_datum: str
    camera: Dict
    orientation: str
    gimbal_pitch_deg: float
    gsd_cm_per_px: float
    footprint_across_m: float
    footprint_along_m: float
    front_overlap: float
    side_overlap: float
    line_spacing_m: float
    trigger_distance_m: float
    trigger_interval_s: float
    speed_mps: float
    turn_extension_m: float
    area_m2: float
    line_count: int
    photo_count: int
    flight_distance_m: float
    transit_distance_m: float
    estimated_duration_s: float
    lines: List[FlightLine] = field(default_factory=list)
    waypoints: List[Waypoint] = field(default_factory=list)
    projection: Dict = field(default_factory=dict)
    notes: List[str] = field(default_factory=list)


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------


def bbox_to_polygon(min_lon: float, min_lat: float, max_lon: float, max_lat: float) -> List[LonLat]:
    """Counter-clockwise rectangle in (lon, lat)."""

    if not (-180 <= min_lon < max_lon <= 180):
        raise ValueError("bbox longitudes must satisfy -180 <= min_lon < max_lon <= 180")
    if not (-90 <= min_lat < max_lat <= 90):
        raise ValueError("bbox latitudes must satisfy -90 <= min_lat < max_lat <= 90")
    return [(min_lon, min_lat), (max_lon, min_lat), (max_lon, max_lat), (min_lon, max_lat)]


def validate_polygon(polygon: Sequence[Sequence[float]]) -> List[LonLat]:
    pts: List[LonLat] = []
    for p in polygon:
        if len(p) != 2:
            raise ValueError("each polygon vertex must be [lon, lat]")
        lon, lat = float(p[0]), float(p[1])
        if not (-180 <= lon <= 180 and -90 <= lat <= 90):
            raise ValueError(f"vertex out of range: {p!r}")
        pts.append((lon, lat))
    if len(pts) >= 2 and pts[0] == pts[-1]:
        pts = pts[:-1]  # drop closing vertex of a GeoJSON-style ring
    if len(pts) < 3:
        raise ValueError("polygon needs at least 3 distinct vertices")
    return pts


def polygon_area_m2(points_xy: Sequence[Tuple[float, float]]) -> float:
    area = 0.0
    n = len(points_xy)
    for i in range(n):
        x1, y1 = points_xy[i]
        x2, y2 = points_xy[(i + 1) % n]
        area += x1 * y2 - x2 * y1
    return abs(area) * 0.5


def _clip_line_to_polygon(points_uv: Sequence[Tuple[float, float]], v: float) -> List[Tuple[float, float]]:
    """Intersect the horizontal line ``v = const`` with a simple polygon in (u, v).

    Returns sorted (u_start, u_end) intervals inside the polygon. Uses the
    half-open rule (v1 <= v < v2) so vertices are counted once.
    """

    crossings: List[float] = []
    n = len(points_uv)
    for i in range(n):
        u1, v1 = points_uv[i]
        u2, v2 = points_uv[(i + 1) % n]
        if (v1 <= v < v2) or (v2 <= v < v1):
            t = (v - v1) / (v2 - v1)
            crossings.append(u1 + t * (u2 - u1))
    crossings.sort()
    intervals: List[Tuple[float, float]] = []
    for i in range(0, len(crossings) - 1, 2):
        if crossings[i + 1] - crossings[i] > 1e-6:
            intervals.append((crossings[i], crossings[i + 1]))
    return intervals


def _photo_positions(u_start: float, u_end: float, spacing: float) -> List[float]:
    """Evenly spaced capture positions including both ends of the interval."""

    length = u_end - u_start
    if length <= spacing:
        return [(u_start + u_end) / 2.0]
    k = int(math.ceil(length / spacing - 1e-9))
    step = length / k
    return [u_start + i * step for i in range(k + 1)]


# ---------------------------------------------------------------------------
# Mission builder
# ---------------------------------------------------------------------------


def build_mission(
    polygon_lonlat: Sequence[Sequence[float]],
    camera: CameraSpec,
    *,
    altitude_m: Optional[float] = None,
    target_gsd_cm: Optional[float] = None,
    heading_deg: float = 0.0,
    front_overlap: float = 0.8,
    side_overlap: float = 0.7,
    orientation: str = "landscape",
    turn_extension_m: float = 5.0,
    speed_mps: float = 3.0,
    gimbal_pitch_deg: float = -90.0,
    min_line_length_m: float = 1.0,
    name: str = "Drone inspection mission",
) -> Mission:
    """Plan a lawnmower survey grid over ``polygon_lonlat``.

    * ``heading_deg`` is the compass bearing of the flight lines
      (0 = north-south lines, 90 = east-west lines).
    * ``front_overlap`` / ``side_overlap`` are fractions in [0, 1).
    * ``altitude_m`` is above the ground under the aircraft; alternatively
      pass ``target_gsd_cm`` to solve for the altitude.
    * ``turn_extension_m`` adds a lead-in and lead-out on every line so the
      aircraft reaches the planned ground speed before the first frame.
    """

    polygon = validate_polygon(polygon_lonlat)

    if target_gsd_cm is not None:
        if target_gsd_cm <= 0:
            raise ValueError("target_gsd_cm must be positive")
        altitude_m = camera_altitude_for_gsd(camera, target_gsd_cm)
    if altitude_m is None:
        raise ValueError("provide altitude_m or target_gsd_cm")
    if altitude_m <= 0:
        raise ValueError("altitude_m must be positive")
    if turn_extension_m < 0:
        raise ValueError("turn_extension_m must be zero or positive")
    if speed_mps <= 0:
        raise ValueError("speed_mps must be positive")
    if min_line_length_m < 0:
        raise ValueError("min_line_length_m must be zero or positive")

    footprint = footprint_for(camera, altitude_m, orientation)
    plan: OverlapPlan = overlap_plan(footprint, front_overlap, side_overlap)

    projection = LocalProjection.from_points(polygon)
    local = [projection.to_local(lon, lat) for lon, lat in polygon]
    area = polygon_area_m2(local)

    theta = math.radians(heading_deg % 360.0)
    sin_t, cos_t = math.sin(theta), math.cos(theta)

    def to_uv(x: float, y: float) -> Tuple[float, float]:
        return (x * sin_t + y * cos_t, x * cos_t - y * sin_t)

    def from_uv(u: float, v: float) -> Tuple[float, float]:
        return (u * sin_t + v * cos_t, u * cos_t - v * sin_t)

    uv = [to_uv(x, y) for x, y in local]
    v_values = [p[1] for p in uv]
    v_min, v_max = min(v_values), max(v_values)
    span_v = v_max - v_min

    line_spacing = plan.line_spacing_m
    count = max(1, int(math.ceil(span_v / line_spacing - 1e-9)))
    v_center = 0.5 * (v_min + v_max)
    offsets = [v_center + (k - (count - 1) / 2.0) * line_spacing for k in range(count)]

    alt_out = _r(altitude_m, 2)
    lines: List[FlightLine] = []
    waypoints: List[Waypoint] = []
    # internal waypoint positions in local metres for distance sums
    positions: List[Tuple[float, float]] = []
    actions: List[str] = []

    for offset in offsets:
        intervals = _clip_line_to_polygon(uv, offset)
        for u_a, u_b in intervals:
            length = u_b - u_a
            if length < min_line_length_m:
                continue
            forward = len(lines) % 2 == 0
            photos = _photo_positions(u_a, u_b, plan.trigger_distance_m)
            if forward:
                entry_u, exit_u = u_a - turn_extension_m, u_b + turn_extension_m
                photo_us = photos
            else:
                entry_u, exit_u = u_b + turn_extension_m, u_a - turn_extension_m
                photo_us = list(reversed(photos))

            line_index = len(lines)
            travel_heading = (heading_deg + (0.0 if forward else 180.0)) % 360.0

            def add_point(u: float, action: str, segment: str, photo_index: Optional[int]) -> Tuple[float, float]:
                x, y = from_uv(u, offset)
                lon, lat = projection.to_lonlat(x, y)
                waypoints.append(
                    Waypoint(
                        index=len(waypoints),
                        latitude=_r(lat, 7),
                        longitude=_r(lon, 7),
                        altitude_m=alt_out,
                        action=action,
                        segment=segment,
                        line_index=line_index,
                        photo_index=photo_index,
                    )
                )
                positions.append((x, y))
                actions.append(action)
                return x, y

            add_point(entry_u, "entry", "start" if not waypoints else "transit", None)
            for i, u in enumerate(photo_us):
                add_point(u, "photo", "line", i)
            add_point(exit_u, "exit", "line", None)

            def lonlat(u: float) -> Tuple[float, float]:
                x, y = from_uv(u, offset)
                lon, lat = projection.to_lonlat(x, y)
                return _r(lat, 7), _r(lon, 7)

            first_lat, first_lon = lonlat(entry_u)
            last_lat, last_lon = lonlat(exit_u)
            start_lat, start_lon = lonlat(photo_us[0])
            end_lat, end_lon = lonlat(photo_us[-1])
            lines.append(
                FlightLine(
                    index=line_index,
                    direction="forward" if forward else "reverse",
                    travel_heading_deg=_r(travel_heading, 1),
                    length_m=_r(length, 2),
                    capture_count=len(photo_us),
                    entry_latitude=first_lat,
                    entry_longitude=first_lon,
                    exit_latitude=last_lat,
                    exit_longitude=last_lon,
                    start_latitude=start_lat,
                    start_longitude=start_lon,
                    end_latitude=end_lat,
                    end_longitude=end_lon,
                )
            )

    if not lines:
        raise ValueError("no flight lines intersect the survey polygon; check the polygon and heading")

    total_distance = 0.0
    transit_distance = 0.0
    for i in range(1, len(positions)):
        (x1, y1), (x2, y2) = positions[i - 1], positions[i]
        d = math.hypot(x2 - x1, y2 - y1)
        total_distance += d
        if actions[i - 1] == "exit" and actions[i] == "entry":
            transit_distance += d

    photo_count = sum(line.capture_count for line in lines)
    duration = total_distance / speed_mps

    notes = [
        "Altitude is above the ground directly under the aircraft; add the height difference when the take-off point is not level with the inspected surface.",
        "Coordinates are WGS84 in a local tangent plane centred on the survey area (equirectangular approximation, sub-metre for areas of a few kilometres).",
        "Entry/exit points are extended by turn_extension_m outside the survey polygon as lead-in and lead-out.",
        "Gimbal pitch is recorded for mission setup only; this file is a planning grid, not a vendor-specific waypoint file (see README roadmap).",
    ]

    return Mission(
        schema=SCHEMA,
        name=name,
        created_by=CREATED_BY,
        polygon=[[_r(lon, 7), _r(lat, 7)] for lon, lat in polygon],
        heading_deg=_r(heading_deg % 360.0, 1),
        altitude_m=alt_out,
        altitude_datum="AGL relative to take-off point",
        camera=camera.to_dict(),
        orientation=orientation,
        gimbal_pitch_deg=float(gimbal_pitch_deg),
        gsd_cm_per_px=_r(footprint.gsd_cm_per_px, 3),
        footprint_across_m=_r(footprint.across_m, 2),
        footprint_along_m=_r(footprint.along_m, 2),
        front_overlap=_r(front_overlap, 4),
        side_overlap=_r(side_overlap, 4),
        line_spacing_m=_r(plan.line_spacing_m, 2),
        trigger_distance_m=_r(plan.trigger_distance_m, 2),
        trigger_interval_s=_r(plan.trigger_distance_m / speed_mps, 2),
        speed_mps=float(speed_mps),
        turn_extension_m=float(turn_extension_m),
        area_m2=_r(area, 1),
        line_count=len(lines),
        photo_count=photo_count,
        flight_distance_m=_r(total_distance, 1),
        transit_distance_m=_r(transit_distance, 1),
        estimated_duration_s=_r(duration, 1),
        lines=lines,
        waypoints=waypoints,
        projection=projection.to_dict(),
        notes=notes,
    )
