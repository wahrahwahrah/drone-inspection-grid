"""Mission exporters: JSON, CSV, GeoJSON and a self-contained HTML preview."""

from __future__ import annotations

import csv
import dataclasses
import html
import json
import math
from pathlib import Path
from typing import Dict, List, Tuple

from .grid import LocalProjection, Mission

__all__ = [
    "mission_to_dict",
    "write_json",
    "write_csv",
    "write_geojson",
    "write_html",
    "write_all",
]


def mission_to_dict(mission: Mission) -> dict:
    return dataclasses.asdict(mission)


def _ensure_parent(path: Path) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    return path


def write_json(mission: Mission, path: Path) -> Path:
    path = _ensure_parent(Path(path))
    path.write_text(json.dumps(mission_to_dict(mission), indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return path


def write_csv(mission: Mission, path: Path) -> Path:
    path = _ensure_parent(Path(path))
    fields = [
        "waypoint_index",
        "line_index",
        "photo_index",
        "action",
        "segment",
        "latitude",
        "longitude",
        "altitude_m",
    ]
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(fields)
        for wp in mission.waypoints:
            writer.writerow(
                [
                    wp.index,
                    "" if wp.line_index is None else wp.line_index,
                    "" if wp.photo_index is None else wp.photo_index,
                    wp.action,
                    wp.segment,
                    f"{wp.latitude:.7f}",
                    f"{wp.longitude:.7f}",
                    f"{wp.altitude_m:.2f}",
                ]
            )
    return path


def write_geojson(mission: Mission, path: Path) -> Path:
    path = _ensure_parent(Path(path))
    polygon_coords = [[pt[0], pt[1]] for pt in mission.polygon]
    polygon_coords.append(polygon_coords[0])

    path_coords = [[wp.longitude, wp.latitude] for wp in mission.waypoints]
    photo_features = [
        {
            "type": "Feature",
            "properties": {
                "kind": "photo",
                "waypoint_index": wp.index,
                "line_index": wp.line_index,
                "photo_index": wp.photo_index,
                "altitude_m": wp.altitude_m,
            },
            "geometry": {"type": "Point", "coordinates": [wp.longitude, wp.latitude, wp.altitude_m]},
        }
        for wp in mission.waypoints
        if wp.action == "photo"
    ]
    collection = {
        "type": "FeatureCollection",
        "name": mission.name,
        "properties": {
            "schema": mission.schema,
            "gsd_cm_per_px": mission.gsd_cm_per_px,
            "altitude_m": mission.altitude_m,
            "heading_deg": mission.heading_deg,
            "photo_count": mission.photo_count,
            "line_count": mission.line_count,
        },
        "features": [
            {
                "type": "Feature",
                "properties": {"kind": "survey_area"},
                "geometry": {"type": "Polygon", "coordinates": [polygon_coords]},
            },
            {
                "type": "Feature",
                "properties": {"kind": "flight_path", "distance_m": mission.flight_distance_m},
                "geometry": {"type": "LineString", "coordinates": path_coords},
            },
            *photo_features,
        ],
    }
    path.write_text(json.dumps(collection, indent=2) + "\n", encoding="utf-8")
    return path


# ---------------------------------------------------------------------------
# HTML preview
# ---------------------------------------------------------------------------


def _nice_length(target: float) -> float:
    if target <= 0:
        return 1.0
    exponent = math.floor(math.log10(target))
    base = 10.0 ** exponent
    for mult in (5.0, 2.0, 1.0):
        if mult * base <= target:
            return mult * base
    return base


def _html_preview(mission: Mission) -> str:
    projection = LocalProjection.from_dict(mission.projection)
    poly_local = [projection.to_local(lon, lat) for lon, lat in mission.polygon]
    path_local = [projection.to_local(wp.longitude, wp.latitude) for wp in mission.waypoints]

    xs = [p[0] for p in poly_local + path_local]
    ys = [p[1] for p in poly_local + path_local]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    width_m = max(max_x - min_x, 1.0)
    height_m = max(max_y - min_y, 1.0)
    pad = 0.07 * max(width_m, height_m)
    vb_x, vb_y = min_x - pad, -max_y - pad
    vb_w, vb_h = width_m + 2 * pad, height_m + 2 * pad
    unit = max(width_m, height_m)
    stroke_thin = unit / 900.0
    stroke_thick = unit / 450.0
    point_r = unit / 180.0

    def sx(x: float) -> float:
        return x

    def sy(y: float) -> float:
        return -y

    poly_pts = " ".join(f"{sx(x):.2f},{sy(y):.2f}" for x, y in poly_local)
    path_pts = " ".join(f"{sx(x):.2f},{sy(y):.2f}" for x, y in path_local)
    photo_circles = "\n".join(
        f'      <circle cx="{sx(x):.2f}" cy="{sy(y):.2f}" r="{point_r:.2f}" />'
        for (x, y), wp in zip(path_local, mission.waypoints)
        if wp.action == "photo"
    )
    entry_markers = "\n".join(
        f'      <rect x="{sx(x) - point_r * 1.3:.2f}" y="{sy(y) - point_r * 1.3:.2f}" '
        f'width="{point_r * 2.6:.2f}" height="{point_r * 2.6:.2f}" />'
        for (x, y), wp in zip(path_local, mission.waypoints)
        if wp.action == "entry"
    )

    # scale bar
    bar_m = _nice_length(width_m / 5.0)
    bar_x = vb_x + pad * 0.6
    bar_y = vb_y + vb_h - pad * 0.5
    tick = pad * 0.12

    line_rows = "\n".join(
        f"        <tr><td>{line.index + 1}</td><td>{line.travel_heading_deg:.0f}°</td>"
        f"<td>{line.length_m:.1f} m</td><td>{line.capture_count}</td></tr>"
        for line in mission.lines[:15]
    )
    if len(mission.lines) > 15:
        line_rows += f'\n        <tr><td colspan="4" class="more">… and {len(mission.lines) - 15} more lines</td></tr>'

    notes_html = "\n".join(f"      <li>{html.escape(note)}</li>" for note in mission.notes)

    title = html.escape(mission.name)
    camera_name = html.escape(str(mission.camera.get("name", "")))
    minutes = mission.estimated_duration_s / 60.0

    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{title} — grid plan</title>
<style>
  :root {{
    --ink: #0f172a;
    --slate: #475569;
    --muted: #64748b;
    --line: #e2e8f0;
    --paper: #f8fafc;
    --card: #ffffff;
    --accent: #0e7490;
    --photo: #c2410c;
  }}
  * {{ box-sizing: border-box; }}
  body {{ margin: 0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, "Helvetica Neue", Arial, sans-serif; color: var(--ink); background: var(--paper); line-height: 1.5; }}
  header {{ background: var(--ink); color: #f1f5f9; padding: 28px 32px; }}
  header .eyebrow {{ font-size: 11px; letter-spacing: .14em; text-transform: uppercase; color: #7dd3fc; margin: 0 0 6px; }}
  header h1 {{ margin: 0; font-size: 24px; font-weight: 600; letter-spacing: -.01em; }}
  header p {{ margin: 6px 0 0; color: #94a3b8; font-size: 13px; }}
  main {{ max-width: 1120px; margin: 0 auto; padding: 24px 32px 48px; }}
  .stats {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr)); gap: 12px; margin-bottom: 24px; }}
  .stat {{ background: var(--card); border: 1px solid var(--line); border-radius: 8px; padding: 14px 16px; }}
  .stat .label {{ font-size: 11px; letter-spacing: .08em; text-transform: uppercase; color: var(--muted); margin: 0 0 4px; }}
  .stat .value {{ font-size: 20px; font-weight: 600; font-variant-numeric: tabular-nums; margin: 0; }}
  .stat .sub {{ font-size: 12px; color: var(--slate); margin: 2px 0 0; }}
  .panel {{ background: var(--card); border: 1px solid var(--line); border-radius: 8px; padding: 20px 22px; margin-bottom: 20px; }}
  .panel h2 {{ font-size: 14px; letter-spacing: .06em; text-transform: uppercase; color: var(--muted); margin: 0 0 14px; font-weight: 600; }}
  svg {{ width: 100%; height: auto; display: block; }}
  .legend {{ display: flex; gap: 20px; flex-wrap: wrap; font-size: 12px; color: var(--slate); margin-top: 12px; }}
  .legend span {{ display: inline-flex; align-items: center; gap: 6px; }}
  .swatch {{ display: inline-block; width: 10px; height: 10px; border-radius: 50%; }}
  .grid2 {{ display: grid; grid-template-columns: 1.2fr 1fr; gap: 20px; }}
  @media (max-width: 760px) {{ .grid2 {{ grid-template-columns: 1fr; }} main {{ padding: 20px 16px 36px; }} header {{ padding: 22px 16px; }} }}
  table {{ width: 100%; border-collapse: collapse; font-size: 13px; font-variant-numeric: tabular-nums; }}
  th {{ text-align: left; font-weight: 500; color: var(--muted); border-bottom: 1px solid var(--line); padding: 6px 4px; }}
  td {{ border-bottom: 1px solid #f1f5f9; padding: 5px 4px; }}
  td.more {{ color: var(--muted); font-style: italic; }}
  dl {{ display: grid; grid-template-columns: auto 1fr; gap: 6px 16px; margin: 0; font-size: 13px; }}
  dt {{ color: var(--muted); }}
  dd {{ margin: 0; font-variant-numeric: tabular-nums; }}
  ul.notes {{ margin: 0; padding-left: 18px; font-size: 13px; color: var(--slate); }}
  ul.notes li {{ margin-bottom: 6px; }}
  footer {{ max-width: 1120px; margin: 0 auto; padding: 0 32px 32px; font-size: 12px; color: var(--muted); }}
</style>
</head>
<body>
<header>
  <p class="eyebrow">Drone inspection grid</p>
  <h1>{title}</h1>
  <p>{camera_name} &middot; heading {mission.heading_deg:.0f}° &middot; {mission.photo_count} photos on {mission.line_count} lines</p>
</header>
<main>
  <section class="stats">
    <div class="stat"><p class="label">GSD</p><p class="value">{mission.gsd_cm_per_px:.2f} cm</p><p class="sub">per pixel at {mission.altitude_m:.1f} m AGL</p></div>
    <div class="stat"><p class="label">Footprint</p><p class="value">{mission.footprint_across_m:.1f} × {mission.footprint_along_m:.1f} m</p><p class="sub">across × along track</p></div>
    <div class="stat"><p class="label">Overlap</p><p class="value">{mission.front_overlap * 100:.0f}% / {mission.side_overlap * 100:.0f}%</p><p class="sub">front / side</p></div>
    <div class="stat"><p class="label">Line spacing</p><p class="value">{mission.line_spacing_m:.1f} m</p><p class="sub">trigger every {mission.trigger_distance_m:.1f} m ({mission.trigger_interval_s:.1f} s)</p></div>
    <div class="stat"><p class="label">Grid</p><p class="value">{mission.photo_count} photos</p><p class="sub">{mission.line_count} lines &middot; area {mission.area_m2:,.0f} m²</p></div>
    <div class="stat"><p class="label">Flight path</p><p class="value">{mission.flight_distance_m:,.0f} m</p><p class="sub">≈ {minutes:.1f} min at {mission.speed_mps:.1f} m/s</p></div>
  </section>

  <section class="panel">
    <h2>Flight path preview</h2>
    <svg viewBox="{vb_x:.2f} {vb_y:.2f} {vb_w:.2f} {vb_h:.2f}" role="img" aria-label="Grid flight path over survey area">
      <polygon points="{poly_pts}" fill="#e2e8f0" stroke="#0f172a" stroke-width="{stroke_thick:.3f}" stroke-linejoin="round" />
      <polyline points="{path_pts}" fill="none" stroke="{ '#0e7490' }" stroke-width="{stroke_thin:.3f}" stroke-linejoin="round" />
      <g fill="#c2410c">{photo_circles}
      </g>
      <g fill="#ffffff" stroke="#0e7490" stroke-width="{stroke_thin:.3f}">{entry_markers}
      </g>
      <g stroke="#0f172a" stroke-width="{stroke_thick:.3f}">
        <line x1="{bar_x:.2f}" y1="{bar_y:.2f}" x2="{bar_x + bar_m:.2f}" y2="{bar_y:.2f}" />
        <line x1="{bar_x:.2f}" y1="{bar_y - tick:.2f}" x2="{bar_x:.2f}" y2="{bar_y + tick:.2f}" />
        <line x1="{bar_x + bar_m:.2f}" y1="{bar_y - tick:.2f}" x2="{bar_x + bar_m:.2f}" y2="{bar_y + tick:.2f}" />
      </g>
      <text x="{bar_x + bar_m / 2:.2f}" y="{bar_y - tick * 1.6:.2f}" font-size="{pad * 0.42:.2f}" text-anchor="middle" fill="#0f172a">{bar_m:g} m</text>
      <text x="{vb_x + vb_w - pad * 0.5:.2f}" y="{vb_y + pad * 0.9:.2f}" font-size="{pad * 0.45:.2f}" text-anchor="end" fill="#475569">N ↑</text>
    </svg>
    <div class="legend">
      <span><i class="swatch" style="background:#e2e8f0;border:1px solid #0f172a"></i>survey area {mission.area_m2:,.0f} m²</span>
      <span><i class="swatch" style="background:#0e7490"></i>flight path</span>
      <span><i class="swatch" style="background:#c2410c"></i>photo trigger points ({mission.photo_count})</span>
      <span><i class="swatch" style="background:#ffffff;border:1px solid #0e7490"></i>line entry</span>
    </div>
  </section>

  <div class="grid2">
    <section class="panel">
      <h2>Flight lines (first 15)</h2>
      <table>
        <thead><tr><th>#</th><th>Heading</th><th>Length</th><th>Photos</th></tr></thead>
        <tbody>
{line_rows}
        </tbody>
      </table>
    </section>
    <section class="panel">
      <h2>Parameters</h2>
      <dl>
        <dt>Altitude</dt><dd>{mission.altitude_m:.1f} m AGL</dd>
        <dt>Gimbal pitch</dt><dd>{mission.gimbal_pitch_deg:.0f}°</dd>
        <dt>Orientation</dt><dd>{html.escape(mission.orientation)}</dd>
        <dt>Speed</dt><dd>{mission.speed_mps:.1f} m/s</dd>
        <dt>Turn extension</dt><dd>{mission.turn_extension_m:.1f} m</dd>
        <dt>Front overlap</dt><dd>{mission.front_overlap * 100:.0f}%</dd>
        <dt>Side overlap</dt><dd>{mission.side_overlap * 100:.0f}%</dd>
        <dt>Transit distance</dt><dd>{mission.transit_distance_m:,.0f} m</dd>
        <dt>Sensor</dt><dd>{mission.camera.get('sensor_width_mm')} × {mission.camera.get('sensor_height_mm')} mm</dd>
        <dt>Resolution</dt><dd>{mission.camera.get('image_width_px')} × {mission.camera.get('image_height_px')} px</dd>
        <dt>Focal length</dt><dd>{mission.camera.get('focal_length_mm')} mm</dd>
      </dl>
    </section>
  </div>

  <section class="panel">
    <h2>Notes</h2>
    <ul class="notes">
{notes_html}
    </ul>
  </section>
</main>
<footer>Generated by drone-inspection-grid &middot; schema {html.escape(mission.schema)}</footer>
</body>
</html>
"""


def write_html(mission: Mission, path: Path) -> Path:
    path = _ensure_parent(Path(path))
    path.write_text(_html_preview(mission), encoding="utf-8")
    return path


def write_all(mission: Mission, out_dir: Path, prefix: str = "mission") -> Dict[str, str]:
    """Write all four outputs and return a mapping of kind -> path string."""

    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    outputs = {
        "json": write_json(mission, out_dir / f"{prefix}.json"),
        "csv": write_csv(mission, out_dir / f"{prefix}.csv"),
        "geojson": write_geojson(mission, out_dir / f"{prefix}.geojson"),
        "html": write_html(mission, out_dir / f"{prefix}-preview.html"),
    }
    return {k: str(v) for k, v in outputs.items()}
