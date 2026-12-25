import csv
import json
import re

import pytest

from drone_inspection_grid.export import mission_to_dict, write_all
from drone_inspection_grid.grid import LocalProjection, build_mission
from drone_inspection_grid.presets import get_preset

CAM = get_preset("mavic-3e-wide")


def make_mission():
    proj = LocalProjection.from_points([(127.0, 37.5)])
    corners = [(-30, -50), (30, -50), (30, 50), (-30, 50)]
    poly = [proj.to_lonlat(x, y) for x, y in corners]
    return build_mission(poly, CAM, altitude_m=35.0, heading_deg=0.0, name="Bridge deck <test> & check")


def test_write_all_creates_four_outputs(tmp_path):
    mission = make_mission()
    outputs = write_all(mission, tmp_path / "nested" / "out", prefix="wall")
    assert set(outputs) == {"json", "csv", "geojson", "html"}
    for kind, path in outputs.items():
        assert path.endswith({"json": "wall.json", "csv": "wall.csv", "geojson": "wall.geojson", "html": "wall-preview.html"}[kind])
        assert (tmp_path / "nested" / "out").exists()


def test_json_roundtrip(tmp_path):
    mission = make_mission()
    outputs = write_all(mission, tmp_path)
    data = json.loads((tmp_path / "mission.json").read_text(encoding="utf-8"))
    assert data["schema"] == "drone-inspection-grid/mission@1"
    assert data["name"] == mission.name
    assert data["photo_count"] == mission.photo_count == len(data["waypoints"]) - 2 * data["line_count"]
    assert data["camera"]["image_width_px"] == 5280
    assert len(data["polygon"]) == 4
    assert data["waypoints"][0]["action"] == "entry"
    assert mission_to_dict(mission)["gsd_cm_per_px"] == mission.gsd_cm_per_px


def test_csv_has_one_row_per_waypoint(tmp_path):
    mission = make_mission()
    write_all(mission, tmp_path)
    with (tmp_path / "mission.csv").open(encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    assert len(rows) == len(mission.waypoints)
    assert list(rows[0].keys()) == [
        "waypoint_index", "line_index", "photo_index", "action", "segment",
        "latitude", "longitude", "altitude_m",
    ]
    photos = [r for r in rows if r["action"] == "photo"]
    assert len(photos) == mission.photo_count
    assert all(r["line_index"] != "" for r in photos)
    assert all(r["photo_index"] == "" for r in rows if r["action"] == "entry")


def test_geojson_structure(tmp_path):
    mission = make_mission()
    write_all(mission, tmp_path)
    gj = json.loads((tmp_path / "mission.geojson").read_text(encoding="utf-8"))
    assert gj["type"] == "FeatureCollection"
    kinds = [f["properties"]["kind"] for f in gj["features"]]
    assert kinds.count("survey_area") == 1
    assert kinds.count("flight_path") == 1
    assert kinds.count("photo") == mission.photo_count
    area = gj["features"][0]
    ring = area["geometry"]["coordinates"][0]
    assert ring[0] == ring[-1]
    assert len(ring) == 5
    path = gj["features"][1]
    assert path["geometry"]["type"] == "LineString"
    assert len(path["geometry"]["coordinates"]) == len(mission.waypoints)
    photo = gj["features"][2]
    assert photo["geometry"]["type"] == "Point"
    assert len(photo["geometry"]["coordinates"]) == 3
    assert photo["geometry"]["coordinates"][2] == pytest.approx(35.0)


def test_html_preview_is_detached_self_contained(tmp_path):
    mission = make_mission()
    write_all(mission, tmp_path)
    html_text = (tmp_path / "mission-preview.html").read_text(encoding="utf-8")
    assert "<!DOCTYPE html>" in html_text
    assert "Bridge deck &lt;test&gt; &amp; check" in html_text  # escaped
    assert "<svg" in html_text and "<polygon" in html_text and "<polyline" in html_text
    assert html_text.count("<circle") == mission.photo_count
    assert "http://" not in html_text and "https://" not in html_text  # no external assets
    assert f"{mission.photo_count} photos" in html_text
    assert "None" not in html_text
    # scale bar label looks like "20 m" / "50 m"
    assert re.search(r">\d+(\.\d+)? m</text>", html_text)
