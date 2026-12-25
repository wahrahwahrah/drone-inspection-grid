import math

import pytest

from drone_inspection_grid.grid import (
    LocalProjection,
    bbox_to_polygon,
    build_mission,
    polygon_area_m2,
    validate_polygon,
)
from drone_inspection_grid.presets import get_preset

CAM = get_preset("mavic-3e-wide")
CENTER_LAT, CENTER_LON = 37.5, 127.0


def rect_polygon(width_m, height_m, lat=CENTER_LAT, lon=CENTER_LON):
    """Metric rectangle centred on (lat, lon), returned as (lon, lat) vertices."""

    proj = LocalProjection.from_points([(lon, lat)])
    corners = [(-width_m / 2, -height_m / 2), (width_m / 2, -height_m / 2),
               (width_m / 2, height_m / 2), (-width_m / 2, height_m / 2)]
    return [proj.to_lonlat(x, y) for x, y in corners]


def to_local(mission, lon, lat):
    return LocalProjection.from_dict(mission.projection).to_local(lon, lat)


def boundary_distance(x, y, poly):
    best = float("inf")
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        dx, dy = x2 - x1, y2 - y1
        seg2 = dx * dx + dy * dy
        t = 0.0 if seg2 == 0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / seg2))
        best = min(best, math.hypot(x - (x1 + t * dx), y - (y1 + t * dy)))
    return best


def inside_or_on_edge(x, y, poly, tol=0.05):
    """Photos are placed up to the polygon boundary, so allow boundary points."""
    return point_in_polygon(x, y, poly) or boundary_distance(x, y, poly) <= tol


def point_in_polygon(x, y, poly):
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            x_cross = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_cross:
                inside = not inside
    return inside


def test_bbox_mission_basic_counts():
    poly = rect_polygon(60.0, 100.0)  # 60 m east-west, 100 m north-south
    mission = build_mission(poly, CAM, altitude_m=30.0, heading_deg=0.0,
                            front_overlap=0.8, side_overlap=0.7)
    # footprint at 30 m: 42.23 m across, 31.64 m along
    assert mission.gsd_cm_per_px == pytest.approx(0.7998, abs=0.002)
    assert mission.footprint_across_m == pytest.approx(42.23, abs=0.05)
    assert mission.footprint_along_m == pytest.approx(31.64, abs=0.05)
    assert mission.line_spacing_m == pytest.approx(42.23 * 0.3, abs=0.05)
    assert mission.trigger_distance_m == pytest.approx(31.64 * 0.2, abs=0.05)
    assert mission.line_count == math.ceil(60.0 / mission.line_spacing_m)
    assert mission.photo_count == mission.line_count * (math.ceil(100.0 / mission.trigger_distance_m) + 1)
    assert mission.area_m2 == pytest.approx(6000.0, rel=0.01)
    assert mission.estimated_duration_s == pytest.approx(
        mission.flight_distance_m / mission.speed_mps, rel=0.01
    )


def test_heading_zero_lines_run_north_south():
    mission = build_mission(rect_polygon(60.0, 100.0), CAM, altitude_m=30.0, heading_deg=0.0)
    for line in mission.lines:
        a = to_local(mission, line.start_longitude, line.start_latitude)
        b = to_local(mission, line.end_longitude, line.end_latitude)
        assert abs(a[0] - b[0]) < 0.01  # same easting
        assert abs(abs(a[1] - b[1]) - 100.0) < 0.2
        assert line.length_m == pytest.approx(100.0, abs=0.2)


def test_heading_ninety_lines_run_east_west():
    mission = build_mission(rect_polygon(60.0, 100.0), CAM, altitude_m=30.0, heading_deg=90.0)
    assert mission.line_count == math.ceil(100.0 / mission.line_spacing_m)
    for line in mission.lines:
        a = to_local(mission, line.start_longitude, line.start_latitude)
        b = to_local(mission, line.end_longitude, line.end_latitude)
        assert abs(a[1] - b[1]) < 0.01
        assert abs(abs(a[0] - b[0]) - 60.0) < 0.2


def test_serpentine_direction_and_headings():
    mission = build_mission(rect_polygon(60.0, 100.0), CAM, altitude_m=30.0, heading_deg=0.0)
    assert mission.lines[0].direction == "forward"
    assert mission.lines[1].direction == "reverse"
    assert mission.lines[0].travel_heading_deg == 0.0
    assert mission.lines[1].travel_heading_deg == 180.0
    assert mission.lines[2].direction == "forward"


def test_all_photos_inside_polygon_and_spacing_within_trigger():
    poly_lonlat = rect_polygon(60.0, 100.0)
    mission = build_mission(poly_lonlat, CAM, altitude_m=30.0, heading_deg=0.0)
    proj = LocalProjection.from_dict(mission.projection)
    poly_local = [proj.to_local(lon, lat) for lon, lat in mission.polygon]

    photos = [wp for wp in mission.waypoints if wp.action == "photo"]
    assert len(photos) == mission.photo_count
    for wp in photos:
        x, y = proj.to_local(wp.longitude, wp.latitude)
        assert inside_or_on_edge(x, y, poly_local), (wp.index, x, y)

    for line in mission.lines:
        line_photos = [wp for wp in photos if wp.line_index == line.index]
        assert len(line_photos) == line.capture_count
        pts = [proj.to_local(wp.longitude, wp.latitude) for wp in line_photos]
        for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
            gap = math.hypot(x2 - x1, y2 - y1)
            assert gap <= mission.trigger_distance_m + 0.02
        # photos cover the whole line from end to end
        span = math.hypot(pts[-1][0] - pts[0][0], pts[-1][1] - pts[0][1])
        assert span == pytest.approx(line.length_m, abs=0.05)


def test_entry_and_exit_are_extended_outside_polygon():
    mission = build_mission(rect_polygon(60.0, 100.0), CAM, altitude_m=30.0, heading_deg=0.0, turn_extension_m=5.0)
    proj = LocalProjection.from_dict(mission.projection)
    poly_local = [proj.to_local(lon, lat) for lon, lat in mission.polygon]
    min_y = min(y for _, y in poly_local)
    max_y = max(y for _, y in poly_local)

    first = mission.lines[0]
    entry = proj.to_local(first.entry_longitude, first.entry_latitude)
    exit_ = proj.to_local(first.exit_longitude, first.exit_latitude)
    # forward line: entry south of polygon, exit north of it, 5 m beyond each end
    assert entry[1] == pytest.approx(min_y - 5.0, abs=0.1)
    assert exit_[1] == pytest.approx(max_y + 5.0, abs=0.1)

    second = mission.lines[1]  # reverse
    entry2 = proj.to_local(second.entry_longitude, second.entry_latitude)
    exit2 = proj.to_local(second.exit_longitude, second.exit_latitude)
    assert entry2[1] == pytest.approx(max_y + 5.0, abs=0.1)
    assert exit2[1] == pytest.approx(min_y - 5.0, abs=0.1)


def test_waypoint_actions_sequence():
    mission = build_mission(rect_polygon(60.0, 100.0), CAM, altitude_m=30.0)
    actions = [wp.action for wp in mission.waypoints]
    assert actions[0] == "entry"
    assert actions[1] == "photo"
    assert [wp.index for wp in mission.waypoints] == list(range(len(mission.waypoints)))
    # each line contributes entry + captures + exit
    assert len(actions) == sum(line.capture_count + 2 for line in mission.lines)
    assert mission.waypoints[0].segment == "start"
    assert all(wp.altitude_m == 30.0 for wp in mission.waypoints)
    entries_after_first = [wp for wp in mission.waypoints[3:] if wp.action == "entry"]
    assert entries_after_first and all(wp.segment == "transit" for wp in entries_after_first)


def test_target_gsd_solves_altitude():
    mission = build_mission(rect_polygon(60.0, 100.0), CAM, target_gsd_cm=1.0)
    assert mission.gsd_cm_per_px == pytest.approx(1.0, abs=0.002)
    assert mission.altitude_m == pytest.approx(37.51, abs=0.05)


def test_heading_45_stays_inside_and_has_lines():
    mission = build_mission(rect_polygon(80.0, 80.0), CAM, altitude_m=30.0, heading_deg=45.0)
    proj = LocalProjection.from_dict(mission.projection)
    poly_local = [proj.to_local(lon, lat) for lon, lat in mission.polygon]
    assert mission.line_count >= 5
    for wp in mission.waypoints:
        if wp.action == "photo":
            x, y = proj.to_local(wp.longitude, wp.latitude)
            assert inside_or_on_edge(x, y, poly_local), (wp.index, x, y)
    assert mission.lines[0].travel_heading_deg == 45.0


def test_concave_polygon_splits_lines():
    proj = LocalProjection.from_points([(CENTER_LON, CENTER_LAT)])
    # U-shape: 100 x 100 slab with a 50 x 75 notch cut from the top edge
    shape = [(0, 0), (100, 0), (100, 100), (75, 100), (75, 25), (25, 25), (25, 100), (0, 100)]
    poly = [proj.to_lonlat(x, y) for x, y in shape]
    mission = build_mission(poly, CAM, altitude_m=30.0, heading_deg=90.0, side_overlap=0.5)

    # lines crossing the notch are clipped into two sub-lines at the same offset
    eastings = []
    for line in mission.lines:
        x, y = to_local(mission, line.start_longitude, line.start_latitude)
        eastings.append(round(y, 1))
    assert len(eastings) > len(set(eastings)), "sub-lines of one offset should be collinear"

    lengths = [round(line.length_m, 1) for line in mission.lines]
    assert any(abs(l - 25.0) < 0.5 for l in lengths), lengths   # left and right arms of the notch
    assert any(abs(l - 100.0) < 0.5 for l in lengths), lengths  # lines below the notch

    proj_m = LocalProjection.from_dict(mission.projection)
    poly_local = [proj_m.to_local(lon, lat) for lon, lat in mission.polygon]
    for wp in mission.waypoints:
        if wp.action == "photo":
            x, y = proj_m.to_local(wp.longitude, wp.latitude)
            assert inside_or_on_edge(x, y, poly_local), (wp.index, x, y)


def test_min_line_length_can_remove_all_lines():
    with pytest.raises(ValueError):
        build_mission(rect_polygon(20.0, 20.0), CAM, altitude_m=30.0, min_line_length_m=500.0)


def test_invalid_inputs_are_rejected():
    poly = rect_polygon(60.0, 100.0)
    with pytest.raises(ValueError):
        build_mission(poly, CAM, altitude_m=30.0, front_overlap=1.0)
    with pytest.raises(ValueError):
        build_mission(poly, CAM, altitude_m=-5.0)
    with pytest.raises(ValueError):
        build_mission(poly, CAM, altitude_m=30.0, heading_deg=0.0, orientation="diagonal")
    with pytest.raises(ValueError):
        build_mission(poly, CAM)  # no altitude
    with pytest.raises(ValueError):
        build_mission([(127.0, 37.5), (127.001, 37.5)], CAM, altitude_m=30.0)  # 2 vertices


def test_validate_polygon_strips_closing_vertex():
    ring = [(127.0, 37.5), (127.001, 37.5), (127.001, 37.501), (127.0, 37.501), (127.0, 37.5)]
    assert len(validate_polygon(ring)) == 4


def test_bbox_to_polygon_and_area():
    poly = bbox_to_polygon(127.0, 37.5, 127.001, 37.501)
    assert len(poly) == 4
    proj = LocalProjection.from_points(poly)
    local = [proj.to_local(lon, lat) for lon, lat in poly]
    area = polygon_area_m2(local)
    assert area == pytest.approx(88.5 * 111.2, rel=0.01)  # ~0.001 deg x 0.001 deg
    with pytest.raises(ValueError):
        bbox_to_polygon(127.001, 37.5, 127.0, 37.501)
    with pytest.raises(ValueError):
        bbox_to_polygon(127.0, 95.0, 127.1, 37.5)


def test_local_projection_roundtrip():
    proj = LocalProjection.from_points([(127.0, 37.5), (127.001, 37.5005)])
    x, y = proj.to_local(127.0007, 37.5003)
    lon, lat = proj.to_lonlat(x, y)
    assert lon == pytest.approx(127.0007, abs=1e-9)
    assert lat == pytest.approx(37.5003, abs=1e-9)
