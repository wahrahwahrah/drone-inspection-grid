import math

import pytest

from drone_inspection_grid.optics import (
    CameraSpec,
    altitude_for_gsd,
    camera_altitude_for_gsd,
    camera_gsd,
    footprint_for,
    gsd_cm_per_px,
    overlap_plan,
)
from drone_inspection_grid.presets import PRESETS, build_camera, get_preset, parse_size


def test_gsd_known_value():
    # 4/3 CMOS (17.3 mm wide), 5280 px, 12.29 mm lens, 100 m AGL
    gsd = gsd_cm_per_px(altitude_m=100.0, sensor_width_mm=17.3, image_width_px=5280, focal_length_mm=12.29)
    expected_cm = (17.3 / 5280) * (100.0 / 12.29) * 100.0
    assert gsd == pytest.approx(expected_cm, rel=1e-12)
    assert gsd == pytest.approx(2.6655, abs=1e-3)


def test_gsd_scales_linearly_with_altitude():
    low = gsd_cm_per_px(altitude_m=30.0, sensor_width_mm=17.3, image_width_px=5280, focal_length_mm=12.29)
    high = gsd_cm_per_px(altitude_m=60.0, sensor_width_mm=17.3, image_width_px=5280, focal_length_mm=12.29)
    assert high == pytest.approx(low * 2.0)


def test_altitude_for_gsd_is_inverse_of_gsd():
    altitude = altitude_for_gsd(0.8, sensor_width_mm=17.3, image_width_px=5280, focal_length_mm=12.29)
    back = gsd_cm_per_px(altitude_m=altitude, sensor_width_mm=17.3, image_width_px=5280, focal_length_mm=12.29)
    assert back == pytest.approx(0.8, rel=1e-12)


def test_footprint_landscape_and_portrait_swap():
    cam = get_preset("mavic-3e-wide")
    altitude = 30.0
    gsd_m = camera_gsd(cam, altitude) / 100.0
    land = footprint_for(cam, altitude, "landscape")
    port = footprint_for(cam, altitude, "portrait")
    assert land.across_m == pytest.approx(cam.image_width_px * gsd_m)
    assert land.along_m == pytest.approx(cam.image_height_px * gsd_m)
    assert port.across_m == pytest.approx(land.along_m)
    assert port.along_m == pytest.approx(land.across_m)


def test_overlap_plan_distances():
    cam = get_preset("mavic-3e-wide")
    fp = footprint_for(cam, 30.0)
    plan = overlap_plan(fp, front_overlap=0.8, side_overlap=0.7)
    assert plan.line_spacing_m == pytest.approx(fp.across_m * 0.3)
    assert plan.trigger_distance_m == pytest.approx(fp.along_m * 0.2)
    # 100 m x 60 m rectangle estimate
    assert plan.photos_for_area(100.0, 60.0) == math.ceil(60.0 / plan.line_spacing_m) * (
        math.ceil(100.0 / plan.trigger_distance_m) + 1
    )


@pytest.mark.parametrize("bad", [1.0, 1.2, -0.2])
def test_overlap_must_be_fraction_below_one(bad):
    cam = get_preset("mavic-3e-wide")
    fp = footprint_for(cam, 30.0)
    with pytest.raises(ValueError):
        overlap_plan(fp, front_overlap=bad, side_overlap=0.7)
    with pytest.raises(ValueError):
        overlap_plan(fp, front_overlap=0.7, side_overlap=bad)


def test_zero_overlap_is_allowed():
    cam = get_preset("mavic-3e-wide")
    fp = footprint_for(cam, 30.0)
    plan = overlap_plan(fp, front_overlap=0.0, side_overlap=0.0)
    assert plan.line_spacing_m == pytest.approx(fp.across_m)
    assert plan.trigger_distance_m == pytest.approx(fp.along_m)


@pytest.mark.parametrize(
    "kwargs",
    [
        dict(altitude_m=30.0, sensor_width_mm=17.3, image_width_px=5280, focal_length_mm=0.0),
        dict(altitude_m=0.0, sensor_width_mm=17.3, image_width_px=5280, focal_length_mm=12.29),
        dict(altitude_m=30.0, sensor_width_mm=-1.0, image_width_px=5280, focal_length_mm=12.29),
    ],
)
def test_gsd_rejects_non_positive_inputs(kwargs):
    with pytest.raises(ValueError):
        gsd_cm_per_px(**kwargs)


def test_camera_spec_derived_properties():
    cam = get_preset("mavic-3-pro-wide")
    assert cam.megapixels == pytest.approx(20.89, abs=0.01)
    assert cam.crop_factor == pytest.approx(2.0, abs=0.02)  # "24 mm equivalent" class lens
    assert cam.focal_length_equiv_mm == pytest.approx(24.6, abs=0.3)
    with pytest.raises(ValueError):
        CameraSpec("bad", 0, 13.0, 5280, 3956, 12.29)


def test_camera_altitude_for_gsd():
    cam = get_preset("mavic-3e-wide")
    alt = camera_altitude_for_gsd(cam, 0.8)
    assert camera_gsd(cam, alt) == pytest.approx(0.8)


def test_presets_are_usable():
    assert "mavic-3e-wide" in PRESETS
    with pytest.raises(KeyError):
        get_preset("does-not-exist")


def test_build_camera_custom_and_override():
    custom = build_camera(sensor="17.3x13.0", resolution="5280x3956", focal_mm=12.29)
    assert custom.image_width_px == 5280
    assert custom.name == "Custom camera"

    override = build_camera(preset="mavic-3e-wide", resolution="4000x3000")
    assert override.image_width_px == 4000
    assert override.sensor_width_mm == 17.3

    with pytest.raises(ValueError):
        build_camera(preset=None, sensor="17.3", resolution="5280x3956", focal_mm=12.29)


def test_parse_size_accepts_x_and_times():
    assert parse_size("17.3x13.0") == (17.3, 13.0)
    assert parse_size("17.3 × 13.0") == (17.3, 13.0)
    with pytest.raises(ValueError):
        parse_size("17.3")
