import json
from pathlib import Path

import pytest

from drone_inspection_grid.cli import main

ROOT = Path(__file__).resolve().parents[1]
BBOX = "127.0000,37.5000,127.0012,37.5008"


def test_presets_command(capsys):
    assert main(["presets"]) == 0
    out = capsys.readouterr().out
    assert "mavic-3e-wide" in out
    assert "5280×3956" in out


def test_gsd_command_text(capsys):
    assert main(["gsd", "--camera", "mavic-3e-wide", "--altitude", "30"]) == 0
    out = capsys.readouterr().out
    assert "GSD:" in out
    assert "0.800 cm/px" in out
    assert "Line spacing:" in out


def test_gsd_command_json_and_target_gsd(capsys):
    assert main(["gsd", "--camera", "mavic-3e-wide", "--target-gsd", "1.0", "--json"]) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["gsd_cm_per_px"] == pytest.approx(1.0, abs=0.001)
    assert data["altitude_m"] == pytest.approx(37.51, abs=0.05)


def test_gsd_requires_altitude_or_target(capsys):
    assert main(["gsd", "--camera", "mavic-3e-wide"]) == 2
    assert "error:" in capsys.readouterr().err
    assert main(["gsd", "--camera", "mavic-3e-wide", "--altitude", "30", "--target-gsd", "1"]) == 2


def test_gsd_custom_camera_requires_all_fields(capsys):
    assert main(["gsd", "--sensor", "17.3x13.0", "--altitude", "30", "--res", "5280x3956"]) == 2
    assert main(["gsd", "--sensor", "17.3x13.0", "--res", "5280x3956", "--focal", "12.29", "--altitude", "30"]) == 0
    assert "Custom camera" in capsys.readouterr().out


def test_plan_with_bbox_writes_outputs(tmp_path, capsys):
    out_dir = tmp_path / "mission"
    rc = main([
        "plan", "--bbox", BBOX, "--camera", "mavic-3e-wide",
        "--altitude", "30", "--heading", "0", "--name", "Wall check",
        "--out-dir", str(out_dir),
    ])
    assert rc == 0
    out = capsys.readouterr().out
    assert "GSD:" in out and "Outputs:" in out
    for name in ("mission.json", "mission.csv", "mission.geojson", "mission-preview.html"):
        assert (out_dir / name).exists(), name
    data = json.loads((out_dir / "mission.json").read_text())
    assert data["name"] == "Wall check"
    assert data["photo_count"] > 0


def test_plan_with_area_file_and_prefix(tmp_path):
    rc = main([
        "plan", "--area-file", str(ROOT / "examples" / "retaining-wall-area.json"),
        "--camera", "mavic-3e-wide", "--target-gsd", "1.2", "--heading", "30",
        "--out-dir", str(tmp_path), "--prefix", "wall",
    ])
    assert rc == 0
    data = json.loads((tmp_path / "wall.json").read_text())
    assert data["gsd_cm_per_px"] == pytest.approx(1.2, abs=0.005)
    assert data["heading_deg"] == 30.0


def test_plan_with_polygon_text(tmp_path):
    polygon = "127.0000,37.5000;127.0008,37.5000;127.0008,37.5005;127.0004,37.5008;127.0000,37.5005"
    rc = main(["plan", "--polygon", polygon, "--camera", "mavic-3e-wide", "--altitude", "40",
               "--front-overlap", "75", "--side-overlap", "65", "--out-dir", str(tmp_path)])
    assert rc == 0
    data = json.loads((tmp_path / "mission.json").read_text())
    assert data["front_overlap"] == 0.75
    assert data["side_overlap"] == 0.65
    assert len(data["polygon"]) == 5


def test_plan_rejects_bad_bbox(tmp_path, capsys):
    assert main(["plan", "--bbox", "127.001,37.5,127.0,37.6", "--camera", "mavic-3e-wide",
                 "--altitude", "30", "--out-dir", str(tmp_path)]) == 2
    assert "error:" in capsys.readouterr().err


def test_plan_rejects_invalid_area_file(tmp_path, capsys):
    bad = tmp_path / "area.json"
    bad.write_text(json.dumps({"something": 1}))
    assert main(["plan", "--area-file", str(bad), "--camera", "mavic-3e-wide",
                 "--altitude", "30", "--out-dir", str(tmp_path)]) == 2
    assert "area file" in capsys.readouterr().err


def test_plan_accepts_geojson_polygon(tmp_path):
    geojson = {
        "type": "Feature",
        "properties": {},
        "geometry": {
            "type": "Polygon",
            "coordinates": [[[127.0, 37.5], [127.001, 37.5], [127.001, 37.5006], [127.0, 37.5006], [127.0, 37.5]]],
        },
    }
    area = tmp_path / "area.geojson"
    area.write_text(json.dumps(geojson))
    rc = main(["plan", "--area-file", str(area), "--camera", "mavic-3e-wide",
               "--altitude", "35", "--out-dir", str(tmp_path / "o")])
    assert rc == 0
    data = json.loads((tmp_path / "o" / "mission.json").read_text())
    assert len(data["polygon"]) == 4


def test_plan_unknown_preset_is_argparse_error(tmp_path):
    with pytest.raises(SystemExit) as exc:
        main(["plan", "--bbox", BBOX, "--camera", "nope", "--altitude", "30", "--out-dir", str(tmp_path)])
    assert exc.value.code == 2
