# drone-inspection-grid

GSD (ground sample distance) and overlap calculator with an inspection grid planner for bridge, retaining-wall and facade drone surveys. Give it a survey area, a camera and an altitude — it returns the photo footprint, required GSD, line spacing, trigger distance, and a full serpentine waypoint grid exported as JSON, CSV, GeoJSON and a self-contained HTML preview.

No external dependencies, Python 3.9+.

## Why

Photogrammetry and inspection imagery fails mostly for boring reasons: images are shot with less overlap than planned, the GSD does not match the deliverable, or nobody can reproduce what grid was actually flown. This tool keeps the geometry in one place, makes the numbers explicit, and writes a mission file that can be reviewed before the flight and attached to the report afterwards.

## Install

```bash
git clone https://github.com/wahrahwahrah/drone-inspection-grid.git
cd drone-inspection-grid
pip install -e .
```

Or run it without installing: `python -m drone_inspection_grid ...` from the repository root.

## Quick start

### 1. GSD and footprint for a camera at a given height

```console
$ drone-inspection-grid gsd --camera mavic-3e-wide --altitude 35
Camera:            DJI Mavic 3E / 3M wide camera (24 mm equiv)
Sensor:            17.3 × 13 mm, 5280 × 3956 px (20.9 MP), 12.29 mm (24.6 mm equiv)
Altitude AGL:      35.00 m
GSD:               0.933 cm/px
Footprint:         49.3 m across × 36.9 m along (landscape)
Overlap:           front 80% / side 70%
Line spacing:      14.78 m
Trigger distance:  7.38 m between photos
```

### 2. Solve altitude for a target GSD

```console
$ drone-inspection-grid gsd --camera mavic-3e-wide --target-gsd 0.8
Camera:            DJI Mavic 3E / 3M wide camera (24 mm equiv)
Sensor:            17.3 × 13 mm, 5280 × 3956 px (20.9 MP), 12.29 mm (24.6 mm equiv)
Altitude AGL:      30.01 m (solved for target GSD 0.8 cm/px)
GSD:               0.800 cm/px
Footprint:         42.2 m across × 31.6 m along (landscape)
Overlap:           front 80% / side 70%
Line spacing:      12.67 m
Trigger distance:  6.33 m between photos
```

### 3. Plan a grid mission and export it

```console
$ drone-inspection-grid plan \
    --bbox 127.0000,37.5000,127.0010,37.5006 \
    --camera mavic-3e-wide --altitude 40 --heading 30 \
    --name "Retaining wall segment A" --out-dir mission-output
Mission:      Retaining wall segment A
Area:         5,888 m²
GSD:          1.066 cm/px at 40.00 m AGL
Footprint:    56.3 m across × 42.2 m along
Overlap:      front 80% / side 70% → line spacing 16.89 m, trigger 8.44 m (2.8 s at 3 m/s)
Grid:         7 lines, 53 photos, heading 30°
Flight path:  546 m (transit 128 m), ≈ 3.0 min
Outputs:      json=mission-output/mission.json csv=mission-output/mission.csv geojson=mission-output/mission.geojson html=mission-output/mission-preview.html
```

Command-line inputs for the survey area (all in GeoJSON order, `lon,lat`):

| Flag | Example |
| --- | --- |
| `--bbox MIN_LON,MIN_LAT,MAX_LON,MAX_LAT` | `--bbox 127.0000,37.5000,127.0010,37.5006` |
| `--polygon "LON,LAT;LON,LAT;..."` | `--polygon "127.0,37.5;127.001,37.5;127.001,37.5006;127.0,37.5006"` |
| `--area-file file.json` | `[[lon,lat],...]`, a GeoJSON `Polygon`/`Feature`, or `{"bbox": [...]}` / `{"polygon": [...]}` |

See [`examples/retaining-wall-area.json`](examples/retaining-wall-area.json) for a ready-to-run area file.

## Commands

| Command | Purpose |
| --- | --- |
| `drone-inspection-grid presets` | List built-in camera presets |
| `drone-inspection-grid gsd` | GSD, footprint, line spacing and trigger distance for one camera/altitude |
| `drone-inspection-grid plan` | Build a serpentine grid over a polygon and export JSON / CSV / GeoJSON / HTML |

Useful `plan` options: `--target-gsd` (solve altitude), `--heading` (flight-line bearing, 0 = north–south, 90 = east–west), `--front-overlap`/`--side-overlap` (percent), `--orientation landscape|portrait`, `--turn-extension` (lead-in/lead-out per line), `--speed`, `--gimbal-pitch`, `--min-line-length`, `--prefix`.

Any camera works without a preset:

```bash
drone-inspection-grid gsd --sensor 17.3x13.0 --res 5280x3956 --focal 12.29 --altitude 40
```

The built-in presets hold the published physical sensor size and focal length of the DJI Mavic 3E / 3M wide camera and the Mavic 3 Pro wide camera (4/3 CMOS, 20 MP, 24 mm equivalent). Always confirm against your own aircraft's spec sheet; `--sensor`, `--res` and `--focal` override any preset field.

## How the numbers are computed

```
GSD [cm/px]        = (sensor_width_mm / image_width_px) × (altitude_m / focal_length_mm) × 100
altitude [m]       = (GSD_cm / 100) × image_width_px × focal_length_mm / sensor_width_mm
footprint [m]      = GSD_m × pixel dimensions (width across track, height along track)
line spacing [m]   = footprint_across × (1 − side_overlap)
trigger distance[m]= footprint_along  × (1 − front_overlap)
```

Grid construction:

1. The polygon is projected to a local tangent plane (equirectangular approximation using the WGS84 metres-per-degree series; sub-metre accuracy for areas up to a few kilometres).
2. The plane is rotated so that flight lines run along the chosen heading. Lines are placed symmetrically across the polygon's perpendicular extent at `line_spacing`, and each line is intersected with the polygon (concave shapes are split into separate sub-lines).
3. Photos are spaced evenly from one end of each clipped line to the other, never farther apart than `trigger_distance`. Lines alternate direction (serpentine).
4. Each line gets a `turn_extension` lead-in and lead-out so the aircraft has reached ground speed before the first frame.

All geometry assumes a nadir camera and a flat ground plane. Altitude is above the ground directly under the aircraft; add the height difference when the take-off point is not level with the inspected surface.

## Outputs

| File | Contents |
| --- | --- |
| `mission.json` | Full mission record (schema `drone-inspection-grid/mission@1`): camera, GSD, footprint, overlaps, grid statistics, flight lines and every waypoint |
| `mission.csv` | One row per waypoint: index, line, photo, action (`entry`/`photo`/`exit`), segment, latitude, longitude, altitude |
| `mission.geojson` | `FeatureCollection` with the survey polygon, the flight path `LineString` and one `Point` per photo |
| `mission-preview.html` | Self-contained preview page (inline SVG): stat cards, flight path drawn to scale, scale bar, line table and parameters |

CSV excerpt:

```csv
waypoint_index,line_index,photo_index,action,segment,latitude,longitude,altitude_m
0,0,,entry,start,37.5004842,126.9999717,40.00
1,0,0,photo,line,37.5005232,127.0000000,40.00
2,0,1,photo,line,37.5005616,127.0000278,40.00
3,0,2,photo,line,37.5006000,127.0000557,40.00
4,0,,exit,line,37.5006390,127.0000839,40.00
5,1,,entry,transit,37.5006390,127.0003045,40.00
```

## Development

```bash
pip install -e .
pip install pytest
pytest -q
```

The test suite covers the optical formulas, polygon clipping on convex and concave areas, heading handling, serpentine ordering, lead-in extension, all four exporters and the CLI.

## Roadmap

- DJI WPML (`.kmz`) and Litchi CSV waypoint export behind optional extras
- Terrain-following altitude from a DEM (GeoTIFF)
- Oblique facade passes (camera pitch ≠ −90°) with vertical grid spacing
- KML/KMZ boundary import and export
- Batch "what-if" table across altitudes and overlap settings

## License

MIT © Seokjong Yoon
