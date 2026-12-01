# Map package format (version 1)

The map package is what the drone hands to the UGV at the end of phase 1. It is written by
`scripts/build_map.py`, sent by `scripts/send_map.py` and read by
[`ugv_navigation/scripts/map_receiver.py`](../ugv_navigation/scripts/map_receiver.py).
Anything that changes this format must bump `version` in `map.json` and in both programs.

## Files

| File | What it is |
|---|---|
| `map.json` | Everything in one readable file: frame, grid, statistics, beds and lanes (below) |
| `occupancy.png` | 8-bit occupancy grid, north up: **0 = crop (occupied)**, **254 = free (straw/soil)**, **205 = unknown** |
| `map.yaml` | ROS 2 `map_server` file for `occupancy.png` (ENU, see below) |
| `layers.npz` | Per-cell arrays (NumPy): `labels`, `vari`, `seen`, `bed_id`, `lane_id`, `priority` |
| `preview.png` | Picture for people: beds outlined by health, lanes, origin, scale bar, north arrow |
| `MANIFEST.sha256` | SHA-256 of every file above, written last |
| `READY` | Created on the UGV by `send_map.py` once the copy is complete. Never read a package without it |

## Coordinates

All positions are **metres north and east of the drone's origin** (`takeoff_ned`), the same
frame as the UGV position fixes from `ugv_localizer.py`. For the two-phase mission the origin
is the flight controller's **EKF origin** (`--origin ekf`), so the map and the phase 2 fixes
line up; `map.json` → `frame.origin` records which origin the map used.

The grid is north up, east right. With `res` = `grid.resolution_m`:

```
cell (row r, col c) centre:   north = north_max - (r + 0.5) * res
                              east  = east_min  + (c + 0.5) * res
position -> cell:             r = floor((north_max - north) / res)
                              c = floor((east - east_min) / res)
```

`map.yaml` describes the same image the ROS way (ENU: x = east, y = north), with `origin` the
lower-left corner `[east_min, north_min, 0]`, `mode: trinary`, so `map_server` loads it as-is.
Convert positions with x = east, y = north.

## `map.json`

```json
{
  "format": "uav_field_mapping map package", "version": 1, "created": "2026-12-05 10:21:40",
  "frame": {"name": "takeoff_ned", "origin": "ekf", "axes": "..."},
  "grid": {"resolution_m": 0.05, "rows": 1067, "cols": 975,
           "north_max": 37.6, "north_min": -15.75, "east_min": -15.64, "east_max": 33.11,
           "cell_centre": "..."},
  "stats": {"cells_seen": 412000, "crop_m2": 325.0, "free_m2": 921.5},
  "priority": "unhealthy",
  "row_bearing_deg": 30.0,
  "beds": [ {"id": 4, "priority_rank": 1, "health": 0.5, "cover": 0.76, "vari": 0.03,
             "centre_ne": [12.0, 8.7], "end_a_ne": [-1.1, 1.1], "end_b_ne": [25.0, 16.2],
             "bearing_deg": 30.0, "length_m": 30.1, "width_m": 1.15, "area_m2": 34.6}, ... ],
  "lanes": [ {"id": 3, "priority_rank": 1, "beds": [4, 3], "best_bed_rank": 1,
              "centre_ne": [12.5, 9.6], "end_a_ne": [...], "end_b_ne": [...],
              "bearing_deg": 30.0, "length_m": 30.2, "width_m": 0.5}, ... ],
  "source": {"run": "...", "origin": "ekf", "frames_used": 182, "survey_height_m": 10.0, ...}
}
```

| Field | Meaning |
|---|---|
| `beds[]` | Crop beds, **sorted by priority** (`priority_rank` 1 first) |
| `beds[].health` | 0–1: half green cover, half greenness (VARI, scaled by `vari_good`). For ranking beds against each other, not an agronomic measurement |
| `beds[].cover`, `.vari` | The two parts of `health` |
| `beds[].end_a_ne`, `end_b_ne` | Ends of the bed's centre line (north, east); `bearing_deg` its direction, 0–180° from north |
| `lanes[]` | Free strips beside the beds (where the UGV drives), **sorted by priority**: lanes beside the highest-priority bed first |
| `lanes[].beds` | `id`s of the beds on either side (one for the outermost lanes) |
| `priority` | `unhealthy` (worst beds first) or `healthy` (best first), set when the map was built |
| `row_bearing_deg` | Main direction of the rows, 0–180° from north |
| `ugv_start` | Where the drone saw the UGV parked during the survey, or `null` if it never saw it (below) |

### `ugv_start`

```json
"ugv_start": {"centre_ne": [-0.62, 2.48], "plate_axis_deg": 30.0, "detections": 47, "spread_m": 0.11,
              "moved": false, "lane_id": 5, "lane_along_m": 29.1, "lane_across_m": 0.02,
              "lane_distance_m": 0.02, "near_end": "b", "note": "..."}
```

| Field | Meaning |
|---|---|
| `centre_ne` | Median of every detection of the UGV during the survey (north, east). Positioned through the same drone pose as the beds, so it is accurate relative to them |
| `plate_axis_deg` | Direction of the plate's long side, 0–180° (the plate looks the same both ways round, so the UGV side decides which way it faces: into its lane) |
| `detections`, `spread_m`, `moved` | How many frames saw it, the median distance of a detection from the centre, and `true` if that is over 0.3 m (it moved during the survey) |
| `lane_id`, `lane_along_m`, `lane_across_m`, `lane_distance_m`, `near_end` | The nearest lane, the position along it from `end_a_ne` and across it (+ = left of a→b), the distance outside it (0 = inside), and the lane end it is nearer to |

`ugv_navigation/scripts/lane_mission.py` uses it as the car's start pose.

## `layers.npz`

| Array | Type | Meaning |
|---|---|---|
| `labels` | uint8 | 0 unknown, 1 crop, 2 free |
| `vari` | float32 | Mean greenness (VARI) of crop cells; NaN elsewhere |
| `seen` | uint8 | 1 where the drone saw the ground |
| `bed_id`, `lane_id` | int16 | Which bed / lane a cell belongs to (`id` in `map.json`), 0 = none |
| `priority` | uint8 | 1 on the priority strip beside the chosen bed(s) |
