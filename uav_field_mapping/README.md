# UAV field mapping

Phase 1 of the mission (see [`../MISSION.md`](../MISSION.md)): the drone flies a survey grid
over the field, the frames are turned into a map of **crop beds (occupied)** and **straw lanes
(free)** in metres, every bed gets a health score, and the map is sent to the UGV.

```
survey_mission.py ─▶ flight controller (AUTO): passes over the field, then hover above takeoff
                              │
ugv_localizer.py  ─▶ ~/recordings/<run>/  raw video + drone pose for every frame
                              │
build_map.py      ─▶ <run>/map_package/   occupancy grid, beds by health, lanes (metres)
                              │
send_map.py       ─Wi-Fi─▶ UGV ~/maps/incoming/  ─▶  ugv_navigation/scripts/map_receiver.py
```

The map is built with the drone's own position and attitude (flight controller), so it is in
the **same frame as the UGV position fixes** from [`ugv_pose_estimation`](../ugv_pose_estimation/).
`field_mapper.py` is a live version that needs no flight controller (frames lined up by image
matching), for tests.

- [Setup](#setup)
- [Running](#running)
- [What the map contains](#what-the-map-contains)
- [Parameters](#parameters)
- [Tests](#tests)
- [How it works](#how-it-works)
- [Findings](#findings)
- [Limitations and next steps](#limitations-and-next-steps)

---

## Setup

Runs on the XU4 next to `ugv_pose_estimation` and uses its `car_detector.py` and
`ugv_localizer.py` (nothing is copied). Needs only what that section installs (OpenCV, NumPy,
pymavlink). From the repository:

```bash
cd uav-ugv-crop-monitoring/uav_field_mapping
python3 tests/test_build_map.py          # quick check that everything imports and works
```

For `send_map.py`, let the XU4 log in to the Orange Pi without a password (once):

```bash
ssh-keygen -t ed25519                    # on the XU4; press Enter at every question
ssh-copy-id orangepi@192.168.4.1         # the UGV's address
```

The camera must be calibrated (`ugv_pose_estimation/uav/xu4/camera_calib.json`, see
[Calibration](../ugv_pose_estimation/README.md#calibration)); without it positions near the image
edges are off.

---

## Running

The full field-day sequence is in [`../MISSION.md`](../MISSION.md). The individual steps:

### 1. Plan and upload the survey

Stand the drone at the takeoff point. Describe the field relative to it: the direction of the
long side (`--heading`, degrees from north, e.g. read the drone's yaw with
`fc_attitude.py` while it points along the beds), the corner where the passes start
(`--corner N,E` metres from takeoff, `0,0` if you take off at that corner), and its size.

```bash
cd scripts
# check the plan on a laptop first (no flight controller needed)
python3 survey_mission.py --home 31.4704,74.4106 --heading 30 --corner 0,0 --length 30 --width 15 --alt 10
# on the XU4: read the takeoff point from the flight controller and upload
python3 survey_mission.py --fc /dev/serial/by-id/<ArduPilot entry> --heading 30 --corner 0,0 \
  --length 30 --width 15 --alt 10
```

It prints the number of passes, their spacing and the flight time, writes `survey.png` (look at
it), `survey.waypoints` (opens in Mission Planner) and `survey.json`, asks before uploading, then
reads the mission back to confirm. **It never arms the drone or changes the flight mode.** The
mission is: take off → set speed → the passes → back above the takeoff point → **hover there
(LOITER_UNLIM) until the pilot changes mode**. There is no landing in it.

Upload before starting `ugv_localizer.py`: only one program can use the flight controller's USB
port. Alternatively, open `survey.waypoints` in Mission Planner and upload it from there.

### 2. Record the survey

Run `ugv_localizer.py` as usual but with **`--origin ekf`**, and keep the raw video (no
`--no-raw` / `--no-record`). Take off in LOITER, switch to AUTO. When the drone hovers above
the takeoff point again, stop the localizer (Ctrl+C; the drone keeps hovering, the flight
controller flies it).

### 3. Build the map

```bash
RUN=~/recordings/$(ls -t ~/recordings | head -1)
python3 build_map.py $RUN
```

About 30–60 s on the XU4 for a 3-minute survey (`--step 3` for faster). It keeps only frames
flown at the steady survey height (the climb and the return are skipped), masks out the UGV,
and prints the beds by priority and the lanes beside them. Look at `$RUN/map_package/preview.png`.

**Only the surveyed field is kept.** Run from the folder where `survey_mission.py` wrote
`survey.json` (`uav_field_mapping/scripts`), and the map is cropped to that field rectangle
(+1 m), placed from the takeoff point (where the drone sat when the recording started).
Neighbouring beds, trees and other fields are left out. It warns if crop lies just outside the
crop: the real field is then bigger than, or offset from, what was planned. Give the real one
with `--field HEADING,CORNER_N,CORNER_E,LENGTH,WIDTH` (same meaning as `survey_mission.py`'s
options) and run `build_map.py` again: no need to fly again. `--no-crop` maps everything seen.

If the UGV was parked in the field during the survey, it also prints where the drone saw it
(`UGV: parked at N .. E .. , 0.02 m from lane id 5, end b`) and saves that in `map.json` as
`ugv_start`: the car's start pose for driving without the drone
([`ugv_navigation`](../ugv_navigation/), `lane_mission.py`). The map can be built any time after
landing: it only reads the recording.

### 4. Send it to the UGV

```bash
python3 send_map.py $RUN/map_package --to orangepi@192.168.4.1
```

On the UGV, `python3 ugv_navigation/scripts/map_receiver.py --watch` shows it as soon as it
arrives (see [`../ugv_navigation`](../ugv_navigation/)).

### Live mapping without the flight controller

```bash
python3 field_mapper.py --stream 8080 --quiet --map-every 2 --no-annotated
python3 field_mapper.py --source ~/recordings/<run>/raw_000.avi --stream 8080 --no-record
```

The stream shows the camera view (crop tinted green, straw pale, beds outlined by health, the
priority strip in yellow, the UGV boxed) beside the stitched map. Its map is in map cells
relative to the first frame, not metres, so it is for testing and tuning, not for the UGV.

---

## What the map contains

Format, field by field: [`MAP_FORMAT.md`](MAP_FORMAT.md). In short: an occupancy grid
(5 cm cells, crop = occupied, straw = free, also as a ROS `map_server` map), every crop bed with
its centre line, size and **health** (0–1: half green cover, half greenness), every straw lane
with the beds on either side, both **sorted by priority**, and a preview picture.

Priority is `--priority unhealthy` (default: least healthy beds first, e.g. to inspect or treat
them) or `--priority healthy`.

---

## Parameters

### `build_map.py`

| Option | Default | Description |
|---|---|---|
| `run` | — | recording folder from `ugv_localizer.py` |
| `--out` | `<run>/map_package` | where to write the package |
| `--res` | `0.05` | cell size, metres |
| `--step` | `2` | use every Nth frame |
| `--min-height` / `--height-band` | `4` / `1.5` | ignore frames below 4 m, and more than 1.5 m from the survey height |
| `--max-tilt` | `12` | ignore frames tilted more than this (deg) |
| `--row-smooth-m` / `--lane-m` / `--lane-search-m` | `2.0` / `0.5` / `1.5` | along-row smoothing; width of the priority strip; how far beside a bed a lane reaches |
| `--min-bed-m2` | `1.0` | smallest bed kept |
| `--calib` / `--hfov` | the run's calibration | camera calibration override |
| `--priority` | `unhealthy` | `unhealthy` or `healthy` first |
| `--survey` | `./survey.json` if written in the 12 h before the recording | keep only this surveyed field |
| `--field` | from `survey.json` | `HEADING,CORNER_N,CORNER_E,LENGTH,WIDTH`: the field to keep, relative to the takeoff point |
| `--crop-margin` / `--no-crop` | `1.0` / off | metres kept around the field; or map everything seen |
| `--home-ne` | from the recording | `N,E` of the takeoff point, if the recording started in the air |
| segmentation | see below | the same colour settings as the live mapper |

### Colour settings (all programs)

Tuned on the 30 November 2026 flight (white balance 5000–5500 K, locked).

| Option | Default | Description |
|---|---|---|
| `--crop-hue-min` / `--crop-hue-max` | `20` / `90` | OpenCV hue range of crop. Straw shown as crop → raise; crop shown as straw → lower |
| `--crop-sat-min` | `20` | minimum colour strength for crop (pale green still counts) |
| `--vari-good` | `0.10` | greenness that counts as fully healthy: set it to the `vari` of your best beds |
| `--min-elong` | `1.8` | beds and lanes must be at least this long:wide |

### `survey_mission.py`

| Option | Default | Description |
|---|---|---|
| `--heading` / `--corner` / `--length` / `--width` | — / `0,0` / — / — | the field, relative to the takeoff point |
| `--alt` / `--speed` | `10` / `2` | survey height (m above takeoff) and ground speed (m/s). The speed is set twice in the mission (after takeoff and at the first waypoint): ArduPilot resets it to `WPNAV_SPEED` at the first waypoint otherwise |
| `--sidelap` | `0.6` | side overlap between passes |
| `--overrun` | `3` | fly this far past each end of the field |
| `--calib` / `--hfov` / `--cam-rot` | the XU4 calibration / `60` / `0` | camera, for the pass spacing |
| `--home` / `--fc` | — | plan only at this LAT,LON / read home from the flight controller and upload |

### `field_mapper.py`

As before: `--stream`, `--stream-width`, `--stream-every`, `--map-every`, `--map-min-beds`,
`--no-raw`, `--no-annotated`, `--no-record`, `--udp`, plus the colour settings above.

---

## Tests

```bash
python3 tests/test_build_map.py        # survey -> map in metres (3 camera/height set-ups)
python3 tests/test_survey_mission.py   # coverage, spacing, Mission Planner file, upload sequence
python3 tests/test_send_map.py         # delivery with READY, damaged package refused
python3 tests/test_field_mapper.py     # segmentation, health ranking, image stitching
```

None needs hardware. `tests/sim_field.py` renders a 30 × 15 m field (9 beds, one deliberately
unhealthy) through the real camera model with lens distortion, from simulated survey flights,
into folders that look exactly like `ugv_localizer.py` recordings. Current results: every bed
found, centres within 3–4 cm, direction within 0.1°, the unhealthy bed ranked first, the climb
ignored, lanes separated (0.47–0.51 m measured, 0.6 m true).

The flight-controller upload is tested against a simulated flight controller only; test it with
ArduPilot SITL or on the bench (props off) before the first flight.

---

## How it works

1. **Segmentation** (`field_segmentation.py`): per pixel, crop = green hue (OpenCV 20–90) with
   some colour; free = yellow/brown straw and soil. Greenness is VARI = (G − R) / (G + R − B).
2. **Placing frames** (`field_map.py`, `GroundMap`): each frame is undistorted and projected onto
   the ground with the drone's position and attitude at capture time (the same maths as
   `ugv_localizer.py`), then added to a 5 cm grid; the middle of each frame counts more than its
   edges. Height comes from the rangefinder if fitted, else from the flight controller (flat field).
3. **Beds**: the crop share is smoothed along the row direction, beds are the areas above 50 %,
   small holes (patchy plants) are filled. Health = 0.5 × green cover + 0.5 × greenness.
4. **Lanes**: free ground with a bed directly beside it (across the rows), so the open headlands
   don't join every lane into one; thin bridges around bed ends are removed.
5. **Priority**: beds sorted by health; lanes sorted by the best-ranked bed beside them.

---

## Findings

**30 November 2026 flight (live mapper, no flight controller):** 4 minutes over the field, about
5 fps on the XU4, stitching held 76 % of frames, 9 beds mapped once the colour settings were
retuned. The first settings (hue 24, saturation 35) called the pale, sparse green inside the
beds straw, so beds came out as thin broken strips; hue 20 / saturation 20 matches the field.
A strip of bare soil along the field edge is mapped as free, correctly.

**Image stitching loses track on sharp turns** and slowly drifts, which is why the mission map
uses the flight controller's pose instead. Repetitive rows can also make it match the
neighbouring bed; it rejects jumps and turns that a drone can't make between two frames.

**Speed on the XU4:** recording the overlay video and streaming it cost more than the vision.
`--no-annotated` (raw only; the overlay view can be regenerated from raw) and `--stream-every 2`
help; `--map-every 2` and `--seg-width 240` if still slow.

---

## Limitations and next steps

- Not yet flown with the flight controller: the first real survey will tell how well the drone's
  GPS and heading hold the map together between passes (expect beds to be consistent to tens of
  centimetres, and the whole map to be off by the GPS error, 0.5–2 m without RTK).
- Health is a relative RGB indicator, not an agronomic measurement (no near-infrared camera).
- The field is assumed flat (or measured by a rangefinder).
- Next: live mapping inside `ugv_localizer.py` (one program for the camera), and the UGV-side
  planner in [`../ugv_navigation`](../ugv_navigation/).
