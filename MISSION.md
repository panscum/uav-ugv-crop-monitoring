# Mission: field-day run

The two-phase mission, step by step, with the exact commands. Details of each program are in its
section's README; this file is the order to run them in.

- **Phase 1, map the field:** a survey grid is uploaded → the drone flies it in AUTO while the XU4
  records → the drone returns above the takeoff point and **hovers (no landing)** → the XU4
  builds the map → the map is sent to the UGV.
- **Phase 2, drive:** the drone localises the UGV in the same map frame and sends fixes over
  ESP-NOW; the UGV uses the map and the fixes to drive the lanes in priority order.

**Both phases must use the flight controller's EKF origin (`--origin ekf`)**, so the map and the
phase 2 fixes are in the same frame. The EKF origin is set once per boot when the GPS gets a
fix, so **do not reboot or unplug the flight controller between the phases**.

- [Before going to the field](#before-going-to-the-field)
- [At the field: setup](#at-the-field-setup)
- [Phase 1: map the field](#phase-1-map-the-field)
- [Phase 2: drive](#phase-2-drive)
- [After the run](#after-the-run)
- [If something goes wrong](#if-something-goes-wrong)

---

## Before going to the field

Once, at home (each step is described in the linked README):

| Done? | What | Where |
|---|---|---|
| ☐ | Drone camera calibrated: `ugv_pose_estimation/uav/xu4/camera_calib.json` exists | [Calibration](ugv_pose_estimation/README.md#calibration) |
| ☐ | All tests pass on the XU4 and the Orange Pi (commands below) | |
| ☐ | XU4 can log in to the Orange Pi without a password (`ssh-copy-id orangepi@192.168.4.1`) | [uav_field_mapping Setup](uav_field_mapping/README.md#setup) |
| ☐ | Survey upload tried on ArduPilot SITL **or** on the bench with **props off** (only tested against a simulated flight controller so far) | [uav_field_mapping Tests](uav_field_mapping/README.md#tests) |
| ☐ | Flight controller has a GPS fix outdoors and the compass is calibrated | Mission Planner |
| ☐ | Car firmware and `espnow_monitor.py` working with the drone ESP32 | [ugv_pose_estimation](ugv_pose_estimation/README.md#running-pose-estimation) |
| ☐ | Batteries charged: one drone pack must cover the survey (~3 min), the map build while hovering (~1 min) and phase 2 | |

```bash
# on the XU4, from the repository
git pull
python3 ugv_pose_estimation/tests/test_localizer_synthetic.py
cd uav_field_mapping && python3 tests/test_build_map.py && python3 tests/test_survey_mission.py \
  && python3 tests/test_send_map.py && cd ..

# on the Orange Pi, from the repository
git pull
cd ugv_navigation && python3 tests/test_map_receiver.py && cd ..
```

Each prints `ALL PASSED` at the end.

---

## At the field: setup

1. **Network:** put the laptop, XU4 and Orange Pi on the same Wi-Fi (the UGV's access point,
   UGV at `192.168.4.1`, or the phone hotspot; then use the Orange Pi's hotspot address wherever
   `192.168.4.1` appears below). Open one remote terminal to the XU4 and one to the Orange Pi.
2. **Measure the field relative to the takeoff point** (needed for the survey):
   - `--heading`: the direction of the beds, degrees from north. Point the drone's nose along a
     bed and read its yaw with `python3 fc_attitude.py` (in `ugv_pose_estimation/uav/xu4/`).
   - `--corner N,E`: metres north and east from the takeoff point to the field corner where the
     passes start (`0,0` if you take off at that corner).
   - `--length` / `--width`: the field size along and across the beds (about 30 and 15 m).
3. **Place the UGV** at the start of a lane, powered on, out of the way of the takeoff point.
4. **Power on the drone** and wait for a GPS fix (Mission Planner or the flight controller LED).
   From now on, don't reboot the flight controller.

---

## Phase 1: map the field

### 1.1 Plan and upload the survey (XU4, drone on the ground, disarmed)

```bash
cd ~/uav-ugv-crop-monitoring/uav_field_mapping/scripts
python3 survey_mission.py --fc /dev/serial/by-id/<ArduPilot entry> \
  --heading 30 --corner 0,0 --length 30 --width 15 --alt 10
```

Replace the numbers with what you measured. It prints the passes, spacing and flight time and
writes `survey.png`: **look at it** (copy it to the laptop with
`scp <user>@<xu4-ip>:uav-ugv-crop-monitoring/uav_field_mapping/scripts/survey.png .`) and check
that the passes cover the field. Answer `y` to upload; it reads the mission back to confirm.
It never arms the drone or changes its mode.

For a 30 × 15 m field at 10 m: 5 passes, about 195 m, about 3 minutes.

### 1.2 Start the UGV map receiver (Orange Pi)

```bash
cd ~/uav-ugv-crop-monitoring/ugv_navigation/scripts
python3 map_receiver.py --watch
```

Leave it running; it waits for the map.

### 1.3 Start recording (XU4, still on the ground, BEFORE arming)

Only one program can use the flight controller's USB port, so this comes after the upload.

```bash
cd ~/uav-ugv-crop-monitoring/ugv_pose_estimation/uav/xu4
tmux new -s map
python3 ugv_localizer.py --plate-length 0.438 --plate-width 0.204 --plate-height 0.184 \
  --fc /dev/serial/by-id/<ArduPilot entry> --origin ekf --stream 8080
```

Keep the raw video: **no** `--no-raw` or `--no-record`. Check `http://<xu4-ip>:8080` shows the
camera. Ctrl+B then D leaves it running if the Wi-Fi drops; `tmux attach -t map` brings it back.

### 1.4 Fly the survey (pilot)

1. Arm and take off in **LOITER**, climb a few metres.
2. Switch to **AUTO**. The drone climbs to the survey height, flies the passes and returns above
   the takeoff point, where it **hovers** (LOITER_UNLIM) until the pilot changes mode.
3. Keep the RC in hand the whole time; switch back to LOITER to take over at any moment.

### 1.5 Stop recording and build the map (XU4, drone hovering)

When the drone hovers above the takeoff point: in the localizer's terminal press **Ctrl+C**
(the flight controller keeps flying the drone). Then:

```bash
cd ~/uav-ugv-crop-monitoring/uav_field_mapping/scripts
RUN=~/recordings/$(ls -t ~/recordings | head -1)
python3 build_map.py $RUN
```

About 30–60 s (add `--step 3` if the battery is low). It prints the beds by priority (least
healthy first by default; `--priority healthy` flips it) and the lanes beside them. If it warns
that the run did not use `--origin ekf`, the map won't line up with phase 2: fix and re-fly.

Optional, on the laptop: `scp <user>@<xu4-ip>:recordings/<run>/map_package/preview.png .`

### 1.6 Send the map to the UGV (XU4)

```bash
python3 send_map.py $RUN/map_package --to orangepi@192.168.4.1
```

The Orange Pi's `map_receiver.py` prints the map summary and
`-> ~/maps/current now points to this map`. **Phase 1 is done.**

---

## Phase 2: drive

The drone stays hovering above the field (or the pilot moves it in LOITER to keep the UGV in
view: `follow_ugv.py`, which will do this automatically, is not written yet).

### 2.1 Start the pose receiver (Orange Pi)

```bash
cd ~/uav-ugv-crop-monitoring/ugv_pose_estimation/ugv/pose_receiver
.venv/bin/python espnow_monitor.py --receive-only
```

### 2.2 Start the localizer with the same origin (XU4)

```bash
cd ~/uav-ugv-crop-monitoring/ugv_pose_estimation/uav/xu4
tmux new -s ugv
python3 ugv_localizer.py --plate-length 0.438 --plate-width 0.204 --plate-height 0.184 \
  --fc /dev/serial/by-id/<ArduPilot entry> --origin ekf \
  --serial /dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_7C:4F:AD:2A:9F:04-if00 \
  --stream 8080
```

The XU4 dashboard should show **UGV FOUND** and **SERIAL connected**; the car monitor
**FRESH** with x/y. Those x/y are north/east in metres in the map's frame: check them against
the map (on the Orange Pi, in a second terminal):

```bash
cd ~/uav-ugv-crop-monitoring/ugv_navigation/scripts
python3 map_receiver.py --where <x>,<y>      # should say "free" and name the lane the UGV is in
```

A difference of 0.5–2 m is normal (drone GPS error); much more means the origins don't match.

### 2.3 Drive

The global EKF and lane planner (`ugv_navigation/scripts/global_ekf.py`, `lane_planner.py`) are
not written yet. Until then, drive one lane at a time with the stereo row follower, starting with
the lane the map ranks first (**L1**), as in
[`ugv_corridor_following/FIELD_STRAW.md`](ugv_corridor_following/FIELD_STRAW.md):

```bash
cd ~/uav-ugv-crop-monitoring/ugv_corridor_following
ros2 launch launch/row_follow.launch.py follower:=field camera_z:=0.17 camera_pitch_deg:=10.9
# second terminal:
python3 scripts/row_drive.py --profile field --drive
```

The drone's fixes and the car monitor log are recorded meanwhile, for building and tuning the
EKF later.

### 2.4 Finish

Stop the UGV, Ctrl+C the programs on both computers (so videos and logs close properly), and the
pilot lands the drone.

---

## After the run

- Copy the recordings off the XU4 (`~/recordings/<run>/`, including `map_package/`) and the car
  logs (`ugv_pose_estimation/ugv/pose_receiver/results/espnow-logs/`). They are kept out of git.
- Note what went wrong and the colour settings used, for the section READMEs' Findings.

---

## If something goes wrong

| Problem | What to do |
|---|---|
| `survey_mission.py` can't open the port | Another program (the localizer, Mission Planner over USB) has it: stop that first |
| Upload rejected / read-back differs | Don't fly AUTO. Open `survey.waypoints` in Mission Planner and upload it from there |
| Drone does something unexpected in AUTO | Switch to LOITER (or RTL) on the RC |
| `build_map.py` finds few or broken beds | Check `preview.png`; tune the colour settings ([uav_field_mapping Parameters](uav_field_mapping/README.md#colour-settings-all-programs)) and run it again on the same recording, no need to re-fly |
| `send_map.py` asks for a password or times out | SSH key not set up, or not on the same network: check with `ssh orangepi@192.168.4.1` |
| `map_receiver.py` warns about the origin | The survey wasn't recorded with `--origin ekf`: re-fly phase 1 |
| Phase 2 positions are many metres off the map | The flight controller was rebooted between phases (new EKF origin), or `--origin ekf` was missing: re-fly phase 1 |
| Battery low during phase 1.5 | Land. A battery swap normally reboots the flight controller (new EKF origin), so the map won't line up with phase 2: still build it to check the settings, but re-fly phase 1 before phase 2 |
