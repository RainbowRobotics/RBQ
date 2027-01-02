---
layout: doc
outline: deep
---

# PTZ Camera Services

Position, speed and actions of the optional PTZ camera payload. Request and response rules shared by every service are on [Service Reference](/software/sdk/ros/services#rules).

## PTZ {#ptz}

### `/rbq/ptz/set_param`

| Field | Value |
|:---|:---|
| Type | `rcl_interfaces/srv/SetParameters` |
| Description | PTZ position and speed, and the thermal camera. All values are numbers except `thermal_roi` (a string). |

| Name | Unit | Description |
|:---|:---|:---|
| `pan` / `tilt` | rad | Target angle, same ranges as [`/rbq/cmd/ptz`](/software/sdk/ros/topics/ptz#vision-ptz-camera) |
| `zoom` | × | Target zoom, same range as `/rbq/cmd/ptz` |
| `pan_vel` / `tilt_vel` | — | Turn at this speed: 1 = 91 deg/s ÷ current zoom, capped at 35 deg/s (pan) and 24 deg/s (tilt) |
| `zoom_vel` | — | Zoom continuously: sign = direction (+ in, − out), size = camera speed 1–4 (rounded; any non-zero value below 1 is speed 1). `0` stops |
| `aim_x` / `aim_y` | 0–1 | Aim at a point — turn pan and tilt so this point of the zoom camera picture (top left 0,0 · centre 0.5,0.5) comes to the centre. Send both in one request. Ignored while the head is moving or right after a zoom change |
| `focus` | — | Focus: `0` stop, `1` near, `2` far, `3` focus once automatically. Near and far stop by themselves unless sent again within 3 seconds, and switch the camera to manual focus |
| `focus_mode` | — | Focus mode: `0` manual, `1` continuous auto, `2` auto once after each move (the camera's factory setting) |
| `white_balance` | — | White balance: `0` auto, `1` indoor, `2` outdoor |
| `mask_x1` / `mask_y1` / `mask_x2` / `mask_y2` | 0–1 | Add a privacy mask: a box of the zoom camera picture covered in gray, in recordings and photos too. Send all four in one request. Up to 32 |
| `mask_remove` | — | Remove a privacy mask: its number (1–32) from [`get_param`](#rbq-ptz-get-param) `masks` |
| `track_x1` / `track_y1` / `track_x2` / `track_y2` | 0–1 | Follow: the robot keeps finding this box of the zoom camera picture and turns to keep it centred. Send all four in one request. Any other pan/tilt command (`pan`, `tilt`, `*_vel`, `aim_*`, `return_center`, `stop`, `/rbq/cmd/ptz`) stops it. `zoom` / `zoom_vel` do not: following pauses while the zoom moves and picks the box up again at the new zoom |
| `thermal_gain_mode` | — | Thermal camera gain (ThermoEye TMC384 head only): `0` high (−20 to 150 °C), `1` low (0 to 550 °C), `2` auto. Lost when the head is switched off unless saved with `thermal_store` |
| `thermal_palette` | — | Colours of the thermal picture: `0` white hot (gray), `1` ironbow (the default), `2` rainbow, `3` jet. Applies to every view, recording and the PTZ Mix. Kept on the robot |
| `thermal_range_mode` | — | Temperature range the colours span: `0` auto (the coldest to the hottest point of each frame), `1` fixed (`thermal_range_min` to `thermal_range_max`). Kept on the robot |
| `thermal_range_min` / `thermal_range_max` | °C | Fixed range, −50 to 600; min must be below max. Colder points take the first colour, hotter ones the last. Kept on the robot |
| `thermal_roi` | string | Thermal regions to measure, as a JSON list that replaces the current one (`"[]"` clears it). Each region has an `id` (1–99) and a `type`: `spot` (`x`, `y`), `line` (`x1`, `y1`, `x2`, `y2`), `rect` or `ellipse` (`x`, `y`, `w`, `h` — the box around it). Positions are 0–1 of the thermal picture, top left 0,0. Up to 16. Results come on [`/rbq/ptz/thermal/roi`](/software/sdk/ros/topics/ptz#rbq-ptz-thermal-roi). Kept until Ptz restarts |

Unlike `/rbq/cmd/ptz`, each name applies on its own — setting `pan` leaves tilt and zoom where they are. A value out of range fails that name only.

`thermal_roi` is checked as a whole: if one region is wrong, nothing changes and the reason is `bad_json`, `bad_type`, `out_of_range`,
`duplicate_id` or `too_many`. A rectangle covers `x` up to but not including `x + w` (the same for `y`); a region that reaches past the
picture is measured on the part inside it.

```json
[{"id": 1, "type": "rect", "x": 0.30, "y": 0.25, "w": 0.20, "h": 0.20},
 {"id": 2, "type": "spot", "x": 0.50, "y": 0.50}]
```

The `thermal_*` camera names work only with a ThermoEye TMC384 thermal camera on the head; with another camera they fail with `not_tmc`.
`thermal_roi` works with any PTZ thermal camera. `thermal_palette` and `thermal_range_*` colour the TMC384 picture; a ZC head colours its own
picture, so there they are kept but change nothing.

The camera keeps a mask on its spot of the picture at the zoom it was drawn at. Zooming makes the camera grow or shrink the mask to follow, but turning pan or tilt leaves it on the same spot of the screen.

### `/rbq/ptz/set_service`

| Field | Value |
|:---|:---|
| Type | `rcl_interfaces/srv/SetParameters` |
| Description | PTZ actions and camera switches. Actions act only when sent `true`; switches follow `true` and `false`. |

| Name | Description |
|:---|:---|
| `return_center` | Action: move pan and tilt back to centre and zoom to 1× |
| `stop` | Action: stop pan, tilt and zoom movement |
| `lens_reset` | Action: reset the lens and focus again from scratch. The picture may blur for a few seconds |
| `snapshot` | Action: save one full-resolution camera photo (1080p JPEG) to the robot photo folder |
| `mask_clear` | Action: remove all privacy masks |
| `track_stop` | Action: stop following |
| `digital_zoom` | Switch: digital zoom past 32×, up to 128× |
| `osd` | Switch: write `RBQ` and the date and time into the picture |
| `backlight` | Switch: backlight compensation (WDR) |
| `defog` | Switch: defog |
| `detect_motion` / `detect_face` / `detect_tamper` / `detect_defocus` | Switch: camera detection (motion, faces, a blocked camera, defocus). Detections go to [`/rbq/ptz/events`](/software/sdk/ros/topics/ptz#rbq-ptz-events) |
| `mark_faces` | Switch: the camera draws boxes around faces in the picture (while `detect_face` is on) |
| `event_photo` | Switch: save one full-resolution photo when a detection starts. Kept on the robot across restarts |
| `event_alarm` | Switch: sound an alarm when a detection starts, on the speaker chosen in the app's Sounds (PTZ camera or robot). The sound is picked in the app (default beep) and kept on the robot |
| `event_record` | Switch: record the PTZ view for 20 seconds when a detection starts (extended while detections continue, up to 2 minutes; nothing before the detection). Left alone while someone is recording. Saved as `ptz_…mp4` in the robot video folder |
| `thermal_ffc` | Action: run the thermal camera's flat-field correction now (TMC384 only). The thermal picture stops for about 1 second |
| `thermal_store` | Action: save the thermal camera's settings (gain) in the camera so they survive switching off (TMC384 only) |

### `/rbq/ptz/get_param` {#rbq-ptz-get-param}

| Field | Value |
|:---|:---|
| Type | `rcl_interfaces/srv/GetParameters` |
| Description | Current values. A value not known yet (the camera has not answered) is `NOT_SET`. |

| Name | Type | Description |
|:---|:---|:---|
| `pan` / `tilt` | double | Current angle [rad] |
| `zoom` | double | Zoom as the camera reports it |
| `focus_mode` | integer | Same numbers as `focus_mode` in `set_param` |
| `white_balance` | integer | Same numbers as `set_param`; `-1` for any other mode |
| `backlight` / `defog` / `digital_zoom` / `osd` | bool | Whether it is on |
| `detect_motion` / `detect_face` / `mark_faces` / `detect_tamper` / `detect_defocus` | bool | Whether the detection is on |
| `events` | integer | What the camera detects now (1 motion · 2 face · 4 blocked camera · 8 defocus · 16 sound · 32 fog, added up). Polled every second |
| `event_photo` | bool | Whether a photo is saved on detection |
| `event_alarm` | bool | Whether an alarm sounds on detection |
| `event_record` | bool | Whether the PTZ view is recorded on detection |
| `masks` | string | Privacy masks as JSON: `[[number, x1, y1, x2, y2, drawn zoom], …]` (the box in 0–1 of the picture at the zoom it was drawn at; 0 when that zoom is unknown) |
| `day_night` / `model` / `firmware` | string | Day/night mode, camera model and firmware |
| `tracking` | integer | Follow: `0` idle, `1` following, `2` lost (until the next start or stop) |
| `thermal_gain_mode` | integer | Same numbers as `set_param` (TMC384 only) |
| `thermal_palette` / `thermal_range_mode` | integer | Same numbers as `set_param` |
| `thermal_range_min` / `thermal_range_max` | double | Fixed range in °C |
| `thermal_roi` | string | The current region list, in the same JSON as `set_param` |
| `thermal_model` / `thermal_serial` / `thermal_fw` / `thermal_part` / `thermal_hw` | string | Thermal camera model, serial number, firmware, part number and hardware version (TMC384 only) |

Pan, tilt and zoom also come on the [`/rbq/ptz`](/software/sdk/ros/topics/ptz#rbq-ptz) topic.

While a [PTZ check](/manual/gui/maintenance#ptz-check) runs, the PTZ services still reply but the PTZ does not
move and the camera settings do not change — the check has it to itself until it ends.

## REST {#ptz-rest}

The same names work over REST on the vision PC (port 8081, the robot's user name and password), so a program without DDS can drive the PTZ too.

| Method and path | Same as | Body or query | Answer |
|:---|:---|:---|:---|
| `POST /api/ptz/param` | `/rbq/ptz/set_param` | `{"pan": 0.35, "zoom": 4}` — 1 to 64 names | `{"results": [{"name", "ok", "reason"}]}`, one per name |
| `POST /api/ptz/service` | `/rbq/ptz/set_service` | `{"snapshot": true}` | Same as above |
| `GET /api/ptz/param` | `/rbq/ptz/get_param` | `?names=pan,tilt,zoom` | `{"values": {"pan": 0.35, …}}` — `null` for a name the PTZ does not know or did not answer |
| `GET /api/ptz/thermal/roi` | [`/rbq/ptz/thermal/roi`](/software/sdk/ros/topics/ptz#rbq-ptz-thermal-roi) | — | The latest result. 503 when no regions are set or no thermal frame came in the last 2 seconds |

```bash
curl -u <user>:<password> -X POST http://<vision-pc>:8081/api/ptz/param -d '{"pan":0.35,"zoom":4}'
curl -u <user>:<password> 'http://<vision-pc>:8081/api/ptz/param?names=pan,tilt,zoom,tracking'
curl -u <user>:<password> -X POST http://<vision-pc>:8081/api/ptz/param -d '{"thermal_roi":"[{\"id\":1,\"type\":\"spot\",\"x\":0.5,\"y\":0.5}]"}'
curl -u <user>:<password> http://<vision-pc>:8081/api/ptz/thermal/roi
```

A call waits for the PTZ's answer (up to 3 s). While four calls are already waiting — the PTZ head is off or Ptz is not running — the next one gets 503 at once.

Examples that use every step above (aim, zoom, photo, detection events, follow, thermal regions): `rbq_sdk/python/example/ptz/rbq_ptz.py` and `rbq_sdk/cpp/example/src/rbq/rbq_ptz.cpp`.
