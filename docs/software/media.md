---
layout: doc
outline: deep
---

# Video

📥 Quick and easy access to the robot's video stream data.

Receive the available RTSP video streams using the following commands in your terminal.

## Robot Streams (RTSP) {#robot-streams}

### Current view

Mirrors the camera the operator app is showing. While the app shows no camera — the 3D view, for
example — this path carries no video, and a client opening it gets an error after about 10 seconds.
If the app closes or loses its link while showing a camera, this path keeps sending that camera until
the app reconnects. After a Streamer restart it has no video until the app shows a camera. Because it
follows every camera switch the operator makes, use `front` / `rear` below for a feed that must stay
on one camera.

```bash
gst-launch-1.0 rtspsrc location='rtsp://192.168.0.10:8554/live' latency=100 ! application/x-rtp, media=video, encoding-name=H264 ! rtph264depay ! h264parse ! avdec_h264 ! xvimagesink
```

::: tip 📝 NOTE
The `front` and `rear` paths are off by default. To turn them on, set `RTSP_FRONT` / `RTSP_REAR` to
`true` in `Streamer.ini` and restart the Streamer.

- The file is `/home/rbq/.config/RBQ/Streamer.ini` on the PC that runs the Streamer (`192.168.0.10`).
  The Streamer creates it on its first run.
:::

### Front camera

```bash
gst-launch-1.0 rtspsrc location='rtsp://192.168.0.10:8554/front' latency=100 ! application/x-rtp, media=video, encoding-name=H264 ! rtph264depay ! h264parse ! avdec_h264 ! xvimagesink
```

### Rear camera

```bash
gst-launch-1.0 rtspsrc location='rtsp://192.168.0.10:8554/rear' latency=100 ! application/x-rtp, media=video, encoding-name=H264 ! rtph264depay ! h264parse ! avdec_h264 ! xvimagesink
```

### Thermal camera

```bash
gst-launch-1.0 rtspsrc location='rtsp://192.168.0.10:8554/thermal' latency=100 ! application/x-rtp, media=video, encoding-name=H264 ! rtph264depay ! h264parse ! avdec_h264 ! xvimagesink
```

::: tip 📝 NOTE
The **PTZ payload** must be loaded on the robot to access the thermal video stream, and
`RTSP_THERMAL` must be set to `true` in `Streamer.ini` — edit it and restart the Streamer as in the
note above.
:::

### PTZ camera {#ptz-camera-stream}

The PTZ camera's zoom view, through the robot.

```bash
gst-launch-1.0 rtspsrc location='rtsp://192.168.0.10:8554/cctv' latency=100 ! application/x-rtp, media=video, encoding-name=H264 ! rtph264depay ! h264parse ! avdec_h264 ! xvimagesink
```

::: tip 📝 NOTE
The **PTZ payload** must be loaded on the robot, and `RTSP_CCTV` must be set to `true` in
`Streamer.ini` — edit it and restart the Streamer as in the note above.
:::

To receive the camera's own stream or move the camera, see [PTZ Camera](/software/ptz-camera-api).

### Still image

To save one frame from any of the streams above, read a single frame with `ffmpeg`.

```bash
ffmpeg -rtsp_transport tcp -i rtsp://192.168.0.10:8554/thermal -frames:v 1 thermal.jpg
```

## Record on the robot {#record}

The robot records its cameras to MP4 files in its own storage. Start and stop are requests to port `8081`; the
finished files are listed and downloaded from port `8080`. Both use the robot's web account as HTTP Basic
authentication — see [Web UI](/software/web-api#web-ui) — and `https://` as in
[HTTPS and the robot's certificate](/software/web-api#https). The app's
[Recordings](/manual/gui/media#recordings-video) are the same files.

From a program, the SDK does the same without HTTP up to the download:
[`video_record`](/software/sdk/ros/services/vision#record). The `rbq_record` example, in
[C++](/software/sdk/cpp/param-client#examples) and [Python](/software/sdk/python/param-client#examples), does all of the
steps below in one command.

1. Start. `view` picks the camera; without it the robot records the front and rear cameras into two files.

   ```bash
   curl -k -u rb:rainbow2026 -X PUT https://192.168.0.10:8081/api/video/record \
        -H 'Content-Type: application/json' -d '{"state":"start","view":31}'
   # {"paths":["20261223/ptz_20261223_170000.mp4"],"since":1798012800000,"status":"ok", ...}
   ```

   | `view` | Records | Picture |
   |---|---|---|
   | `1` · `2` | Front · rear camera | 5 frames per second |
   | `31` | PTZ zoom camera | The camera's own 1080p video, not compressed again |
   | `32` | PTZ thermal camera, in the colours shown in the app | Up to 15 frames per second |
   | `33` | Zoom and thermal in one picture | Up to 15 frames per second |

2. Check on it. `recording` turns `false` when the robot stopped by itself, and `error` says why.

   ```bash
   curl -k -u rb:rainbow2026 https://192.168.0.10:8081/api/video/record
   # {"error":"","paths":["20261223/ptz_20261223_170000.mp4"],"recording":true,"seconds":12,"view":31, ...}
   ```

3. Stop.

   ```bash
   curl -k -u rb:rainbow2026 -X PUT https://192.168.0.10:8081/api/video/record \
        -H 'Content-Type: application/json' -d '{"state":"stop"}'
   ```

4. Find the file in the list. After a stop the robot takes a moment to finish the file; `duration` (seconds) appears
   when it is done. A file still being written or finished has `"recording": true` instead. With neither, the robot had too little storage
   to finish the file; it still plays. The newest file comes first; with several recordings,
   look for the `paths` value you got in step 1.

   ```bash
   curl -k -u rb:rainbow2026 https://192.168.0.10:8080/api/video/list
   # {"files":[{"duration":62.4,"mtime":1798012863000,"path":"20261223/ptz_20261223_170000.mp4","size":48211034}],"status":"ok"}
   ```

5. Download it. `-C -` continues a download that broke off: run the same command again. Players that read over HTTP can
   also start and skip around without the whole file, because the robot answers `Range` requests.

   ```bash
   curl -k -u rb:rainbow2026 -C - -o clip.mp4 \
        'https://192.168.0.10:8080/api/video/file?path=20261223/ptz_20261223_170000.mp4'
   ```

6. Delete what you have saved. The reply counts the files deleted and skipped; a file that changed in the last 10 seconds
   or is still being finished is skipped. Leave out the file being recorded (`recording` and `paths` in step 2): if its camera
   drops out for more than 10 seconds, the robot can delete the file while it is still recording.

   ```bash
   curl -k -u rb:rainbow2026 -X POST https://192.168.0.10:8080/api/video/delete \
        -H 'Content-Type: application/json' -d '{"paths":["20261223/ptz_20261223_170000.mp4"]}'
   ```

**Limits**

- There is one recording at a time, shared with the app. Starting another view closes the running file and begins a new one.
- There is no time limit. Everything up to the stop goes into one file.
- One minute takes about 17 MB for the zoom camera and 4 MB for the thermal camera, measured on a robot sitting still. A moving
  picture takes more.
- Starting needs 6 GB of free storage on the robot (`not enough robot storage`), and a recording stops when less than 5 GB is left.
- Recordings are never deleted automatically. Below 100 GB of free storage the robot deletes its oldest black box videos first. Delete the recordings you have saved.
- Without the PTZ payload, `31`–`33` fail with `PTZ camera is not connected`.
- If the robot loses power while recording, the file still plays up to about the last second.
