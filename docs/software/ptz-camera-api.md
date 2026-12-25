---
layout: doc
outline: deep
---

# PTZ Camera

Use the PTZ camera in a few steps: watch the picture, zoom, move the head, view the thermal camera, and use the microphone and speaker. No change to the robot is needed.

## Before you start {#before}

1. Connect your PC to the robot's Wi-Fi.
2. Open a terminal and enter the cameras' accounts once. Use the accounts provided with your robot.

```bash
CCTV_USER='the-zoom-camera-username'
CCTV_PASS='the-zoom-camera-password'
THERMAL_USER='the-thermal-camera-username'
THERMAL_PASS='the-thermal-camera-password'
```

<div class="sb sb-caution">
<div class="sb-icon"><span class="sb-caution-i" aria-hidden="true">!</span></div>
<div class="sb-content">
<p class="custom-block-title">Typing the account</p>
<p>Do not type <code>&lt;</code> or <code>&gt;</code>. Keep the single quotes around the password.</p>
</div>
</div>

Keep using the same terminal. The commands below use these four names.

## 1. Watch the zoom camera {#watch}

```bash
gst-launch-1.0 rtspsrc location="rtsp://$CCTV_USER:$CCTV_PASS@192.168.0.100:554/profile2/media.smp" latency=100 \
  ! application/x-rtp,media=video,encoding-name=H264 ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! autovideosink
```

A window opens. Close it with `Ctrl+C`.

If `gst-launch-1.0` is not found, install it first:

```bash
sudo apt install gstreamer1.0-tools gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-libav
```

Use GStreamer for this camera. `ffplay` can answer `401 Unauthorized` even with the right account.

To save one picture instead:

```bash
curl -k --anyauth -u "$CCTV_USER:$CCTV_PASS" \
  "https://192.168.0.100/stw-cgi/video.cgi?msubmenu=snapshot&action=view&Channel=0" -o zoom.jpg
```

## 2. Zoom {#zoom}

```bash
# Zoom to 8x (1 to 128)
curl -k --anyauth -u "$CCTV_USER:$CCTV_PASS" \
  "https://192.168.0.100/stw-cgi/ptzcontrol.cgi?msubmenu=absolute&action=control&Zoom=8"

# Read the current zoom
curl -k --anyauth -u "$CCTV_USER:$CCTV_PASS" \
  "https://192.168.0.100/stw-cgi/ptzcontrol.cgi?msubmenu=query&action=view&Channel=0&Query=Zoom"
```

Zoom goes from 1x to 128x. Up to 32x it is optical zoom; above 32x it is digital zoom, so the picture gets coarser.

## 3. Move the head (pan / tilt) {#pan-tilt}

This uses the robot's ROS 2 topics. Your PC needs ROS 2 on the robot's network — see [ROS 2 SDK overview](/software/sdk/ros/overview).

```bash
# Where is it now?   data: [pan, tilt, zoom]
ros2 topic echo --once /rbq/ptz

# 20 degrees left, 10 degrees down, 4x zoom
ros2 topic pub --once /rbq/cmd/ptz std_msgs/msg/Float64MultiArray "{data: [0.349, 0.175, 4.0]}"

# Back to the centre, 1x zoom
ros2 topic pub --once /rbq/cmd/ptz std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 1.0]}"
```

| Value | Unit | Range | Direction |
|---|---|---|---|
| pan | radians | `-170°` … `+170°` | `+` is left |
| tilt | radians | `-90°` … `+23°` | `+` is down |
| zoom | times | `1` … `32` | Stops at 32 here. For more, use the camera's zoom command in step 2 |

To stop at the same spot every time, the head always ends a move the same way: pan turning left, tilt moving down. Coming from the other side, it first goes about 2° past the target and comes back. Commands sent less than 0.5 s apart go straight to the target.

<div class="sb sb-caution">
<div class="sb-icon"><span class="sb-caution-i" aria-hidden="true">!</span></div>
<div class="sb-content">
<p class="custom-block-title">Send all three numbers</p>
<p>Pan, tilt and zoom apply together. To change only the pan, send the tilt and zoom you just read. A <code>0</code> in the list really moves that value to 0.</p>
</div>
</div>

## 4. Thermal camera {#thermal}

```bash
# Watch it. Close with Ctrl+C
ffplay "rtsp://$THERMAL_USER:$THERMAL_PASS@192.168.0.101:554/PR0"

# Save one picture
ffmpeg -rtsp_transport tcp -i "rtsp://$THERMAL_USER:$THERMAL_PASS@192.168.0.101:554/PR0" -frames:v 1 thermal.jpg
```

For the temperature of every pixel, use the robot's topic [`/rbq/ptz/thermal/temperature`](/software/sdk/ros/topics/ptz#rbq-ptz-thermal-temperature).

The commands above are for the ZC-CD6M09 thermal camera. A head with a ThermoEye TMC384EH sends raw temperature values (Y16) that `ffplay` cannot show — use the topic above.

## 5. Microphone {#microphone}

The microphone's sound is carried by one of the zoom camera's streams. On this page's example it is stream 10 (`profile10`); the number differs between cameras. Find yours — the stream with `AudioInputEnable=True`:

```bash
curl -k --anyauth -u "$CCTV_USER:$CCTV_PASS" \
  "https://192.168.0.100/stw-cgi/media.cgi?msubmenu=videoprofile&action=view" | grep -E "Name|AudioInputEnable"
```

The command below is for G.711 sound (`EncodingType=G711` in the microphone settings read further down). A camera set to another codec needs another decoder in the pipeline.

```bash
# Record to mic.wav. Stop with Ctrl+C
gst-launch-1.0 -e rtspsrc location="rtsp://$CCTV_USER:$CCTV_PASS@192.168.0.100:554/profile10/media.smp" latency=100 \
  ! application/x-rtp,media=audio ! rtppcmudepay ! mulawdec ! audioconvert ! audioresample ! wavenc ! filesink location=mic.wav
```

To listen live, end the pipeline with `... ! audioconvert ! audioresample ! autoaudiosink`.

```bash
# Microphone level (read the current value first)
curl -k --anyauth -u "$CCTV_USER:$CCTV_PASS" \
  "https://192.168.0.100/stw-cgi/media.cgi?msubmenu=audioinput&action=view"
curl -k --anyauth -u "$CCTV_USER:$CCTV_PASS" \
  "https://192.168.0.100/stw-cgi/media.cgi?msubmenu=audioinput&action=set&Channel=0&Gain=8"
```

<div class="sb sb-note">
<div class="sb-icon"><span class="sb-note-i" aria-hidden="true">i</span></div>
<div class="sb-content">
<p class="custom-block-title">NOTE</p>
<p>When the robot's app is connected, the robot sets the camera's microphone and speaker levels from the app's volume sliders, and sends them again when the camera reconnects. A level you set here can be replaced. For a lasting change, use the app's volume.</p>
</div>
</div>

## 6. Speaker {#speaker}

```bash
# Speaker level (read the current value first, then change it in small steps)
curl -k --anyauth -u "$CCTV_USER:$CCTV_PASS" \
  "https://192.168.0.100/stw-cgi/media.cgi?msubmenu=audiooutput&action=view"
curl -k --anyauth -u "$CCTV_USER:$CCTV_PASS" \
  "https://192.168.0.100/stw-cgi/media.cgi?msubmenu=audiooutput&action=set&Channel=0&Gain=10"
```

The camera has no SUNAPI command to send a sound to the speaker. To play a sound file, use the robot's [audio API](/software/audio#audio-play).

## More {#more}

```bash
# Continuous zoom: in / stop / out  ->  1 / 0 / -1
curl -k --anyauth -u "$CCTV_USER:$CCTV_PASS" \
  "https://192.168.0.100/stw-cgi/ptzcontrol.cgi?msubmenu=continuous&action=control&Zoom=1"
```

Presets, focus and the pan/tilt of the head itself are also on the zoom camera's SUNAPI (`ptzcontrol.cgi` with `msubmenu=preset`, `Pan` / `Tilt`); see the camera's **SUNAPI** reference for the complete command set. The camera also supports **ONVIF** Profile S / T for third-party video software.

## See also {#see-also}

- [PTZ Camera](/manual/related-products/ptz-camera) — mechanical, optical and thermal specifications
- [PTZ camera in the app](/manual/gui/ptz) — operating the camera from the app
- [PTZ Camera Topics](/software/sdk/ros/topics/ptz#vision-ptz-camera) — the robot's pan / tilt / zoom topics
- [Video](/software/media) — RTSP streams published by the robot itself
- [Audio](/software/audio) — recording, playback and live audio through this camera
