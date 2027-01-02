---
layout: doc
outline: deep
---

# Camera Video in Your Program

Your program can receive the robot's camera video on the robot's network in two ways: as ROS 2 image
topics, or as the WebRTC video stream the operator app watches. This page compares the two and shows
how to receive the WebRTC stream, with a Python example. Video over LTE or another remote link is not
covered here.

For RTSP players such as GStreamer or `ffmpeg`, see [Video](/software/media).

## Choose a route {#routes}

| | ROS 2 topics | WebRTC |
|---|---|---|
| What you get | One JPEG per camera frame, per camera | One H.264 stream of the view you select |
| Cameras | Each camera on its own topic — front `sensor_4`, rear `sensor_5`, plus depth and IR | One view at a time — front, rear, PTZ, … |
| Link | Fixed quality — no bitrate adaptation | The robot adapts the bitrate, and if needed the resolution, to your link |
| Frame rate | The camera's | Front and rear with nothing drawn on the picture, and PTZ without digital zoom: the camera's own H.264 at 30 fps to viewers on the same Wi-Fi whose link carries it. Other views and narrower links: re-encoded by the robot at 15 fps |
| Clients | ROS 2 nodes and the RBQ SDK (DDS) | Browsers and WebRTC libraries |
| Best for | A wired link, programs on the robot, image analysis — calibration and pose come with every stream | Watching over Wi-Fi |
| Reference | [Topic Reference](/software/sdk/ros/topics/vision#vision-camera-sensors) | This page |

The HumanFollowing panel shows the color selection box and measured depth in its own Vision Debug preview. To register a target, use the [Human following controls](/manual/gui/control-home).

The ROS 2 topic for the front camera is `/rbq/vision/sensor_4/rgb/compressed`. A camera publishes
only while something subscribes to it.

## Depth and color together {#depth}

WebRTC carries the picture only. A program that needs depth values reads the ROS 2 topics, on the robot PC or over a
wired link — depth frames are large and, over Wi-Fi, push the WebRTC video off its 30 fps path.

| Stream | Topic | Rate | `header.stamp` | Capture → your program |
|---|---|---|---|---|
| Depth | `/rbq/vision/sensor_4/depth/compressed` | 15 fps | Just before the robot compresses it, about 0.13 s after capture | ~180 ms |
| Color, JPEG | `/rbq/vision/sensor_4/rgb/compressed` | 15 fps | Just before the robot compresses it, about 0.07 s after capture | 90–100 ms |
| Color, camera H.264 | `/rbq/vision/sensor_4/rgb/h264` | 30 fps | Capture time | ~55 ms, decoded |

- Depth is a 16-bit PNG in millimeters. At the default 1280×720, 15 fps is the most the camera gives — at `FPS` = `30` it
  delivered 16–18 frames a second, 0.7–0.8 s late. With `DepthMode` = `high_rate` it gives 640×400 at 30 fps, and
  `rgb/h264` stays at 30 fps alongside it ([camera settings](/software/sdk/ros/services/camera)) — the robot's own
  obstacle detection reads the same stream, so test it before you rely on it.
- `rgb/h264` is one H.264 access unit per message. Decode every message in order; decoding starts at the next key
  frame, up to 4 s after you subscribe. Front and rear cameras only (`sensor_4`, `sensor_5`).
- To pair depth with color, take the color frame nearest in time. The stamps mark different moments — just before
  compression for depth and JPEG, capture for `rgb/h264` — so a depth frame's `rgb/h264` partner is about 0.13 s before its
  stamp. The last column was measured on the robot PC and over 5 GHz Wi-Fi alike (Python, decoding included).
- Subscribe to depth only while you need it: the robot compresses every depth frame to PNG for its subscribers, which
  roughly doubles the camera software's load. `rgb/h264` adds little — the camera has already encoded it.
- Over Wi-Fi, one of the two adapters we tried lost the large DDS packets and `rgb/h264` stopped after a few seconds;
  the other received 28–31 fps. If yours stops, try another adapter or a wired link.
- Example: `rbq_sdk/python/example/front_camera/depth_color.py` receives both and prints each rate and how far apart
  the pairs are.

## Receive video over WebRTC {#webrtc}

The robot's Streamer serves WebRTC on port `8081` of the PC that runs it — `192.168.0.10` on the
robot, `127.0.0.1` in the simulator on your PC. Your program sends two HTTP requests (offer and hang
up); the video then flows directly from the robot to your program over UDP.

### Sign in {#webrtc-auth}

Every request uses HTTP Basic authentication with the robot's web account — see
[Web UI](/software/web-api#web-ui) for the account. Over Wi-Fi, use `https://` and pin the
robot's key as described in [HTTPS and the robot's certificate](/software/web-api#https). The
simulator on your PC answers on `http://127.0.0.1:8081`.

### Send the offer {#webrtc-offer}

`POST /api/webrtc/offer` with a JSON body. The robot does not take trickled ICE candidates: gather all
of yours first, then send the offer with them in it.

| Field | Type | Meaning |
|---|---|---|
| `clientId` | string | Required. Your own id. A new offer with the same id replaces your earlier session. |
| `offerId` | string | An id for this offer. Pick a new one for every offer, and send it with the [hangup](#webrtc-hangup). |
| `sdp` | string | Your SDP offer, with every candidate. |
| `spectate` | bool | `true` joins as a spectator — see [Viewers](#webrtc-viewers). Default `false`. |
| `takeover` | bool | `true` takes the main viewer slot from whoever holds it — only from the address that holds control of the robot. While someone holds control, the robot answers `busy` to any other address. The operator app sends it only while it holds control — leave it out. |
| `token` | string | Only when the robot has a WebRTC token set (`[AUTH] webrtc_token` in its `WebRTC.ini`). There is none by default. |

Build the offer with:

- one video section, `recvonly`;
- H.264 on payload type 96, and no other video codec. The robot sends H.264 on payload type 96
  whatever the offer lists, so a library that puts another codec on 96 (desktop Chrome puts VP8
  there) shows nothing. Rewrite the video section of the offer before you send it:

  ```
  m=video <port> UDP/TLS/RTP/SAVPF 96
  a=rtpmap:96 H264/90000
  a=rtcp-fb:96 nack
  a=rtcp-fb:96 nack pli
  a=rtcp-fb:96 goog-remb
  a=fmtp:96 level-asymmetry-allowed=1;packetization-mode=1;profile-level-id=42e01f
  ```

- a data channel labelled `command`, to choose the camera view.

The robot answers `200` with JSON:

| Field | Meaning |
|---|---|
| `status` | `ok` — `sdp` holds the answer. `busy` — the slot you asked for is taken, see [Viewers](#webrtc-viewers). `stub` — the robot could not answer, `sdp` is empty. |
| `sdp` | The robot's answer, with all of its candidates. |
| `features` | What this robot does on the session: `command-dc` and `spectate`, plus `transport-cc` when the robot reads transport-cc feedback from you — when your offer's video section has `a=rtcp-fb:96 transport-cc` and the `transport-wide-cc-extensions-01` header extension. Without it the robot adapts to your REMB. Missing on `busy`. |
| `timestamp` | Time of the answer, ISO 8601. |

```json
{"status": "ok", "sdp": "v=0\r\n…", "features": ["command-dc", "spectate"], "timestamp": "2026-11-30T02:44:14Z"}
```

### Choose the camera view {#webrtc-view}

Send each request on the `command` data channel as one JSON message. The robot answers on the same
channel with the same `id`.

```json
{"id": "1", "method": "PUT", "path": "/api/vision/stream/live", "body": {"id": 1}}
{"id": "1", "status": 200, "body": {"status": "ok", "request_id": 32, "timestamp": "2026-11-30T02:44:14Z"}}
```

`GET /api/vision/stream/live` answers the view the robot sends now in `body.id`.

| View id | View |
|:---:|---|
| `0` | None — the camera is off and no video is sent |
| `1` | Front camera |
| `2` | Rear camera |
| `22` | Hand camera — robots with the arm |
| `31` | PTZ camera — PTZ payload |
| `32` | Thermal camera — PTZ payload |

The robot has one view for every viewer: the last request wins, and the RTSP `live` path shows the
same view. The view stays when you hang up.

### Viewers {#webrtc-viewers}

The robot takes one main viewer and up to 4 spectators (`MAX_SPECTATORS` under `[WebRTC]` in
`Streamer.ini`, `0` = no limit). Receiving video does not need control of the robot.

- **Main viewer** — an offer without `spectate`. It gets the slot when no one has it, and `busy`
  otherwise. The operator app takes the slot back while it holds control of the robot, and your
  session then closes — reconnect as a spectator.
- **Spectator** — an offer with `"spectate": true`. It sees the main viewer's view and cannot change
  it: `PUT /api/vision/stream/live` answers `"ignored": "spectator"`, and other commands that change
  something answer `403` with `"error": "spectator"`. `GET` requests work.

### Hang up {#webrtc-hangup}

`POST /api/webrtc/hangup` with `{"clientId": "<your id>"}` ends your session at once and frees your
slot. Without it, the robot frees the slot only when the connection times out.

If you reconnect right away, also send the `offerId` of the session you are closing. The robot ignores
a hangup that arrives late and names an earlier offer. Without `offerId`, a hangup ends whatever
session your `clientId` has now, which can be the new one.

### Keep-alive {#webrtc-liveness}

Not required. If your program sends the text `{"t":"alive"}` on the `command` channel once, the robot
from then on closes the session after 30 seconds without any message from you, so a frozen viewer does
not hold the slot.

### Limits {#webrtc-limits}

- **Same network only.** The robot answers with its own addresses and uses no STUN or TURN server, so
  your PC must reach the robot over UDP directly. Remote sessions over LTE use another path, not covered
  here.
- **One view** for every viewer, and one main viewer plus the spectators — see [Viewers](#webrtc-viewers).

## Python example {#python-example}

**Source**: `rbq_sdk/python/example/video/webrtc_viewer.py`

A receive-only viewer built on [aiortc](https://github.com/aiortc/aiortc). It connects to the
Streamer, selects the front camera, and prints the frame rate and size once a second; `--show` also
shows the frames in a window.

### Install

aiortc is not a dependency of the SDK. Install it next to the SDK — it brings PyAV for H.264
decoding. OpenCV, used by `--show`, comes with the SDK.

```bash
pip install aiortc
```

### Run

In the simulator on your PC:

```bash
bash scripts/sim.bash --vision                       # one terminal
cd rbq_sdk/python/example/video
RBQ_PASS=<password> python3 webrtc_viewer.py         # another terminal
```

On a robot, over Wi-Fi. The first run prints the robot's key; on a network you trust, pass it as
`--pin`:

```bash
RBQ_PASS=<password> python3 webrtc_viewer.py --host 192.168.0.10
RBQ_PASS=<password> python3 webrtc_viewer.py --host 192.168.0.10 --pin sha256//<key> --show
```

| Argument | Meaning | Default |
|---|---|---|
| `--host` | PC that runs the Streamer (env `RBQ_HOST`) | `127.0.0.1` |
| `--user` | Web account (env `RBQ_USER`) | `rb` |
| `--password` | Web account password (env `RBQ_PASS`) | — |
| `--pin` | Robot key `sha256//<base64>`, required except on `127.0.0.1` (env `RBQ_PIN`) | — |
| `--view` | `front`, `rear` or a view id | `front` |
| `--spectate` | Join as a spectator and watch the main viewer's view | off |
| `--show` | Show the frames in an OpenCV window (`Esc` closes it) | off |
| `--seconds` | Stop after this many seconds | until `Ctrl+C` |

`--pin` takes the value `curl --pinnedpubkey` takes: `sha256//$PIN`, with `PIN` read as in
[HTTPS and the robot's certificate](/software/web-api#https).

### Example output

Against the simulator (`sim.bash --vision`):

```
connected, features: ['command-dc', 'spectate']
robot: {"body":{"request_id":32,"status":"ok","timestamp":"2026-11-30T02:44:14Z"},"id":"1","status":200}
 14.4 fps  1280x720
 14.9 fps  1280x720
 15.0 fps  1280x720
```

The simulator has no camera H.264, so every view arrives re-encoded at 15 fps.

## Troubleshooting {#troubleshooting}

| Symptom | Cause and fix |
|---|---|
| `401` | Wrong account or password — see [Web UI](/software/web-api#web-ui). |
| `403` `invalid webrtc token` | The robot has a WebRTC token set. Send it as `token`. |
| `400` `missing field clientId` | Add `clientId` to the offer. |
| `status` `busy` | Another main viewer is connected — the operator app, for example. Send `"spectate": true`. |
| Connected, but no frames | No view is selected (`GET /api/vision/stream/live` answers `0`): as the main viewer, choose one with `PUT`. A spectator cannot — the main viewer chooses. If a view is selected, check that the offer has H.264 on payload type 96. |
| The session closes by itself | The operator app took the main slot back, or the Streamer restarted. Reconnect, as a spectator if the app is watching. |
| A browser page blocks the request (CORS) | The robot answers requests from another site only when the page's host is the robot's own address. A page served from elsewhere sends the offer and hang-up through its own server; the video still flows directly between the browser and the robot. |
