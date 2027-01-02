"""Receive the robot's camera video over WebRTC and print the frame rate and size.

Talks to the robot's Streamer (port 8081) on the same network. Guide: docs/software/sdk/video.md.

Extra packages, not part of the SDK's dependencies:
    pip install aiortc          # brings PyAV (av) for H.264 decoding
    # OpenCV (cv2) comes with the SDK; without the SDK: pip install opencv-python

Run:
    RBQ_PASS=<web account password> python3 webrtc_viewer.py                 # simulator on this PC
    RBQ_PASS=... python3 webrtc_viewer.py --host <robot> --pin sha256//<key>  # a robot, over https
    RBQ_PASS=... python3 webrtc_viewer.py --spectate --show                   # watch what the operator watches
"""
import argparse
import asyncio
import base64
import hashlib
import http.client
import json
import os
import ssl
import sys
import time
import uuid

import cv2  # before aiortc: imported after PyAV (av), cv2.imshow hangs — both bundle FFmpeg
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription
from aiortc.mediastreams import MediaStreamError

PORT = 8081                                  # Streamer
VIEWS = {"front": 1, "rear": 2}              # PUT /api/vision/stream/live {"id": ...}; other ids in the guide
H264_96 = [                                  # the robot sends H.264 on payload type 96 whatever the offer says
    "a=rtpmap:96 H264/90000",
    "a=rtcp-fb:96 nack",
    "a=rtcp-fb:96 nack pli",
    "a=rtcp-fb:96 goog-remb",
    "a=fmtp:96 level-asymmetry-allowed=1;packetization-mode=1;profile-level-id=42e01f",
]


def h264_pt96(sdp):
    """Offer exactly one video codec, H.264 on payload type 96 — the one the robot sends."""
    out, in_video, done = [], False, False
    for line in sdp.splitlines():
        if line.startswith("m="):
            in_video = line.startswith("m=video")
            if in_video:
                line = " ".join(line.split()[:3] + ["96"])
        elif in_video and line.startswith(("a=rtpmap:", "a=fmtp:", "a=rtcp-fb:")):
            if not done:
                out += H264_96
                done = True
            continue
        out.append(line)
    return "\r\n".join(out) + "\r\n"


def spki_pin(der_cert):
    """sha256//<base64> of the certificate's public key — the same value curl --pinnedpubkey takes."""
    from cryptography import x509   # installed with aiortc
    from cryptography.hazmat.primitives import serialization
    spki = x509.load_der_x509_certificate(der_cert).public_key().public_bytes(
        serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo)
    return "sha256//" + base64.b64encode(hashlib.sha256(spki).digest()).decode()


def post(args, path, body):
    """POST JSON to the Streamer. Over https the robot's key is checked before the password is sent."""
    if args.host in ("127.0.0.1", "localhost"):
        conn = http.client.HTTPConnection(args.host, PORT, timeout=10)
    else:
        ctx = ssl.create_default_context()
        ctx.check_hostname = False
        ctx.verify_mode = ssl.CERT_NONE          # the robot's certificate is self-made; the key pin below checks it
        conn = http.client.HTTPSConnection(args.host, PORT, timeout=10, context=ctx)
        conn.connect()
        got = spki_pin(conn.sock.getpeercert(binary_form=True))
        if got != args.pin:
            conn.close()
            sys.exit(f"robot key is {got}" + (" — does not match --pin" if args.pin else
                     " — on a network you trust, pass it as --pin (or RBQ_PIN)"))
    auth = base64.b64encode(f"{args.user}:{args.password}".encode()).decode()
    conn.request("POST", path, json.dumps(body),
                 {"Authorization": "Basic " + auth, "Content-Type": "application/json"})
    resp = conn.getresponse()
    data = resp.read()
    conn.close()
    if resp.status != 200:
        sys.exit(f"POST {path}: HTTP {resp.status} {data[:200].decode(errors='replace')}")
    return json.loads(data)


async def run(args):
    client_id = "sdk-viewer-" + uuid.uuid4().hex[:8]   # the same id again replaces this session
    pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))   # same network only: no STUN/TURN
    pc.addTransceiver("video", direction="recvonly")
    cmd = pc.createDataChannel("command")             # view selection and queries
    got_track = asyncio.get_running_loop().create_future()
    pc.on("track", lambda track: got_track.done() or got_track.set_result(track))

    seq = 0

    def send(method, path, body=None):
        nonlocal seq
        seq += 1
        cmd.send(json.dumps({"id": str(seq), "method": method, "path": path, "body": body or {}}))

    @cmd.on("open")
    def on_open():
        if args.spectate:                              # a spectator follows the main viewer's view: ask which
            send("GET", "/api/vision/stream/live")
        else:
            send("PUT", "/api/vision/stream/live", {"id": args.view})

    @cmd.on("message")
    def on_message(msg):
        print("robot:", msg)

    answered = False
    try:
        await pc.setLocalDescription(await pc.createOffer())   # gathers every candidate: the robot takes no trickle ICE
        ans = await asyncio.to_thread(post, args, "/api/webrtc/offer", {
            "clientId": client_id, "sdp": h264_pt96(pc.localDescription.sdp), "spectate": args.spectate})
        if ans.get("status") != "ok":
            sys.exit(f"offer answered {ans.get('status')!r}" + (
                " — another viewer has the main slot; try --spectate" if ans.get("status") == "busy" else ""))
        answered = True
        print("connected, features:", ans.get("features"))
        await pc.setRemoteDescription(RTCSessionDescription(ans["sdp"], "answer"))

        track = await asyncio.wait_for(got_track, 10)
        stop = time.monotonic() + args.seconds if args.seconds else None
        n, t0 = 0, time.monotonic()
        while stop is None or time.monotonic() < stop:
            try:
                frame = await asyncio.wait_for(track.recv(), 10)
            except asyncio.TimeoutError:
                sys.exit("no video for 10 s — no camera view selected (id 0), or the robot closed the session")
            except MediaStreamError:
                sys.exit("the robot closed the session — another viewer took the main slot, or the Streamer restarted")
            n += 1
            now = time.monotonic()
            if now - t0 >= 1.0:
                print(f"{n / (now - t0):5.1f} fps  {frame.width}x{frame.height}", flush=True)
                n, t0 = 0, now
            if args.show:
                cv2.imshow("rbq video", frame.to_ndarray(format="bgr24"))
                if cv2.waitKey(1) == 27:               # Esc
                    break
    finally:
        if answered:                                   # frees the slot at once instead of when the link times out
            try:
                await asyncio.to_thread(post, args, "/api/webrtc/hangup", {"clientId": client_id})
            except BaseException as e:                 # still close our side
                print("hangup failed:", e)
        await pc.close()


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--host", default=os.environ.get("RBQ_HOST", "127.0.0.1"),
                   help="PC that runs the Streamer (env RBQ_HOST, default 127.0.0.1 = simulator on this PC)")
    p.add_argument("--user", default=os.environ.get("RBQ_USER", "rb"), help="web account (env RBQ_USER)")
    p.add_argument("--password", default=os.environ.get("RBQ_PASS"), help="web account password (env RBQ_PASS)")
    p.add_argument("--pin", default=os.environ.get("RBQ_PIN"),
                   help="robot key sha256//<base64>, required over https (env RBQ_PIN)")
    p.add_argument("--view", default="front", help="front, rear or a view id (default front)")
    p.add_argument("--spectate", action="store_true", help="join as a spectator: see the main viewer's view")
    p.add_argument("--show", action="store_true", help="show the frames in an OpenCV window")
    p.add_argument("--seconds", type=float, default=0, help="stop after this many seconds (default: Ctrl+C)")
    args = p.parse_args()
    if not args.password:
        p.error("set the password with --password or RBQ_PASS")
    args.view = VIEWS.get(args.view) or int(args.view)
    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
