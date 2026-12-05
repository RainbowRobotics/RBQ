"""Receive a camera's depth and colour together and pair them by capture time.

Prints, every two seconds, the frames per second of each stream, how far apart a depth frame and the
nearest colour frame are (p50/p95, ms), the depth image size, the median of the valid depth pixels (mm) with their share, and each stream's
age on arrival (now − header.stamp, p50 ms — meaningful only on a clock synced to the robot's, e.g. on the robot PC).

    python3 depth_color.py                    # loopback (on the robot PC or the simulator), front camera
    python3 depth_color.py eth0 --h264        # colour from the camera's own H.264 (30 fps) instead of JPEG
    python3 depth_color.py eth0 --sensor 5 --show --seconds 30

Depth is `rt/rbq/vision/sensor_N/depth/compressed` (16-bit PNG, millimetres) — 1280x720 at 15 fps, or 640x400 at 30 fps after
`SENSOR_N.DepthMode = high_rate` (/rbq/camera/set_param, see the camera service docs). Colour is `…/rgb/compressed` (JPEG, the
camera's colour rate) or, with --h264, `…/rgb/h264` (needs PyAV: `pip install av`; decoding starts at the next key frame,
up to 4 s). Camera topics flow only while subscribed. Depth over Wi-Fi is heavy — run this on the robot PC or a wired link.
"""
import argparse
import bisect
import threading
import time

import cv2
import numpy as np

from rbq_sdk_py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from rbq_sdk_py.idl.sensor_msgs.msg.dds_ import CompressedImage_


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("interface", nargs="?", default="lo", help="NIC that reaches the robot (default lo)")
    ap.add_argument("--sensor", type=int, default=4, help="4 front, 5 rear")
    ap.add_argument("--h264", action="store_true", help="colour from the camera's H.264 topic")
    ap.add_argument("--seconds", type=float, default=10)
    ap.add_argument("--show", action="store_true", help="show colour and depth side by side")
    ap.add_argument("--depth-lag", type=float, default=None,
                    help="seconds a depth stamp trails its capture (default 0.13 with --h264, else 0): depth and JPEG are "
                         "stamped just before compression, H.264 at capture")
    a = ap.parse_args()
    lag = a.depth_lag if a.depth_lag is not None else (0.13 if a.h264 else 0.0)
    ChannelFactoryInitialize(0, a.interface)

    base = f"rt/rbq/vision/sensor_{a.sensor}"
    lock = threading.Lock()
    depth, color = [], []          # (stamp, image) received since the last report
    last = {"depth": None, "color": None}
    decoder = None
    if a.h264:
        import av                  # pip install av
        decoder = av.CodecContext.create("h264", "r")

    def on_depth(msg: CompressedImage_):
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_UNCHANGED)
        if img is not None:
            with lock:
                depth.append((stamp(msg) - lag, img, time.time() - stamp(msg)))

    def on_color(msg: CompressedImage_):
        if decoder is None:
            img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
            imgs = [] if img is None else [img]
        else:              # every access unit goes to the decoder in order — P frames need the ones before
            try:
                imgs = [f.to_ndarray(format="bgr24") for p in decoder.parse(bytes(msg.data)) for f in decoder.decode(p)]
            except Exception:
                imgs = []  # before the first key frame
        age = time.time() - stamp(msg)
        with lock:
            color.extend((stamp(msg), img, age) for img in imgs)

    subs = [ChannelSubscriber(f"{base}/depth/compressed", CompressedImage_),
            ChannelSubscriber(f"{base}/rgb/h264" if a.h264 else f"{base}/rgb/compressed", CompressedImage_)]
    subs[0].Init(handler=on_depth, queueLen=4)
    subs[1].Init(handler=on_color, queueLen=8)   # H.264 must not drop access units
    print(f"Subscribed to {base} depth + {'H.264' if a.h264 else 'JPEG'} colour for {a.seconds:g} s")

    end = time.monotonic() + a.seconds
    t0 = time.monotonic()
    while time.monotonic() < end:
        time.sleep(0.02)
        if a.show and last["depth"] is not None and last["color"] is not None:
            d = cv2.applyColorMap(cv2.convertScaleAbs(last["depth"], alpha=255 / 5000), cv2.COLORMAP_JET)
            c = last["color"]
            cv2.imshow("colour | depth", np.hstack([c, cv2.resize(d, (d.shape[1] * c.shape[0] // d.shape[0], c.shape[0]))]))
            if cv2.waitKey(1) == 27:
                break
        if time.monotonic() - t0 < 2:
            continue
        span, t0 = time.monotonic() - t0, time.monotonic()
        with lock:
            ds, cs = depth[:], color[:]
            depth.clear()
            color.clear()
        if ds:
            last["depth"] = ds[-1][1]
        if cs:
            last["color"] = cs[-1][1]
        cst = [s for s, _, _ in cs]
        gaps = []
        for s, _, _ in ds:         # nearest colour frame to each depth frame, by capture time
            i = bisect.bisect_left(cst, s)
            near = [abs(cst[j] - s) for j in (i - 1, i) if 0 <= j < len(cst)]
            if near:
                gaps.append(min(near) * 1000)
        p = (f"pair p50 {np.percentile(gaps, 50):5.1f} p95 {np.percentile(gaps, 95):5.1f} ms" if gaps else "no pairs")
        valid = ""
        if last["depth"] is not None:
            v = last["depth"][last["depth"] > 0]
            if v.size:
                h, w = last["depth"].shape[:2]
                valid = f"  depth {w}x{h} median {int(np.median(v))} mm ({100 * v.size / last['depth'].size:.0f} % valid)"
        ages = "".join(f"  {n} age {np.percentile([a for *_, a in xs], 50) * 1000:.0f} ms" for n, xs in (("depth", ds), ("colour", cs)) if xs)
        print(f"depth {len(ds) / span:5.1f} fps  colour {len(cs) / span:5.1f} fps  {p}{valid}{ages}")

    for s in subs:
        s.Close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
