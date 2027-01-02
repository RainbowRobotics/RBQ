"""Snapshot, video recording and the black box — the app's capture buttons (/rbq/vision, /rbq/motion set_service).
The files stay on the robot. With a folder, `video` also downloads what it recorded, over the robot's REST server
(port 8080: /api/video/list and /api/video/file; snapshots are under /api/snapshot, the black box under /api/blackbox).

Usage:
    python3 rbq_record.py <networkInterface> snapshot
    python3 rbq_record.py <networkInterface> video <seconds> [front|rear|zoom|thermal|both] [folder]
    python3 rbq_record.py <networkInterface> blackbox

Arguments:
    networkInterface  CycloneDDS interface, e.g. lo (on the robot) or eth0 (another host)
    zoom, thermal     the PTZ camera payload; zoom is the camera's own 1080p video. Default: both = front and rear

Downloading needs curl and:
    RBQ_PASS  the robot's web account password (RBQ_USER: the account, default rb)
    RBQ_HOST  the robot's address, default 192.168.0.10 (127.0.0.1 on the robot or with the simulator)
    RBQ_PIN   the robot's key, sha256//... — not needed for 127.0.0.1. How to read it: docs/software/web-api.md, HTTPS
"""

import json
import os
import subprocess
import sys
import time
from urllib.parse import quote

from rbq_sdk_py.core.channel import ChannelFactoryInitialize
from rbq_sdk_py.param import ParamClient

VIEWS = {"front": 1, "rear": 2, "zoom": 31, "thermal": 32, "both": True}


def report(results):
    for r in results:
        print(f"{r.name}: {'ok' if r.ok else 'failed - ' + r.reason}")
    return all(r.ok for r in results)


def curl(path, save_as=None):
    """GET from the robot. The settings go in on stdin, so the password shows up in no process list."""
    host = os.environ.get("RBQ_HOST", "192.168.0.10")
    local = host in ("127.0.0.1", "localhost")
    if not local and not os.environ.get("RBQ_PIN"):
        sys.exit("set RBQ_PIN to the robot's key (docs/software/web-api.md, HTTPS)")
    options = {"url": f"{'http' if local else 'https'}://{host}:8080{path}",
               "user": f"{os.environ.get('RBQ_USER', 'rb')}:{os.environ.get('RBQ_PASS', '')}",
               "connect-timeout": "5", "speed-limit": "1", "speed-time": "30"}   # give up after 30 s without a byte
    if not local:
        options["pinnedpubkey"] = os.environ["RBQ_PIN"]   # the certificate is self-made: this checks the robot
    if save_as:
        options.update({"output": save_as, "continue-at": "-"})   # carry on where an earlier try stopped
    config = "".join(f"{k} = {json.dumps(v, ensure_ascii=False)}\n" for k, v in options.items())
    return subprocess.run(["curl", "-fsS", *([] if local else ["-k"]), "-K", "-"], input=config.encode(), stdout=subprocess.PIPE)


def download(path, folder):
    """Wait until the robot has finished the file, then fetch it — picking up where it stopped if the link drops."""
    entry, tries = {}, 0
    while not entry or entry.get("recording"):
        if not entry and tries >= 10:   # listed: hours of video take the robot many minutes — it gives up by itself, so wait as long as it says so
            print(f"{path}: the robot did not finish the file")
            return False
        if tries:
            time.sleep(1)
        tries += 1
        listed = curl("/api/video/list")
        if listed.returncode:
            return False
        entry = next((f for f in json.loads(listed.stdout)["files"] if f["path"] == path), {})
    os.makedirs(folder, exist_ok=True)
    save_as = os.path.join(folder, os.path.basename(path))
    for _ in range(10):
        if curl("/api/video/file?path=" + quote(path), save_as).returncode == 0:
            # no length when the robot's storage is nearly full; the file still plays
            print(f"{save_as}: {entry.get('duration', 0):.1f} s, {os.path.getsize(save_as) / 1e6:.1f} MB")
            return True
        time.sleep(2)
    return False


def record(seconds, view, folder):
    vision = ParamClient("vision", timeout=8.0)  # starting and stopping the encoders takes a few seconds
    vision.Init()
    if not report(vision.SetService({"video_record": view})):
        return False
    stop_at = time.monotonic() + seconds
    while time.monotonic() < stop_at:
        time.sleep(min(1.0, max(0.0, stop_at - time.monotonic())))
        now = vision.GetParam(["recording", "recording_seconds", "recording_error"])
        if now["recording"] is False:   # the robot stopped by itself: storage or no video
            print("stopped by the robot -", now["recording_error"])
            break
        print(f"recording {now['recording_seconds']} s", end="\r", flush=True)
    else:
        print()
        report(vision.SetService({"video_record": False}))
    paths = (vision.GetParam(["recording_path"])["recording_path"] or "").split(",")
    print("on the robot:", *paths)
    return all([download(p, folder) for p in paths]) if folder else True


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)
    ChannelFactoryInitialize(0, sys.argv[1])
    verb, args = sys.argv[2], sys.argv[3:]

    if verb == "snapshot":
        vision = ParamClient("vision")
        vision.Init()
        report(vision.SetService({"snapshot": True}))
    elif verb == "video" and args and (len(args) < 2 or args[1] in VIEWS):
        view = VIEWS[args[1]] if len(args) > 1 else True
        sys.exit(0 if record(float(args[0]), view, args[2] if len(args) > 2 else None) else 2)
    elif verb == "blackbox":
        motion = ParamClient("motion")
        motion.Init()
        report(motion.SetService({"blackbox_save": True}))  # robot state and cameras, 30 s before to 30 s after
    else:
        print(__doc__)
        sys.exit(1)


if __name__ == "__main__":
    main()
