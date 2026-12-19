"""Snapshot, video recording and the black box — the app's capture buttons (/rbq/vision, /rbq/motion set_service).
The files stay on the robot: list and download them over REST (/api/snapshot/list, /api/video/list, /api/blackbox/list).

Usage:
    python3 rbq_record.py <networkInterface> snapshot
    python3 rbq_record.py <networkInterface> video <seconds>
    python3 rbq_record.py <networkInterface> blackbox

Arguments:
    networkInterface  CycloneDDS interface, e.g. lo (on the robot) or eth0 (another host)
"""

import sys
import time

from rbq_sdk_py.core.channel import ChannelFactoryInitialize
from rbq_sdk_py.param import ParamClient


def report(results):
    for r in results:
        print(f"{r.name}: {'ok' if r.ok else 'failed - ' + r.reason}")
    return all(r.ok for r in results)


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
    elif verb == "video" and args:
        vision = ParamClient("vision", timeout=8.0)  # starting and stopping the encoders takes a few seconds
        vision.Init()
        if not report(vision.SetService({"video_record": True})):
            sys.exit(2)
        time.sleep(float(args[0]))
        report(vision.SetService({"video_record": False}))
    elif verb == "blackbox":
        motion = ParamClient("motion")
        motion.Init()
        report(motion.SetService({"blackbox_save": True}))  # robot state and the cameras' last seconds
    else:
        print(__doc__)
        sys.exit(1)


if __name__ == "__main__":
    main()
