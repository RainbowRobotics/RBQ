"""PTZ camera tour — the named settings and actions of /rbq/ptz/{set_param,set_service,get_param}, the
detection topic /rbq/ptz/events and the thermal regions /rbq/ptz/thermal/roi (docs: SDK › ROS 2 › Services › PTZ and Topics › PTZ).

Only the PTZ head and its zoom camera move. The robot's legs do not.

Usage:
    python3 rbq_ptz.py <networkInterface> [--follow]

    networkInterface  CycloneDDS interface, e.g. lo (on the robot) or eth0 (another host)
    --follow          also follow the box in the middle of the picture for 15 s

What it does:
  1. reads the head and camera state (get_param)
  2. turns the head back to the centre, then aims at pan 20 deg, tilt 5 deg and zooms to 4x
  3. saves one full-resolution photo to the robot photo folder (snapshot)
  4. switches motion detection on, prints each detection from /rbq/ptz/events for 20 s, switches it back off
  5. thermal regions: sets a box and a spot on the thermal picture (thermal_roi), prints three results from
     /rbq/ptz/thermal/roi, then clears them
  6. with --follow: follows the box in the middle of the picture for 15 s, printing the follow state, then stops
  7. back to the centre

The same names work over REST on the vision PC (port 8081, https:// — the robot's own certificate, so -k or pin it as in
the web API docs), for example:
    curl -u <user>:<password> -k -X POST https://<vision-pc>:8081/api/ptz/param -d '{"pan":0.35,"zoom":4}'
    curl -u <user>:<password> -k -X POST https://<vision-pc>:8081/api/ptz/service -d '{"snapshot":true}'
    curl -u <user>:<password> -k 'https://<vision-pc>:8081/api/ptz/param?names=pan,tilt,zoom,tracking'
    curl -u <user>:<password> -k https://<vision-pc>:8081/api/ptz/thermal/roi
"""

import json
import math
import sys
import time

from rbq_sdk_py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from rbq_sdk_py.idl.std_msgs.msg.dds_ import String_
from rbq_sdk_py.param import ParamClient

TRACKING = {0: "idle", 1: "following", 2: "lost"}
# Positions are 0-1 of the thermal picture (top left 0,0); a rect or ellipse is the box around it
REGIONS = [{"id": 1, "type": "rect", "x": 0.3, "y": 0.3, "w": 0.4, "h": 0.4},
           {"id": 2, "type": "spot", "x": 0.5, "y": 0.5}]


def check(results):
    """Print any name the robot refused — one failing name does not stop the others."""
    for r in results:
        if not r.ok:
            print(f"  {r.name}: refused ({r.reason})")


def state(ptz: ParamClient) -> str:
    v = ptz.GetParam(["pan", "tilt", "zoom", "tracking"])
    if v.get("pan") is None:
        return "(no answer — is the PTZ head on and Ptz running?)"
    return (f"pan {math.degrees(v['pan']):+.1f} deg, tilt {math.degrees(v['tilt']):+.1f} deg, "
            f"zoom {v['zoom']:.1f}x, follow {TRACKING.get(v['tracking'], v['tracking'])}")


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    follow = "--follow" in sys.argv[2:]
    ChannelFactoryInitialize(0, sys.argv[1])
    ptz = ParamClient("ptz")
    ptz.Init()

    print("1. state:", state(ptz))

    print("2. centre, then aim and zoom")
    check(ptz.SetService({"return_center": True}))
    time.sleep(3)
    check(ptz.SetParam({"pan": math.radians(20), "tilt": math.radians(5), "zoom": 4.0}))
    time.sleep(4)
    print("   ", state(ptz))

    print("3. photo (robot photo folder)")
    check(ptz.SetService({"snapshot": True}))

    print("4. motion detection for 20 s — move something in front of the camera")
    seen = []
    sub = ChannelSubscriber("rt/rbq/ptz/events", String_)
    sub.Init(handler=lambda msg: seen.append(msg.data) or print("   detected:", msg.data), queueLen=8)
    check(ptz.SetService({"detect_motion": True}))
    time.sleep(20)
    check(ptz.SetService({"detect_motion": False}))
    print(f"   {len(seen)} detection(s)")

    print("5. thermal regions (needs a PTZ thermal camera)")
    results = []
    roi_sub = ChannelSubscriber("rt/rbq/ptz/thermal/roi", String_)
    roi_sub.Init(handler=lambda msg: results.append(json.loads(msg.data)), queueLen=8)
    check(ptz.SetParam({"thermal_roi": json.dumps(REGIONS)}))   # a JSON string; replaces the whole list
    for _ in range(30):                                          # one result per thermal frame
        if len(results) >= 3:
            break
        time.sleep(0.1)
    for r in results[:3]:
        print("   ", ", ".join(f"#{x['id']} {x['type']} min {x['min']} avg {x['avg']} max {x['max']} C" for x in r["rois"]))
    if not results:
        print("    no result — is the thermal camera on?")
    check(ptz.SetParam({"thermal_roi": "[]"}))

    if follow:
        print("6. follow the middle of the picture for 15 s")
        check(ptz.SetParam({"track_x1": 0.4, "track_y1": 0.35, "track_x2": 0.6, "track_y2": 0.65}))
        for _ in range(15):
            time.sleep(1)
            print("   ", state(ptz))
        check(ptz.SetService({"track_stop": True}))

    print("7. back to the centre")
    check(ptz.SetService({"return_center": True}))


if __name__ == "__main__":
    main()
