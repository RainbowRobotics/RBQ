"""Obstacle avoidance settings — the app's obstacle panel (/rbq/vision set_param·set_service) — and the switch
itself (/rbq/motion set_service obstacle_avoid, after auto_start). The robot does not report the settings back.

Usage:
    python3 rbq_obstacle.py <networkInterface> <margin m> <range m> <stop|avoid> <mapping on|off> [on|off]

Arguments:
    networkInterface  CycloneDDS interface, e.g. lo (on the robot) or eth0 (another host)
    margin            distance kept from obstacles, 0.2-0.5 m
    range             how far to the side the path may go round an obstacle, 0.5-1.0 m
    stop|avoid        stop in front of an obstacle, or walk round it
    mapping on|off    keep a map of obstacles seen behind the cameras' view
    on|off            also turn obstacle avoidance on or off (needs control started)

Example:
    python3 rbq_obstacle.py eth0 0.3 0.8 avoid on on
"""

import sys

from rbq_sdk_py.core.channel import ChannelFactoryInitialize
from rbq_sdk_py.param import ParamClient


def report(results):
    for r in results:
        print(f"{r.name}: {'ok' if r.ok else 'failed - ' + r.reason}")


def main():
    if len(sys.argv) < 6:
        print(__doc__)
        sys.exit(1)
    ChannelFactoryInitialize(0, sys.argv[1])
    vision = ParamClient("vision")
    vision.Init()
    report(vision.SetParam({"obstacle.margin": float(sys.argv[2]), "obstacle.range": float(sys.argv[3])}))
    report(vision.SetService({"obstacle.stop_mode": sys.argv[4] == "stop", "obstacle.mapping": sys.argv[5] == "on"}))
    if len(sys.argv) > 6:
        motion = ParamClient("motion")
        motion.Init()
        report(motion.SetService({"obstacle_avoid": sys.argv[6] == "on"}))


if __name__ == "__main__":
    main()
