"""Software version, serial number, what is fitted, and the trip counters — /rbq/motion/get_param.
With "reset a" or "reset b" it also clears that trip counter, like the app (/rbq/motion/set_service trip_reset).

Usage:
    python3 rbq_robot_info.py <networkInterface> [reset a|b]

Arguments:
    networkInterface  CycloneDDS interface, e.g. lo (on the robot) or eth0 (another host)
"""

import sys

from rbq_sdk_py.core.channel import ChannelFactoryInitialize
from rbq_sdk_py.param import ParamClient


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    ChannelFactoryInitialize(0, sys.argv[1])
    motion = ParamClient("motion")
    motion.Init()

    if len(sys.argv) >= 4 and sys.argv[2] == "reset":
        r = motion.SetService({"trip_reset": sys.argv[3]})[0]
        print(f"trip_reset {sys.argv[3]}: {'ok' if r.ok else 'failed - ' + r.reason}")

    v = motion.GetParam([
        "system.version", "system.serial",
        "feature.arm", "feature.wheel", "feature.slam", "feature.option", "feature.simulation",
        "trip.total.distance_m", "trip.total.time_s", "trip.total.steps",
        "trip.a.distance_m", "trip.b.distance_m",
    ])
    if v["system.version"] is None:
        sys.exit("No answer — is the robot software running, and is this the robot's network?")
    print(f"version   {v['system.version']}")
    print(f"serial    {v['system.serial']}")
    print(f"arm       {v['feature.arm'] or 'none'}")
    print(f"wheel     {'yes' if v['feature.wheel'] else 'no'}")
    print(f"slam      {'yes' if v['feature.slam'] else 'no'}")
    print(f"option    {v['feature.option'] or 'none'}")
    print(f"simulator {'yes' if v['feature.simulation'] else 'no'}")
    print(f"total     {v['trip.total.distance_m']} m, {v['trip.total.time_s']} s, {v['trip.total.steps']} steps")
    print(f"trip A    {v['trip.a.distance_m']} m")
    print(f"trip B    {v['trip.b.distance_m']} m")


if __name__ == "__main__":
    main()
