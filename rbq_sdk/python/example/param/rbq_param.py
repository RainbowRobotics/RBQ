"""Read, set and run any of the robot's named settings and actions — the same names as the ROS 2 services
/rbq/<group>/{get_param,set_param,set_service}. The name lists are in the docs (SDK › ROS 2 › Services).

Usage:
    python3 rbq_param.py <networkInterface> <group> get <name>...
    python3 rbq_param.py <networkInterface> <group> set <name>=<value>...
    python3 rbq_param.py <networkInterface> <group> service <name>=<value>...

Arguments:
    networkInterface  CycloneDDS interface, e.g. lo (on the robot) or eth0 (another host)
    group             motion, vision, camera, ptz or audio
    value             true / false, an integer, a number with a dot, or text ("" = empty text)

Examples:
    python3 rbq_param.py eth0 motion get system.version trip.total.distance_m feature.arm
    python3 rbq_param.py eth0 audio set speaker_volume=60 output=robot
    python3 rbq_param.py eth0 vision service snapshot=true
"""

import sys

from rbq_sdk_py.core.channel import ChannelFactoryInitialize
from rbq_sdk_py.param import ParamClient


def parse_value(s: str):
    """true/false -> bool, 12 -> int, 0.5 -> float, anything else -> text"""
    if s in ("true", "false"):
        return s == "true"
    if s == '""':
        return ""
    for kind in (int, float):
        try:
            return kind(s)
        except ValueError:
            pass
    return s


def main():
    if len(sys.argv) < 5 or sys.argv[3] not in ("get", "set", "service"):
        print(__doc__)
        sys.exit(1)
    iface, group, verb, args = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4:]
    ChannelFactoryInitialize(0, iface)
    client = ParamClient(group)
    client.Init()

    if verb == "get":
        for name, value in client.GetParam(args).items():
            print(f"{name} = {'(not set)' if value is None else repr(value)}")
        return
    params = {}
    for arg in args:
        name, eq, value = arg.partition("=")
        if not eq:
            sys.exit(f"expected <name>=<value>: {arg}")
        params[name] = parse_value(value)
    results = client.SetParam(params) if verb == "set" else client.SetService(params)
    for r in results:
        print(f"{r.name}: {'ok' if r.ok else 'failed - ' + r.reason}")
    sys.exit(0 if all(r.ok for r in results) else 2)


if __name__ == "__main__":
    main()
