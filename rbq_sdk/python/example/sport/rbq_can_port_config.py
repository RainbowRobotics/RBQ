"""External CAN port (can2) on/off and mode — the same as the app's Settings › External CAN port, through the
ext_can.* names of /rbq/motion/set_param and get_param. CAN FD robots only. Frames: rbq_can_port.py.
Refused ("not owner") while a device holds control in the operator app; "the arm is attached on can2" with an arm.

Usage:
    python3 rbq_can_port_config.py <networkInterface>                               show the port
    python3 rbq_can_port_config.py <networkInterface> off                           give can2 back to the arm
    python3 rbq_can_port_config.py <networkInterface> classic <bitrate>             open as classic CAN
    python3 rbq_can_port_config.py <networkInterface> fd <bitrate> <data bitrate>   open as CAN FD

Arguments:
    networkInterface  CycloneDDS interface, e.g. lo (on the robot) or eth0 (another host)
    bitrate           125000, 250000, 500000 or 1000000
    data bitrate      1000000, 2000000, 4000000 or 5000000 (not below bitrate)

Example:
    python3 rbq_can_port_config.py eth0 classic 500000
"""

import sys

from rbq_sdk_py.core.channel import ChannelFactoryInitialize
from rbq_sdk_py.param import ParamClient

NAMES = ["ext_can.enabled", "ext_can.active", "ext_can.fd", "ext_can.bitrate", "ext_can.dbitrate", "ext_can.reject"]


def show(motion):
    v = motion.GetParam(NAMES)
    if v["ext_can.enabled"] is None:
        print("no answer - check the interface, and that the robot is a CAN FD robot with this software")
        return
    line = f"port {'on' if v['ext_can.enabled'] else 'off (arm and in-house devices)'}, frames {'flowing' if v['ext_can.active'] else 'stopped'}"
    if v["ext_can.enabled"]:
        line += f", {'CAN FD' if v['ext_can.fd'] else 'classic CAN'} {v['ext_can.bitrate']} bps"
        if v["ext_can.fd"]:
            line += f" / data {v['ext_can.dbitrate']} bps"
    print(line + f", last change result {v['ext_can.reject']} (0 ok, 1 invalid value, 2 arm attached, 3 link failed)")


def main():
    args = sys.argv[1:]
    mode = args[1] if len(args) > 1 else ""
    if not args or mode not in ("", "off", "classic", "fd") or (mode == "classic" and len(args) < 3) or (mode == "fd" and len(args) < 4):
        print(__doc__)
        sys.exit(1)
    ChannelFactoryInitialize(0, args[0])
    motion = ParamClient("motion", timeout=10.0)  # the robot answers after it has relinked can2 (about a second)
    motion.Init()

    if mode:
        params = {"ext_can.enabled": mode != "off"}
        if mode != "off":
            params["ext_can.fd"] = mode == "fd"
            params["ext_can.bitrate"] = int(args[2])
            if mode == "fd":
                params["ext_can.dbitrate"] = int(args[3])
        # Send every ext_can.* name in one call — the robot applies them together, once
        r = motion.SetParam(params)[0]
        print("applied" if r.ok else f"failed - {r.reason}")
    show(motion)


if __name__ == "__main__":
    main()
