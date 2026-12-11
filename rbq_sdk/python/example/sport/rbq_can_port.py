"""Send one frame on the external CAN port and print what the bus sends.

Reads the CanState_ the robot reports on rt/rbq/can/state (10 Hz), sends frame
0x123 on rt/rbq/can/tx and prints the frames from rt/rbq/can/rx for 10 s.
Turn the port on first: operator app Settings > External CAN port, or /rbq/motion/set_param ext_can.enabled.

Usage:
    python3 rbq_can_port.py <networkInterface>

Arguments:
    networkInterface  CycloneDDS interface, e.g. lo (on the robot) or eth0 (another host)
"""

import os
import sys
import time

from rbq_sdk_py.core.channel import (
    ChannelFactoryInitialize,
    ChannelPublisher,
    ChannelSubscriber,
)

sys.path.insert(
    0,
    os.path.normpath(
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "idl")
    ),
)
from _rbq_idl import CanFrame_, CanState_  # noqa: E402

FLAG_EFF = 4  # 29-bit id


def on_rx(f):
    data = " ".join(f"{b:02X}" for b in f.data)
    print(f"rx {'x' if f.flags & FLAG_EFF else ''}{f.id:03X} [{len(f.data)}] {data}")


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)

    ChannelFactoryInitialize(0, sys.argv[1])

    latest = {"state": None}

    def on_state(msg):
        latest["state"] = msg

    pub_tx = ChannelPublisher("rt/rbq/can/tx", CanFrame_)
    pub_tx.Init()
    sub_state = ChannelSubscriber("rt/rbq/can/state", CanState_)
    sub_state.Init(handler=on_state, queueLen=4)
    sub_rx = ChannelSubscriber("rt/rbq/can/rx", CanFrame_)
    sub_rx.Init(handler=on_rx, queueLen=64)  # frames come in bursts
    time.sleep(1.0)  # DDS discovery, then the 10 Hz state

    s = latest["state"]
    if s is None:
        print("[rbq_can_port] no state on rt/rbq/can/state (Network not running?)")
        sys.exit(1)
    if not s.active:
        print("[rbq_can_port] the port is off - turn it on in the operator app (Settings > External CAN port) or with ext_can.enabled")
        sys.exit(1)
    print(f"[rbq_can_port] port open at {s.bitrate} bps")

    pub_tx.Write(CanFrame_(id=0x123, flags=0, data=[0x01, 0x02, 0x03, 0x04]))
    print("[rbq_can_port] sent 123 [4] 01 02 03 04 - printing received frames for 10 s")
    time.sleep(10.0)
    sub_rx.Close()
    sub_state.Close()


if __name__ == "__main__":
    main()
