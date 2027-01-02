"""A program that subscribes must be able to end while messages keep arriving.

    python3 exit_check.py      # run by interop.bash, in the SDK container

DDS calls a subscriber's handler from its own thread. Python frees that callback while it exits; if DDS still has it, the
next message crashes the program after its work is done (SIGSEGV, exit 139 — about 1 run in 5 of interop.py). The crash is
a matter of timing, so this looks at the cause: no handler call once the SDK's exit hook has run.
"""
import atexit
import subprocess
import sys
import time

TOPIC = "exit_check"
calls = 0


def after_sdk_exit_hook():
    seen = calls
    time.sleep(0.5)
    print(f"{calls - seen} handler calls while exiting", flush=True)


def child(mode):
    atexit.register(after_sdk_exit_hook)  # before the SDK import: exit hooks run last-in first-out
    from rbq_sdk_py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from rbq_sdk_py.idl.std_msgs.msg.dds_ import String_

    def on_message(_):
        global calls
        calls += 1
        if mode == "stuck":
            time.sleep(3600)

    ChannelFactoryInitialize(0, "lo")
    sub = ChannelSubscriber(TOPIC, String_)
    sub.Init(on_message)
    deadline = time.time() + 10
    while not calls and time.time() < deadline:
        time.sleep(0.01)
    sys.exit(0 if calls else "no message arrived")


def main():
    from rbq_sdk_py.core.channel import ChannelFactoryInitialize, ChannelPublisher
    from rbq_sdk_py.idl.std_msgs.msg.dds_ import String_

    ChannelFactoryInitialize(0, "lo")
    pub = ChannelPublisher(TOPIC, String_)
    pub.Init()
    failed = False
    for mode in ("normal", "stuck"):  # stuck: a handler that never returns must not hold up the exit
        p = subprocess.Popen([sys.executable, __file__, mode], stdout=subprocess.PIPE, text=True)
        deadline = time.time() + 20
        while p.poll() is None and time.time() < deadline:
            pub.Write(String_("x"))
            time.sleep(0.001)
        ended = p.poll() is not None
        p.kill()
        out = p.stdout.read().strip()
        ok = ended and p.returncode == 0 and out == "0 handler calls while exiting"
        failed |= not ok
        print(f"exit_check {mode}: {'ok' if ok else 'FAILED'} — {out or 'no output'}, "
              f"{f'exit {p.returncode}' if ended else 'did not end in 20 s'}", flush=True)
    sys.exit(failed)


child(sys.argv[1]) if len(sys.argv) > 1 else main()
