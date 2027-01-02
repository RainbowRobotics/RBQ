#!/usr/bin/env python3
"""Every on/off option that description.launch.py offers has to give a robot model.

The launch file and xacro are the real ones. `true` runs in place of each program, so no window opens and nothing goes out
on the network.
  colcon test --packages-select rbq_description
"""
import re
import subprocess
import sys


def launch(option, *args):
    command = ["ros2", "launch", *option, "rbq_description", "description.launch.py", *args]
    return subprocess.run(command, capture_output=True, text=True)


shown = launch(["--show-args"])
flags = re.findall(r"'(\w+)':\n[^\n]*\n +\(default: '(?:True|False)'\)", shown.stdout)
failed = 0
for args in [[]] + [[f"{flag}:={value}"] for flag in flags for value in ("True", "False")]:
    run = launch(["--launch-prefix", "true"], *args)
    print("ok  " if run.returncode == 0 else "FAIL", *(args or ["(no options)"]))
    if run.returncode:
        failed = 1
        print(run.stdout + run.stderr)
sys.exit(failed)
