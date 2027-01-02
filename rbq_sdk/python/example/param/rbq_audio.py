"""The robot's sound — volume, output device, playing a clip and recording the robot microphone (/rbq/audio/*).
Clips are the files the app uploads or records; their paths are listed by REST GET /api/audio/list.

Usage:
    python3 rbq_audio.py <networkInterface> status
    python3 rbq_audio.py <networkInterface> volume <speaker 0-100> [mic 0-100]
    python3 rbq_audio.py <networkInterface> output <robot|ptz>
    python3 rbq_audio.py <networkInterface> play <clip path> [loop]
    python3 rbq_audio.py <networkInterface> stop
    python3 rbq_audio.py <networkInterface> record <seconds>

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


def status(audio: ParamClient):
    v = audio.GetParam(["speaker_volume", "mic_volume", "output", "input", "speaker_present", "mic_present",
                        "playing", "playing_path", "recording", "recording_path"])
    if v["speaker_volume"] is None:
        print("No answer — is the robot's vision software running?")
        return
    print(f"speaker {v['speaker_volume']} %  ({v['output']}{'' if v['speaker_present'] else ', no speaker'})")
    print(f"mic     {v['mic_volume']} %  ({v['input']}{'' if v['mic_present'] else ', no mic'})")
    print(f"playing {v['playing_path'] if v['playing'] else '-'}")
    print(f"record  {v['recording_path'] if v['recording'] else '-'}")


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)
    ChannelFactoryInitialize(0, sys.argv[1])
    audio = ParamClient("audio")
    audio.Init()
    verb, args = sys.argv[2], sys.argv[3:]

    if verb == "status":
        status(audio)
    elif verb == "volume" and args:
        params = {"speaker_volume": int(args[0])}
        if len(args) > 1:
            params["mic_volume"] = int(args[1])
        report(audio.SetParam(params))
    elif verb == "output" and args:
        report(audio.SetParam({"output": args[0]}))
    elif verb == "play" and args:
        loop = len(args) > 1 and args[1] == "loop"
        report(audio.SetService({"play_loop" if loop else "play": args[0]}))
    elif verb == "stop":
        report(audio.SetService({"play": ""}))  # empty path = stop
    elif verb == "record" and args:
        if not report(audio.SetService({"record": True})):
            sys.exit(2)
        time.sleep(float(args[0]))
        path = audio.GetParam(["recording_path"])["recording_path"]
        report(audio.SetService({"record": False}))
        print(f"saved {path} (REST GET /api/audio/file?path=... to download)")
    else:
        print(__doc__)
        sys.exit(1)


if __name__ == "__main__":
    main()
