---
layout: doc
outline: deep
---

# Web UI {#web-ui-page}

The robot serves a web page over HTTPS. Use it to check on the robot from a browser or to update it
without the app. The same page runs on the simulator.

## Open the web UI {#web-ui}

![Web UI Control](/images/software/web-ui-control.png)

The robot also serves its own page to a web browser on port `8080` — a quick way to check on it
from a laptop without the app. The simulator serves the same page.

| Robot | Address |
|---|---|
| Simulator on this PC | `http://127.0.0.1:8080` |
| Real robot, PC on the robot's Wi-Fi | `https://192.168.0.10:8080` — see [HTTPS and the robot's certificate](#https) |

The browser asks you to sign in. The default account is:

- Username: `rb`
- Password: `rainbow2026`

If this robot's password was changed in the app (`Settings` › `Security`), use that password instead. Scripts that call the robot's HTTP requests take the same password.

| Page | What it does |
|---|---|
| **Dashboard** | Robot info, health, trip counters, PC status, a live table of the 12 leg joints (status, errors, temperatures, angle, torque, current), and software update |
| **Control** | Motion buttons (`Model Walking`, `AI Motions`), on-screen joysticks, `Auto Start`, emergency stop, and gamepad ownership. You can also drive with a gamepad plugged into the PC (press a button on it once so the browser sees it) or with the keyboard: `W`/`S` forward and back, `A`/`D` sideways, `Q`/`E` or `←`/`→` turn, `↑`/`↓` the right stick up and down |
| **Logs** | The live log (`Real Time Log`), the log for a chosen day (`System Log`), and Black Box sessions with playback and zip download (`Black Box`) |
| **Settings** | `System summary` (version, serial number and addresses), `Remote access` and `Remote check` |

<div class="sb sb-caution">
<div class="sb-icon"><span class="sb-warn" aria-hidden="true">⚠</span></div>
<div class="sb-content">
<p class="custom-block-title">CAUTION</p>
<p><strong>Control</strong> moves the robot exactly as the app does.</p>
</div>
</div>

## HTTPS and the robot's certificate {#https}

The robot's REST ports `8080`, `8081` and `8082` accept `https://` on the same port. Use `https://`
whenever you reach the robot over Wi-Fi. Plain `http://` from the Wi-Fi side still answers for now, but a
later release closes it (no answer at all), so use `https://` in your scripts. The app connects over
`https://` from v1.2612.0 on; once plain closes, older apps and the old Qt controller cannot reach the
robot over Wi-Fi — update the app before then. Inside the robot (`127.0.0.1`, the simulator included) the address stays `http://`.

The robot makes its own certificate, so your browser and `curl` warn that it is not trusted. The
app handles this for you: it remembers the robot's fingerprint the first time it connects. That
first connection is trusted as it is, so make it on the robot's own network. You see a warning
only when the fingerprint changes — reinstalling the robot changes it, and the app shows
`The robot has changed`. If you reinstalled the robot, press `Remember again`; otherwise another
device may be pretending to be your robot, so do not. There is no way to skip the warning. A robot
still on an old version without HTTPS shows `This robot runs an old version without HTTPS — update it to the latest version to reconnect`; press `Close`, update the robot, and connect again.

In your own scripts, pin the robot's public key instead of turning checking off. Read the key once,
then pass it to `curl`. `-k` turns off all certificate checks; `--pinnedpubkey` is what still makes
`curl` refuse any other server.

```bash
PIN=$(openssl s_client -connect 192.168.0.10:8080 </dev/null 2>/dev/null | openssl x509 -pubkey -noout | openssl pkey -pubin -outform der | openssl dgst -sha256 -binary | base64)
curl --pinnedpubkey "sha256//$PIN" -k -u rb:rainbow2026 https://192.168.0.10:8080/api/version
```

Run the first line only on a network you trust, and keep `PIN` for later. If the robot is
reinstalled, read it again.

`GET /api/robot/serial_number` needs no password, so you can tell which robot you reached before
you send it one. Every other request still needs the web account.

## Update without the app {#update}

To update the robot or the app from the app, see [Software update](/manual/gui/software-update).

Without the app, use the **Software** card on the [web UI](#web-ui)'s **Dashboard**: pick a release (or
`Install a file…` for a downloaded `core-<version>-<system>.rbq`, picked together with its `.sha256` and `.sig`),
press `Update`, and once it reports installed, sit the robot down and press `Reboot now`.
The browser downloads the release itself, so the PC needs internet as well as the
robot's Wi-Fi.

<div class="sb sb-caution">
<div class="sb-icon"><span class="sb-warn" aria-hidden="true">⚠</span></div>
<div class="sb-content">
<p class="custom-block-title">CAUTION</p>
<p>Put the robot in the <strong>sitting</strong> state before restarting, and do not move it until the restart finishes. Running a mismatched binary and script combination can cause unexpected behavior.</p>
</div>
</div>
