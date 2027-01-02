---
layout: doc
outline: deep
---

<script setup>
import { data } from '../../.vitepress/releases.data.js'
</script>

# Release Notes

User-facing changes in each released version, newest first. Every entry corresponds to a
change that shipped in that release.

<div class="sb sb-note">
<div class="sb-icon"><span class="sb-note-i" aria-hidden="true">i</span></div>
<div class="sb-content">
<p class="custom-block-title">NOTE</p>
<p>To find out which version your robot is running, or to move between versions, see <a href="/RBQ/manual/gui/software-update">Robot Software Update</a> and <a href="/RBQ/manual/troubleshooting/version-rollback">Version rollback</a>.</p>
</div>
</div>

<div v-for="release in data.releases" :key="release.version" class="release-entry">
  <h2 :id="'v' + release.version">v{{ release.version }}</h2>
  <ul>
    <li v-for="(item, i) in release.items" :key="i">{{ item.en || item.ko }}</li>
  </ul>
</div>

<p v-if="!data.releases.length"><em>No published release notes yet.</em></p>

## Stable and nightly {#channels}

RBQ software ships on two tracks. The release notes above cover **stable**.

| | **Stable** (tagged release) | **Nightly** |
|---|---|---|
| Version string | `vX.Y.Z` | `vX.Y.Z-nightly.<8-char commit>` |
| Published | On release | **Every night, automatically** |
| Contains | Only changes that passed release validation | Everything developed up to that day |
| Retention | **Every version is kept** | **Only the newest** — each build overwrites the last |
| Release notes | Yes (the list above) | None — the source commit is recorded in `nightly.txt` |
| How to select | Default | Install the nightly app — see the nightly docs' [Downloads](https://rainbowrobotics.github.io/RBQ/nightly/manual/downloads/) — or pick the `(nightly)` entry on the **Software** card of the robot's [web UI](/software/web-api#web-ui) |

<div class="sb sb-caution">
<div class="sb-icon"><span class="sb-warn" aria-hidden="true">⚠</span></div>
<div class="sb-content">
<p class="custom-block-title">CAUTION</p>
<p><strong>Run stable on robots you operate in the field.</strong> Nightly is built exactly the way stable is, but it <strong>does not go through release validation</strong> — it can contain behavior that is still being worked on.</p>
</div>
</div>

Before choosing nightly, note that:

- **You cannot go back to an earlier nightly.** The channel keeps only the newest build. To go
  back, pick a stable version in the stable app ([Downloads](https://rainbowrobotics.github.io/RBQ/manual/downloads/)) or the robot's
  web UI and install that instead — see [Version rollback](/manual/troubleshooting/version-rollback).
- **The documentation is split the same way.** If you run nightly software, read the nightly docs
  below as well; the stable docs may not describe that behavior yet.
- **The channel comes with the app.** The nightly app — **RBQ Nightly** on Android and on
  Linux · Steam Deck, the **TestFlight** beta on iPhone and iPad — lists only nightly builds under
  **Update → Software update**, and the stable app lists only releases. There is no channel
  switch inside the app. The robot's [web UI](/software/web-api#web-ui) is the exception:
  whichever app you use, its **Software** card lists every release and the current nightly, marked
  `(nightly)`.

## Which docs am I reading? {#doc-channels}

Like the software, this site is published in two channels.

| Channel | URL | Contents |
|---|---|---|
| **stable** | `rainbowrobotics.github.io/RBQ/` | Matches the latest released software |
| **nightly** | `rainbowrobotics.github.io/RBQ/nightly/` | Work in progress — may describe unreleased behavior |

Switch between them with the channel selector in the top navigation. If you operate a robot in
the field, stay on **stable**.
