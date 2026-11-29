# Pendulum Music — User Guide & Instructions

A standalone *tape!* instrument (`AppTypeStandalone`) modeled after **Steve Reich's *Pendulum Music* (1968)** (*"For Microphones, Amplifiers, Speakers and Performers"*). Simulates **4 suspended microphones (`M1–M4`)** swinging over **4 upward-facing floor speakers** in a coupled gallery space — with **two live performance modes** you can crossfade between at any instant:

1. **`1:FEEDBACK` (`fbk`)**: Hear the raw, coupled microphone-over-speaker acoustic feedback pulses (`whoo-eee-ooo`) drift in and out of phase before settling into a continuous 4-voice resting feedback chord.
2. **`2:SOUND VCA` (`vca`)**: The exact same 4 swinging microphones act as live acoustic VCA gates and spatial panners for **4 distinct stereo sounds (`M1–M4`)** — choosing from 4 built-in sound banks, your own live recordings, or up to 4 takes loaded from your *tape!* cassette.

---

## Quick Start

1. **Launch** **Pendulum Music** from the *tape!* apps switcher (hold **`BTN1`** on **`tape`** in the main menu). *(It launches ready to play with `Organ Quartet` pre-loaded for Mode 2!)*
2. **Release the microphones**:
   - Press **`BTN1`** (`play`) — if the microphones are nearly still, pressing `play` automatically pulls them back and releases them together!
   - Listen as the 4 mics swoop across their floor speakers, emitting rhythmic feedback pulses that gradually phase against each other and widen as the pendulums slow down.
3. **Flip between Feedback & Sound VCA (`BTN3`)**:
   - Press **`BTN3`** (`fbk` / `vca`) to crossfade smoothly (`20 ms`) between **`1:FEEDBACK`** and **`2:SOUND VCA`**.
   - In **`2:SOUND VCA`**, hold **`BTN3`** (`menu`) → **`Bank: ...`** to cycle through `Organ Quartet`, `Marimba & Bells`, `Tape Choir`, and `Bowed Glass`.
4. **Record your own sounds onto individual pendulums**:
   - Press **`BTN2`** (`rec`) to record a sound onto **`M1`**, then press **`BTN2`** (`done`) to finish — the target slot automatically advances (`M1 → M2 → M3 → M4`), letting you record 4 completely different sounds across the 4 swinging mics!
   - Or hold **`BTN3`** (`menu`) → **`Load Takes 1-4 -> M1-M4`** to populate all 4 pendulums from your cassette at once.
5. **Re-release or bounce**:
   - Hold **`BTN3`** (`menu`) → **`Pull & Release Mics`** to pull all 4 pendulums back and drop them again at any time.
   - Hold **`BTN2`** (`bounce`) to record the stereo gallery mix onto free space on your *tape!* cassette.

---

## Reading the Screen

- **Top Status Bar**:
  - **Title & Mode Badge**: `PENDULUM` + inverted badge **`1:FEEDBACK`** or **`2:SOUND VCA`**.
  - **State Pill**: `STOPPED`, `SWINGING`, `RESTING` (settled over speakers in continuous chord), `REC M1..M4`, or `LOADING`.
  - **Top-Right Phase Readout**: **`PHI +XX%`** — measures live phase coherence across the 4 pendulums (`+100%` moving in lockstep unison ↔ `0%` fully staggered/anti-phase).
- **4-Bay Gallery Stage (`M1` – `M4`)**:
  - Each bay displays its overhead cable, swinging microphone capsule, upward-facing floor speaker cone, vertical **envelope/feedback level meter** on the right, and bottom source label (`FBK` in Feedback mode; `ORG1..4`, `MRB1..4`, `CHR1..4`, `GLS1..4`, `REC`, or `TAPE` in VCA mode).
- **Bottom 4 Cards**: Live encoder parameters (`GAIN`, `COUPLE`, `SPREAD`, `DECAY`).

---

## Live Performance Parameters (`BTN4` / `BTN5` + Encoder)

| Parameter | Range | Default | What It Does |
| :--- | :---: | :---: | :--- |
| **`GAIN`** | `0% – 100%` | `58%` | **Amplifier feedback sensitivity.** Low values keep feedback tight and pulsing only right over the speaker cone; higher values widen the feedback bursts, intensify Doppler chirps, and produce a fuller resting chord. |
| **`COUPLE`** | `0% – 100%` | `50%` | **Cross-speaker acoustic coupling in the gallery.** Controls how much each microphone hears the *other* 3 floor speakers — driving constructive feedback surges when mics pass together and destructive phase interference when out of sync. |
| **`SPREAD`** | `0% – 100%` | `42%` | **Cable-length detuning & stereo gallery width.** At `0%`, all 4 cables have nearly identical lengths (very slow phasing); turning `SPREAD` up staggers the cable lengths so the 4 pendulums rapidly weave into complex polyrhythms and widen across stereo. |
| **`DECAY`** | `0% – 100%` (`INF` at `0%`) | `35%` | **Pendulum air/pivot damping.** At **`0%` (`INF`)**, the pendulums swing perpetually without ever slowing down. Higher values shorten the piece so the mics settle smoothly over their speakers into the continuous 4-voice resting drone. |

---

## Button Controls & Volume Overlay

| Control | Action |
| :--- | :--- |
| **`BTN1` Press** | Play / Stop (auto-pulls & releases the 4 mics if nearly still) |
| **`BTN1` Hold** | Open **Volume Overlay** (`out` @ `15%` default, `fx send`, `in`, `mic trim`) |
| **`BTN2` Press** | Record live Mic/Line audio into the active pendulum slot (`M1..M4`, auto-advances) |
| **`BTN2` Hold** | Start / Stop **Bounce-to-Tape** (records pre-trim unity stereo to cassette) |
| **`BTN3` Press** | Instant `20 ms` crossfade between **`1:FEEDBACK`** (`fbk`) and **`2:SOUND VCA`** (`vca`) |
| **`BTN3` Hold** | Open **`PENDULUM MUSIC`** App Menu |
| **`BTN4` / `BTN5` Press** | Select previous / next parameter card (`GAIN`, `COUPLE`, `SPREAD`, `DECAY`) |
| **`BTN4` / `BTN5` Hold** | Open *tape!* System Main Menu |
| **Encoder** | Adjust selected parameter |

---

## App Menu (`BTN3` Hold)

| Menu Item | What It Does |
| :--- | :--- |
| **`Pull & Release Mics`** | Pulls all 4 microphones back to their release angles and drops them to start a fresh piece. |
| **`Mode: 1:FEEDBACK` / `2:SOUND VCA`** | Switches between direct coupled feedback and 4-sound VCA gating (same as `BTN3` press). |
| **`Bank: ...`** | Cycles the 4 built-in multi-timbral sound banks for Mode 2:<br>• **`Organ Quartet`** (`ORG1–4`) — Warm pipe-organ harmonic quartet *(default)*<br>• **`Marimba & Bells`** (`MRB1–4`) — Resonant wooden bars & gallery chimes<br>• **`Tape Choir`** (`CHR1–4`) — Soft formant vowel choir pad<br>• **`Bowed Glass`** (`GLS1–4`) — Shimmering glass-harmonica overtones |
| **`Rec Target: Mic 1..4`** | Picks which pendulum slot (`M1..M4`) receives the next `BTN2` recording or single-take load. |
| **`Load Take -> Mic X`** | Loads a chosen *tape!* cassette take into the currently selected pendulum slot. |
| **`Load Takes 1-4 -> M1-M4`** | Populates all 4 pendulums at once from the first 4 takes on your cassette. |
| **`Release: Unison` / `Staggered`** | Chooses whether `Pull & Release` drops all 4 mics together (`Unison`, like Reich's score) or slightly offset (`Staggered`) for immediate polyrhythmic motion. |
| **`Tuning: ...`** | Cycles the 4 speaker/mic feedback resonant pitches:<br>• **`Gallery Fifths`** — Open fifths (`196, 294, 440, 587 Hz`)<br>• **`Warm Maj9`** — Luminous `Cmaj9` chord (`262, 330, 392, 587 Hz`)<br>• **`Raw 1968 PA`** — Authentic close microtonal PA feedback cluster (`398–444 Hz`) |
| **`Input: Line` / `Input: Mic`** | Switches between Line-In and the built-in microphone. |
| **`Mic Trim`** | App-local capture gain trim (`5%–150%`, default `40%`). |
| **`Re-Seed Default Sounds`** | Restores the active built-in sound bank across `M1–M4` (overwriting custom/loaded slots). |

---

## Musical Tips & Recipes

- **Authentic 1968 Gallery Performance**: Select **`Tuning: Raw 1968 PA`** and **`Release: Unison`** in the menu, stay in **`1:FEEDBACK`**, set **`GAIN 62%`**, **`COUPLE 55%`**, **`SPREAD 35%`**, **`DECAY 30%`**, start **Bounce-to-Tape** (`BTN2` hold), and hit **`BTN1`**. Let it run all the way into the resting drone.
- **Perpetual Polyrhythmic Glass Orchestra**: Press **`BTN3`** into **`2:SOUND VCA`**, select **`Bank: Bowed Glass`** and **`Release: Staggered`**, dial **`DECAY`** down to **`0%` (`INF`)**, and set **`SPREAD 75%`** for an endless, self-phasing ambient installation.
- **4-Voice Found-Sound Sculpture**: In **`2:SOUND VCA`**, tap **`BTN2`** four times to record 4 contrasting sounds onto `M1`–`M4` (e.g., a whisper, a chord, a tapped cup, a hum). Raise **`GAIN`** (`65%`) and **`COUPLE`** (`65%`) so the swinging feedback envelopes dynamically carve rhythms out of your 4 recordings.

---

## Technical Notes & Building

- **Engine**: 4 nonlinear Velocity-Verlet pendulums with a full 4×4 3D acoustic propagation delay matrix (16 speaker-to-microphone paths, 4-point Hermite cubic fractional delays) and 4 independent stereo sound buffers (`48 kHz`, `float32`).
- **Build & Verify**:
  ```bash
  make TAPE_SDK=/path/to/tape_sdk verify
  ```
- **Browser Preview**: Drag and drop `pendulum_music/` onto [tapp.b.edti.me](https://tapp.b.edti.me).
- **Install**: Copy `apps/pendulum_music.tapp` into the `apps/` folder on your *tape!* SD card.
