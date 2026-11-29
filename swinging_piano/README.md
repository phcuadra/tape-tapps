# Swinging Piano — User Guide & Instructions

A standalone *tape!* instrument (`AppTypeStandalone`) inspired by Aphex Twin's Barbican Hall ***Remote Orchestra* (2012)** suspended swinging grand piano installation and the intimate felt-piano aesthetic of ***aisatsana [102]***. Suspend any recorded loop, cassette take, or built-in felt-piano progression from an overhead concert-hall fly-tower cable swinging over a stationary stereo microphone pair — producing physical **343 m/s Doppler pitch bending**, stereo ITD panning, proximity swell, and counter-Doppler concert hall reflections.

---

## Quick Start

1. **Launch** **Swinging Piano** from the *tape!* apps switcher (hold **`BTN1`** on **`tape`** in the main menu).
2. **Load or generate a loop** (3 ways):
   - **Instant Built-In Piano**: Hold **`BTN3`** (`menu`) → **`Seed Felt Piano`** to synthesize a seamless `9.60 s` stereo *aisatsana*-inspired felt-piano progression (*Cmaj9 → Am11 → Fmaj9(#11) → G6sus4*) and start swinging immediately.
   - **Live Recording**: Press **`BTN2`** (`rec`) to record from Mic or Line, then press **`BTN2`** again (`done`) to close the loop.
   - **Cassette Take**: Hold **`BTN3`** (`menu`) → **`Load Tape Take`** to suspend any existing recording from your *tape!* cassette.
3. **Swing vs. Free-Pendulum Coast**:
   - Press **`BTN3`** (`swing` / `coast`) to toggle between **`SWINGING`** (driven continuously to your target `ARC`) and **`COASTING`** (cuts the drive so the heavy piano naturally loses momentum and glides to a gentle stop).
   - While `COASTING`, use **`BTN3` Hold → `Push Piano (Impulse)`** to give the piano a physical shove and listen to the Doppler pitch wobble decay organically!
4. **Shape the physics**:
   - Use **`BTN4`** / **`BTN5`** (`<` / `>`) + **Encoder** to adjust **`ROPE`**, **`ARC`**, **`DOPPLER`**, and **`HALL`**.
5. **Bounce to cassette**:
   - Hold **`BTN2`** (`bounce`) to stream the stereo hall recording onto free space on your *tape!* cassette.

---

## Reading the Screen

- **Top Status Bar**:
  - **Title & State Pill**: `SWINGING PIANO` + `STOPPED`, `SWINGING`, `COASTING`, `CAPTURE`, `LOADING`, or `SEEDING`.
  - **Cable Length & Bounce Timer**: Displays live cable length (e.g., `7.5m`) plus `R00:42` while bouncing.
  - **Top-Right Physics Telemetry**: Live Doppler pitch shift in cents (`+18c` approaching / `-18c` receding) and instantaneous pendulum angle (`-30° .. +30°`).
- **Left Rig View**:
  - Live animated side view of the overhead fly-tower truss, active rig tag (`BARB`, `2D`, `CHPL`, `CLOS`), swinging grand piano silhouette, dotted swing arc, and the stationary `L` / `R` stereo floor microphones.
- **Right Waveform & Pan Stage**:
  - Shows the active loop waveform + playhead, with a live **`L` — `R`** stereo proximity/panning bar along the bottom footer.
- **Bottom 4 Cards**: Live encoder parameters (`ROPE`, `ARC`, `DOPPLER`, `HALL`).

---

## Live Performance Parameters (`BTN4` / `BTN5` + Encoder)

| Parameter | Range | Default | What It Does |
| :--- | :---: | :---: | :--- |
| **`ROPE`** | `0% – 100%` (`2.2m – 14.0m`) | `45%` (`7.5m`) | **Suspension cable length & swing period.** Short cables (`2.2m`) swing briskly (~3.0 s full period); towering fly-tower cables (`14.0m`) sweep majestically (~7.5 s period) with deeper velocity peaks at the bottom of the arc. |
| **`ARC`** | `0% – 100%` (`0° – 55°`) | `55%` (`30°`) | **Peak swing angle.** At `0°`, the piano hangs stationary above center mics; up to `±55°` swings dramatically across the hall for wide stereo sweeps and expressive Doppler glides. |
| **`DOPPLER`** | `0% – 100%` | `50%` | **Acoustic propagation & pitch-bend depth.** `0%` gives pure spatial panning and proximity swell with zero pitch bend; **`50%`** matches exact physical `343 m/s` speed-of-sound acoustics; `100%` exaggerates the pitch swoop for surreal close-mic motion. |
| **`HALL`** | `0% – 100%` | `42%` | **Concert hall acoustics.** Blends in opposite-wall counter-Doppler early reflections (bending opposite to the direct path as the piano swings toward one wall and away from the other) and a 4×4 Householder concert hall FDN reverb. |

---

## Button Controls & Volume Overlay

| Control | Action |
| :--- | :--- |
| **`BTN1` Press** | Play / Stop loop |
| **`BTN1` Hold** | Open **Volume Overlay** (`out` @ `15%` default, `fx send`, `in`, `mic trim`) |
| **`BTN2` Press** | Record live input into loop / Close loop & start swinging |
| **`BTN2` Hold** | Start / Stop **Bounce-to-Tape** (records pre-trim unity stereo to cassette) |
| **`BTN3` Press** | Toggle **`swing`** (`SWINGING` sustained drive) ↔ **`coast`** (`COASTING` natural decay) |
| **`BTN3` Hold** | Open **`SWINGING PIANO`** App Menu |
| **`BTN4` / `BTN5` Press** | Select previous / next parameter card (`ROPE`, `ARC`, `DOPPLER`, `HALL`) |
| **`BTN4` / `BTN5` Hold** | Open *tape!* System Main Menu |
| **Encoder** | Adjust selected parameter |

---

## App Menu (`BTN3` Hold)

| Menu Item | What It Does |
| :--- | :--- |
| **`Load Tape Take`** | Load any recorded take from your *tape!* cassette onto the swinging rig. |
| **`Seed Felt Piano`** | Generates the built-in `9.60 s` *aisatsana*-inspired stereo felt-piano loop (zero external audio needed). |
| **`Push Piano (Impulse)`** | Injects a physical push into the pendulum — ideal while in `COASTING` mode for decaying sweeps. |
| **`Center & Still`** | Stops pendulum motion cleanly at `0°` center (loop keeps playing stationary). |
| **`Rig: ...`** | Cycles through 4 physical microphone & hall rigs:<br>• **`Barbican 10m`** (`BARB`) — Wide concert hall fly-tower rig<br>• **`Elliptical 2D`** (`2D`) — Strong front-to-back depth figure-8 / elliptical orbit<br>• **`Chapel 5m`** (`CHPL`) — Intimate resonant chapel walls & slightly longer reverb<br>• **`Close 2.4m`** (`CLOS`) — Tight studio mic placement with dramatic proximity swoops |
| **`Direction: FWD -> REV` / `REV -> FWD`** | Reverses loop playback direction. |
| **`Speed: 1.00x` / `0.50x` / `2.00x`** | Pitch/speed presets (`0.50x` makes the seeded felt piano deeply cinematic and dark). |
| **`Input: Line` / `Input: Mic`** | Switches between Line-In and the built-in microphone. |
| **`Mic Trim`** | App-local capture gain trim (`5%–150%`, default `40%`). |
| **`Clear Loop`** | Empties the current loop buffer. |

---

## Musical Tips & Recipes

- **Instant Barbican Showcase**: Open menu (`BTN3` hold) → **`Seed Felt Piano`**. Try **`ROPE 65%` (`10m`)**, **`ARC 60%`**, **`DOPPLER 55%`**, **`HALL 50%`**, then switch **`Speed: 0.50x (Half)`** for ghostly slow-motion Doppler piano.
- **2D Orbiting Strings / Synth Pads**: Record a sustained drone or pad, select **`Rig: Elliptical 2D`** in the menu, set **`DOPPLER`** to `65%` and **`HALL`** to `60%` — the source orbits in front of and behind the stereo mic pair.
- **Natural Decay Finale**: While bouncing to tape (`BTN2` hold), press **`BTN3`** to switch from `SWINGING` to `COASTING` and let the piano slowly come to rest over the center mics as the pitch drift settles back to `0c`.

---

## Technical Notes & Building

- **Physics & DSP**: 2D nonlinear Velocity-Verlet gravitational pendulum ODE, dual 8192-sample 4-point Hermite fractional propagation delay lines, counter-Doppler lateral wall reflections, and a 4×4 Householder hall FDN (`~96 KB` PSRAM workspace + up to `24 s` stereo loop RAM).
- **Build & Verify**:
  ```bash
  make TAPE_SDK=/path/to/tape_sdk verify
  ```
- **Browser Preview**: Drag and drop `swinging_piano/` onto [tapp.b.edti.me](https://tapp.b.edti.me).
- **Install**: Copy `apps/swinging_piano.tapp` into the `apps/` folder on your *tape!* SD card.
