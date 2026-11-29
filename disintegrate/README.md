# Disintegrate — User Guide & Instructions

A standalone *tape!* instrument (`AppTypeStandalone`) inspired by William Basinski's ***The Disintegration Loops* (2002)**. Record a musical loop or load a take from your *tape!* cassette, then engage **oxide erosion** to watch and hear the magnetic tape gradually pit, flake, warm up, dull, and dissolve into silence pass by pass.

---

## Quick Start

1. **Launch** **Disintegrate** from the *tape!* apps switcher (hold **`BTN1`** on **`tape`** in the main menu).
2. **Capture a loop** (up to **8–10 seconds** on *tape!* hardware, **16 seconds** in the web emulator):
   - Press **`BTN2`** (`rec`) to start recording from Mic or Line (live input monitoring turns on automatically only while recording).
   - Press **`BTN2`** again (`done`) to close the loop — it starts playing immediately with erosion **OFF** so you can hear your clean loop first.
   - *Alternative*: Hold **`BTN3`** (`menu`) → **`Load Tape Take`** to pull any existing recording off your cassette.
3. **Start disintegrating**:
   - Press **`BTN3`** (`erode`) to engage destructive oxide erosion. Watch the waveform thin out and the oxide flake strip along the bottom of the window darken as particles shed off the tape.
   - Press **`BTN3`** again at any time to **freeze** the current weathered state as an infinite clean loop.
4. **Shape the decay**:
   - Press **`BTN4`** / **`BTN5`** (`<` / `>`) to highlight **`RATE`**, **`FLAKE`**, **`WEAR`**, or **`SPEED`**, and turn the **Encoder** to dial it in.
5. **Record your performance to cassette**:
   - Hold **`BTN2`** (`bounce`) to stream the disintegrating stereo output directly onto free space on your *tape!* cassette; hold **`BTN2`** again to stop and commit the take.
6. **Start over with the original audio**:
   - Hold **`BTN3`** (`menu`) → **`Restore Fresh Loop`** to reload the pristine un-eroded recording from SD/tape without losing your settings.

---

## Reading the Screen

- **Top Status Bar**:
  - **State Pill**: `EMPTY`, `REC`, `PLAY`, `ERODING`, `STOP`, or `LOADING`.
  - **Loop Info**: Shows `MAX 10s RAM` when empty, or the active loop length (`4.8s`), pass counter (`P12`), and bounce timer (`R01:24`) when active.
  - **Top-Right Integrity Readout**: Shows remaining tape health (`100%` fresh → `0%` fully dissolved).
- **Main Waveform Stage**:
  - Displays the live, destructively-eroding waveform with a moving vertical playhead cursor.
  - **Bottom Oxide Strip**: Visualizes the 64 spatial oxide-flaking zones anchored along the tape loop (darker/dithered sections are actively flaking harder).
- **Bottom 4 Cards**: Live encoder parameters (`RATE`, `FLAKE`, `WEAR`, `SPEED`) — the highlighted card with a double border is controlled by the encoder.

---

## Live Performance Parameters (`BTN4` / `BTN5` + Encoder)

| Parameter | Range | Default | What It Does |
| :--- | :---: | :---: | :--- |
| **`RATE`** | `0% – 100%` | `25%` | **Erosion speed** (active only when `erode` is ON). Curved response (`0.14x + 0.86x²`): low settings (`10–30%`) give slow, multi-minute Basinski decay; high settings (`70–100%`) chew through the tape quickly and accelerate boundary creep. At `0%`, erosion pauses. |
| **`FLAKE`** | `0% – 100%` | `45%` | **Oxide patch size & stereo link.** Scales physical defects exponentially from fine, independent L/R micro-pitting (`~16 ms` at `0%`) to huge, stereo-linked sheets peeling across both channels (`~1.3 s` gaps at `100%`). |
| **`WEAR`** | `0% – 100%` | `30%` | **Analog tape aging.** Controls three in-place aging stages per pass: (1) progressive **high-frequency dulling** (zero-phase diffusion), (2) **odd-symmetric tape saturation warmth**, and (3) **signal-gated oxide micro-crackle** (warm dust that stays silent in quiet spans). |
| **`SPEED`** | `-2.00x – +2.00x` | `+1.00x` | **Varispeed & reverse playback** in `0.05x` steps with smooth tape-motor inertia. Cross `0.00x` to flip seamlessly into reverse. |

---

## Button Controls & Volume Overlay

| Control | Action |
| :--- | :--- |
| **`BTN1` Press** | Play / Stop loop |
| **`BTN1` Hold** | Open **Volume Overlay** (see below) |
| **`BTN2` Press** | Start recording loop / Stop & close loop |
| **`BTN2` Hold** | Start / Stop **Bounce-to-Tape** (records pre-trim unity stereo to cassette) |
| **`BTN3` Press** | Toggle **`erode`** ON / OFF (`30 ms` smooth gate) |
| **`BTN3` Hold** | Open **`DISINTEGRATE`** App Menu |
| **`BTN4` / `BTN5` Press** | Select previous / next parameter card (`RATE`, `FLAKE`, `WEAR`, `SPEED`) |
| **`BTN4` / `BTN5` Hold** | Open *tape!* System Main Menu |
| **Encoder** | Adjust selected parameter |

### Volume Overlay (`BTN1` Hold)
- **`out`** (`0% – 200%`, default **`15%`** / `-26.9 dB`): Headphone-safe listening level with anti-zipper smoothing. *(Bounce-to-Tape always captures pre-trim at unity `0 dB`.)*
- **`fx send`** (`0% – 100%`, default **`0%`**): Send level into *tape!*'s built-in system FX bus.
- **`in`**: Hardware input preamp gain (Mic/Line).
- **`mic trim`** (`5% – 150%`, default **`40%`** / `~ -8 dB`): App-local capture trim for taming the hot built-in microphone.

---

## App Menu (`BTN3` Hold)

| Menu Item | What It Does |
| :--- | :--- |
| **`Load Tape Take`** | Browse and load any recorded take from your *tape!* cassette into the loop buffer. |
| **`Restore Fresh Loop`** | Reloads the clean, un-eroded original recording from SD/tape so you can disintegrate it again with new settings. |
| **`FWD -> REV` / `REV -> FWD`** | Instantly reverses tape direction (negates `SPEED`). |
| **`Speed: 1.00x`** | Snaps playback speed back to normal pitch (keeping current direction). |
| **`Speed: 0.50x (Half)`** | Drops playback to half-speed (one octave down, darker and more mournful). |
| **`New Oxide Seed`** | Re-randomizes where weak oxide patches sit along the loop without erasing the audio. |
| **`Input: Line` / `Input: Mic`** | Switches between Line-In and the built-in microphone. |
| **`Mic Trim`** | Adjusts app-local recording trim (same control as in the Volume overlay). |
| **`Clear Loop`** | Empties the current loop buffer. |

---

## Musical Tips & Recipes

- **Classic *dlp 1.1* Slow Fade**: Record a ~6.5 s sustained chord or brass/synth phrase. Set **`SPEED`** to `0.50x`, **`RATE`** to `15%`, **`FLAKE`** to `55%`, **`WEAR`** to `40%`, and start **Bounce-to-Tape** (`BTN2` hold) before pressing `erode` (`BTN3`).
- **Rhythmic Tape Dropouts**: Record a drum loop or plucked arpeggio, turn **`FLAKE`** up to `80–95%`, **`RATE`** to `45%`, and **`WEAR`** to `20%`. Wide oxide sheets will carve syncopated silent holes into the groove; hit **`BTN3`** to freeze the pattern when it hits a sweet spot.
- **Warm Lo-Fi Texture Without Full Collapse**: Set **`RATE`** to `10%`, **`FLAKE`** to `10%`, and **`WEAR`** to `75%` for gentle progressive dulling, saturation, and dusty micro-crackle; press **`BTN3`** off once it sounds aged enough.

---

## Technical Notes & Building

- **Memory**: Uses 32-bit-aligned packed stereo Q2.14 frames (`4 B/frame` = `192 KB/s` at 48 kHz, ±1.20 headroom, unbiased stochastic rounding) in PSRAM (`8–10 s` hardware, `16 s` emulator) with zero-RAM SD/tape restore (`/fresh_loop.bin` or source tape span).
- **Build & Verify**:
  ```bash
  make TAPE_SDK=/path/to/tape_sdk verify
  ```
- **Browser Preview**: Drag and drop `disintegrate/` onto [tapp.b.edti.me](https://tapp.b.edti.me).
- **Install**: Copy `apps/disintegrate.tapp` into the `apps/` folder on your *tape!* SD card.
