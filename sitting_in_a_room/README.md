# Sitting Room — User Guide & Instructions

A standalone *tape!* instrument (`AppTypeStandalone`) modeled after Alvin Lucier's ***I Am Sitting in a Room* (1969)**. Speak a phrase, record an instrument, or load a take from cassette: on each pass (`GEN 1` → `GEN N`), the loop is re-recorded in-place through a virtual architectural room (early wall reflections, diffusion, speaker/mic EQ, and an 8-mode resonant frequency bank) until words and transients melt into singing, harmonic room-mode chords.

---

## Quick Start

1. **Launch** **Sitting Room** from the *tape!* apps switcher (hold **`BTN1`** on **`tape`** in the main menu).
2. **Capture a phrase or sound** (up to **8–10 seconds** on *tape!* hardware, **16 seconds** in the web emulator):
   - Press **`BTN2`** (`rec`) to record from Mic or Line (live monitoring turns on automatically only while recording).
   - Press **`BTN2`** again (`done`) to close the loop.
   - *Alternative*: Hold **`BTN3`** (`menu`) → **`Load Tape Take`** to load any recording from your cassette.
3. **Listen to Generation 1 → Generation N**:
   - **`GEN 1`** plays through completely **clean** once while calibrating the room's level trackers.
   - Starting on **`GEN 2`**, iterative room re-recording engages automatically — every pass adds another generation of room resonance.
   - Press **`BTN3`** (`rerec`) at any time to **freeze** the current generation as a stable drone, or press again to resume re-recording.
4. **Tune the room live**:
   - Press **`BTN4`** / **`BTN5`** (`<` / `>`) to select **`PASS`**, **`ROOM`**, **`RESO`**, or **`TONE`**, and turn the **Encoder** to reshape the acoustic space even while generations are evolving.
5. **Bounce or reset**:
   - Hold **`BTN2`** (`bounce`) to record the evolving transformation directly to free space on your *tape!* cassette.
   - Hold **`BTN3`** (`menu`) → **`Restore Gen 1`** to jump back to your pristine original recording at any time.

---

## Reading the Screen

- **Top Status Bar**:
  - **State Pill**: `EMPTY`, `REC`, `GEN 1` (clean pass), `GEN 2..N` (re-recording), `FROZEN` (`rerec` paused), `STOP`, or `LOADING`.
  - **Loop Info**: Shows `MAX 10s RAM` when empty, or loop duration + bounce timer (`R01:12`) when loaded.
  - **Top-Right Room Readout**:
    - *When empty*: Shows the active room preset short name and its **fundamental standing-wave frequency** (e.g., **`ROOM 121Hz`** — `240 Hz` small chamber down to `58 Hz` vast hall as you turn `ROOM`).
    - *When loaded*: Switches to the room preset + **modal convergence %** (`ROOM 0%..100%`), showing how much of the audio has condensed into pure resonant room frequencies.
- **Main Waveform Stage**:
  - Displays the evolving waveform with the moving playhead.
  - **Bottom Modal Spectrum Strip**: Shows the **8 resonant frequencies** of the room laid out from low (left) to high (right), rising like miniature organ pipes as each room mode excites and sings.
- **Bottom 4 Cards**: Live encoder parameters (`PASS`, `ROOM`, `RESO`, `TONE`).

---

## Live Performance Parameters (`BTN4` / `BTN5` + Encoder)

| Parameter | Range | Default | What It Does |
| :--- | :---: | :---: | :--- |
| **`PASS`** | `0% – 100%` | `42%` | **Re-recording depth per generation** (when `rerec` is ON). At `35–45%`, speech dissolves slowly over ~25–40 generations like Lucier's original recording; near `100%`, resonant chords bloom within 6–10 passes. |
| **`ROOM`** | `0% – 100%` | `48%` | **Physical room size.** Tunes the room's fundamental standing-wave frequency exponentially from **`240 Hz`** (`0%`, tiny closet/chamber) through **`121 Hz`** (`48%`, medium room) down to **`58 Hz`** (`100%`, vast hall), scaling all 8 resonators and early wall reflection delays together. |
| **`RESO`** | `0% – 100%` | `62%` | **Room resonance sharpness (`Q = 7 → 72`) & wall diffusion.** Higher values make the 8 room modes ring out into clearer, narrower pitched tones and lengthen the smeared reflection tail between words. |
| **`TONE`** | `-100% – +100%` | `+8%` | **Per-pass speaker & microphone spectral tilt.** Negative values emphasize deep, warm fundamental hum and roll off highs down to ~2.7 kHz; positive values tilt energy into shimmering upper-harmonic bells (up to ~7.9 kHz). |

---

## Button Controls & Volume Overlay

| Control | Action |
| :--- | :--- |
| **`BTN1` Press** | Play / Stop loop |
| **`BTN1` Hold** | Open **Volume Overlay** (`out` @ `15%` default, `fx send`, `in`, `mic trim`) |
| **`BTN2` Press** | Start recording loop / Stop & begin clean `GEN 1` |
| **`BTN2` Hold** | Start / Stop **Bounce-to-Tape** (records pre-trim unity stereo to cassette) |
| **`BTN3` Press** | Toggle Re-Record Pass (**`rerec`**) ON / OFF (OFF freezes current generation) |
| **`BTN3` Hold** | Open **`SITTING ROOM`** App Menu |
| **`BTN4` / `BTN5` Press** | Select previous / next parameter card (`PASS`, `ROOM`, `RESO`, `TONE`) |
| **`BTN4` / `BTN5` Hold** | Open *tape!* System Main Menu |
| **Encoder** | Adjust selected parameter |

---

## App Menu (`BTN3` Hold)

| Menu Item | What It Does |
| :--- | :--- |
| **`Load Tape Take`** | Load any recorded take from your *tape!* cassette as `GEN 1`. |
| **`Restore Gen 1`** | Restores your clean Generation-1 recording from SD/tape to run a fresh experiment. |
| **`Space: ...`** | Cycles through 4 architectural room geometries (each tunes the 8 modes to different harmonic intervals):<br>• **`1969 Room`** (`ROOM`) — Classic rectangular living-room resonances<br>• **`Tiled Chamber`** (`TILE`) — Bright, dense reflective bathroom/chamber ratios<br>• **`Stone Chapel`** (`CHAPEL`) — Open, choral consonant harmonic intervals<br>• **`Cistern`** (`CIST`) — Deep, cavernous subterranean spacing |
| **`FWD -> REV` / `REV -> FWD`** | Reverses playback & re-recording direction. |
| **`Speed: 1.00x` / `0.50x` / `2.00x`** | Switches tape playback speed (`1.00x`, half-speed octave down, or double-speed octave up). |
| **`Input: Line` / `Input: Mic`** | Switches between Line-In and the built-in microphone. |
| **`Mic Trim`** | App-local capture gain trim (`5%–150%`, default `40%`). |
| **`Clear Loop`** | Empties the current loop buffer. |

---

## Musical Tips & Recipes

- **Authentic 1969 Spoken-Word Experiment**: Switch input to `Mic`, press **`BTN2`**, and speak a 5–8 second sentence evenly. Leave defaults (`PASS 42%`, `ROOM 48%`, `RESO 62%`, `TONE +8%`, `1969 Room`) and let it cycle 20+ generations while bouncing to tape (`BTN2` hold).
- **Choral Ambient Pad from a Single Clap or Strum**: Pick **`Stone Chapel`** in the menu, set **`PASS`** to `70%`, **`ROOM`** to `75%`, **`RESO`** to `80%`, and **`TONE`** to `+25%`. Record a single acoustic guitar chord or handclap — within 8 generations it blooms into a lush stereo organ drone. Press **`BTN3`** to freeze it.
- **Modulating Room Chords**: Wait until **`GEN 8–12`** when the room tones take over, then slowly turn **`ROOM`** up or down while `rerec` is active to imprint a second chord on top of the first.

---

## Technical Notes & Building

- **Memory**: Uses 32-bit-aligned packed stereo Q2.14 frames (`4 B/frame` = `192 KB/s` at 48 kHz, unbiased stochastic rounding) in PSRAM (`8–10 s` hardware, `16 s` emulator) plus a ~28 KB stereo early-reflection/diffusion workspace and zero-RAM Gen-1 restore (`/gen1_loop.bin` or source tape span).
- **Build & Verify**:
  ```bash
  make TAPE_SDK=/path/to/tape_sdk verify
  ```
- **Browser Preview**: Drag and drop `sitting_in_a_room/` onto [tapp.b.edti.me](https://tapp.b.edti.me).
- **Install**: Copy `apps/sitting_in_a_room.tapp` into the `apps/` folder on your *tape!* SD card.
