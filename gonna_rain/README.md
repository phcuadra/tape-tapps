# Gonna Rain — User Guide & Instructions

A standalone *tape!* instrument (`AppTypeStandalone`) modeled after Steve Reich's ***It's Gonna Rain* (1965)** (Parts I & II). Record a rhythmic vocal phrase or percussive loop — or load a take from your cassette — and play it back across **2 (Part I)** or **4 (Part II)** synchronized virtual Wollensak tape decks that gradually drift out of phase: sweeping from metallic comb-filtering (`0°–5°`), through slapback echo, into interlocking polyrhythmic canons (`45°`, `90°`, `120°`, `180°`, `270°`), and back to unison (`360°`).

---

## Quick Start

1. **Launch** **Gonna Rain** from the *tape!* apps switcher (hold **`BTN1`** on **`tape`** in the main menu).
2. **Capture a short rhythmic phrase** (ideally 1.5–4 seconds, up to 24 seconds supported):
   - Press **`BTN2`** (`rec`) to record from Mic or Line (live monitoring turns on automatically only while recording).
   - Press **`BTN2`** again (`done`) to close the loop — it starts playing in **exact `0.0°` unison** for Lap 1, then begins phasing automatically.
   - *Alternative*: Hold **`BTN3`** (`menu`) → **`Load Tape Take`** to pull a recording off your cassette (use **`Crop: 1.8s Tight`** in the menu to zoom into a single phrase!).
3. **Control the phasing**:
   - Press **`BTN3`** (`phase` / `lock`) to toggle between **`PHASING`** (continuous capstan drift) and **`LOCKED`** (locks the current rhythmic groove indefinitely with `0.000%` slip).
   - Select **`PHASE`** (`BTN4`/`BTN5`) and turn the **Encoder** to physically scrub Deck B like pressing your thumb against a reel flange — great for jumping straight to a favorite groove or flanging manually!
4. **Explore Part II (4-Voice Canon)**:
   - Hold **`BTN3`** (`menu`) → **`Decks: 2 (Part I)`** to switch to **`4 (Part II)`** for Reich's four-deck harmonic canon.
5. **Bounce your performance**:
   - Hold **`BTN2`** (`bounce`) to record the live stereo phasing performance directly onto free space on your *tape!* cassette.

---

## Reading the Screen

- **Top Status Bar**:
  - **State Pill**: `EMPTY`, `REC`, `UNISON` (Lap 1), `PHASING`, `DWELL` (Canon Dwell hold), `LOCKED`, `STOP`, or `LOADING`.
  - **Loop Info**: Shows `MAX Xs RAM` when empty, or cropped window duration + lap counter / bounce timer when loaded.
  - **Top-Right Readout**: Shows active head count (`2H` or `4H`) and exact live phase angle (`0.0° – 359.9°`).
- **Left Phase Dial**:
  - Circular compass showing the angular separation between Deck A (12 o'clock reference) and the drifting deck(s) (`I` for 2-deck Part I, `II` for 4-deck Part II).
- **Right Waveform Stage**:
  - Displays the active (or cropped) loop waveform with moving vertical playheads for all active decks (`2` or `4`), plus the `WOLLENSAK 1965` tape transport footer.
- **Bottom 4 Cards**: Live encoder parameters (`DRIFT`, `PHASE`, `SPREAD`, `TAPE`).

---

## Live Performance Parameters (`BTN4` / `BTN5` + Encoder)

| Parameter | Range | Default | What It Does |
| :--- | :---: | :---: | :--- |
| **`DRIFT`** | `0% – 100%` | `35%` | **Capstan speed slip rate** (active when `phase` is ON). Exponential scale: `5%` takes ~3 minutes per full cycle on a 2s loop (classic glacial flanging); `35%` takes ~33 seconds; `100%` produces rapid 25% reel-flange sweeps. At `0%`, decks stay locked. |
| **`PHASE`** | `0.0° – 360.0°` | `0.0°` | **Live angle readout & manual reel-flange scrub.** Mirrors the live phase lead between decks. Turning the encoder smoothly nudges Deck B (`1°` fine / `2.5°` fast steps) with natural reel inertia — works while both `PHASING` and `LOCKED`. |
| **`SPREAD`** | `0% – 100%` | `70%` | **Stereo panning width** across heads. At `0%`, all heads sum in mono center (maximum metallic comb-filter cancellation near `0°`); at `100%`, 2 heads pan hard L/R and 4 heads fan across `[-100%, -45%, +45%, +100%]`. |
| **`TAPE`** | `0% – 100%` | `28%` | **Analog Wollensak 1965 tape color.** `0%` is completely transparent with zero wow/flutter. Higher values add independent per-deck capstan micro-wow/flutter (`±0.29 ms` max), a warm `125 Hz` playback head bump, gentle oxide HF smoothing (`19 kHz → 7.1 kHz`), and soft saturation drive. |

---

## Button Controls & Volume Overlay

| Control | Action |
| :--- | :--- |
| **`BTN1` Press** | Play / Stop reels |
| **`BTN1` Hold** | Open **Volume Overlay** (`out` @ `15%` default, `fx send`, `in`, `mic trim`) |
| **`BTN2` Press** | Start recording loop / Stop & begin Lap 1 in `0.0°` unison |
| **`BTN2` Hold** | Start / Stop **Bounce-to-Tape** (records pre-trim unity stereo to cassette) |
| **`BTN3` Press** | Toggle **`phase`** (`PHASING`) ↔ **`lock`** (`LOCKED` at exact current angle) |
| **`BTN3` Hold** | Open **`GONNA RAIN`** App Menu |
| **`BTN4` / `BTN5` Press** | Select previous / next parameter card (`DRIFT`, `PHASE`, `SPREAD`, `TAPE`) |
| **`BTN4` / `BTN5` Hold** | Open *tape!* System Main Menu |
| **Encoder** | Adjust selected parameter (or scrub reel flange on `PHASE`) |

---

## App Menu (`BTN3` Hold)

| Menu Item | What It Does |
| :--- | :--- |
| **`Load Tape Take`** | Load any recorded take from your *tape!* cassette into the loop buffer. |
| **`Re-Align Unison (0 deg)`** | Smoothly servos all decks back into exact `0.0°` unison. |
| **`Snap Nearest Canon`** | Snaps the phase cleanly to the nearest `45°` rational groove (`0°, 45°, 90°, 135°, 180°, ...`). |
| **`Jump Phase: +90 deg`** | Instantly steps phase forward by a quarter-loop (`+90°`). |
| **`Decks: 2 (Part I)` / `4 (Part II)`** | Switches between 2-head phasing (`0, φ`) and 4-head harmonic canon (`0, φ, 2φ, 3φ`). |
| **`Motion: Continuous` / `Canon Dwell`** | `Continuous` drifts steadily; `Canon Dwell` (*Piano Phase* mode) pauses for 2 full loops at every `45°` canon lock before drifting onward. |
| **`Crop: Full / 1/2 / 1/4 / 1.8s Tight`** | Non-destructively crops the active loop window with seamless crossfaded splices. |
| **`Direction: FWD -> REV` / `REV -> FWD`** | Reverses playback direction on all decks. |
| **`Speed: 1.00x` / `0.50x` / `2.00x`** | Shifts playback pitch/tempo across all decks together. |
| **`Input: Line` / `Input: Mic`** | Switches between Line-In and the built-in microphone. |
| **`Mic Trim`** | App-local capture gain trim (`5%–150%`, default `40%`). |
| **`Clear Loop`** | Empties the current loop buffer. |

---

## Musical Tips & Recipes

- **Classic *It's Gonna Rain* Vocal Loop**: Record yourself saying a punchy 1.5–2 s spoken phrase (or load a longer take and pick **`Crop: 1.8s Tight`**). Set **`DRIFT`** to `12–20%`, **`SPREAD`** to `85%`, **`TAPE`** to `35%`, and let the phrase slowly split from metallic flanging into stereo call-and-response.
- ***Piano Phase* Stepping Grooves**: Record an 8- or 12-note melodic ostinato, open the menu (`BTN3` hold) and set **`Motion: Canon Dwell`**. Every `45°` alignment will hold steady for two bars so you can hear the interlocking pattern before it slips to the next one.
- **4-Deck Harmonic Swarm (Part II)**: Switch to **`Decks: 4 (Part II)`**, set **`SPREAD`** to `100%`, and use **`Jump Phase: +90 deg`** or **`PHASE`** scrub to explore 4-voice canons (`90°`) and antiphonal double-unison hockets (`180°`).

---

## Technical Notes & Building

- **Engine**: Non-destructive shared PSRAM loop buffer with wrapped 4-point Hermite cubic interpolation (`> 108 dB` comb-nulling accuracy) and drift-free `(int32_t + float)` sample-domain phase tracking.
- **Build & Verify**:
  ```bash
  make TAPE_SDK=/path/to/tape_sdk verify
  ```
- **Browser Preview**: Drag and drop `gonna_rain/` onto [tapp.b.edti.me](https://tapp.b.edti.me).
- **Install**: Copy `apps/gonna_rain.tapp` into the `apps/` folder on your *tape!* SD card.
