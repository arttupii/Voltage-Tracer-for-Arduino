# Voltage Tracer for Arduino

Long-term voltage logger for Arduino analog inputs, with digital state lanes for D2–D9 – a bit like a logic analyzer, but for voltages.
Runs on an **Arduino UNO R4 Minima** with a small binary-streaming sketch (included); all logic is in a Python desktop app.
The earlier UNO R3 version is kept in the branch [`uno-r3`](../../tree/uno-r3) but is no longer maintained.

![Voltage Tracer for Arduino](docs/screenshot.png)

## Features

- Connects automatically and shows live voltages of all inputs even when not recording
- Simulation mode (*Port → Simulation*) streams generated analog and digital signals, for trying out the UI without an Arduino
- Records all (or selected) analog inputs A0–A5, 14-bit
- Per input: *Rec* chooses what is recorded, *Show* hides or shows the lane – also while recording, without affecting what is saved
- Digital inputs D2–D9 as 0/1 lanes under the voltage plots (state changes only, optional internal pull-ups)
- Divider ratio `(R1 + R2) / R2` is calculated from the resistor values (`100k`, `4k7`, `1M`…) and the resulting input range and resolution (one ADC step) are shown
- Stacked per-channel plots on a shared, zoomable time axis (pyqtgraph, peak downsampling – fast with hours of data)
- Follow mode with a 1 s … 7 day window, or full-history view
- Cursor readout of all channels at the mouse position
- Y axis of the analog lanes: automatic, full measuring range, or your own min–max for all lanes
- Comments on the timeline: *Add comment…* (Ctrl+K) at the newest data while recording, or double-click a lane at any point; double-click a comment to edit it (empty text deletes)
- Optional full clock time (HH:MM:SS.sss) on the X axis
- Two draggable cursors (C1, C2): time of each, Δt and 1/Δt, and every visible channel's value at both with the difference
- Trigger: rising or falling edge of an analog input (at a set level) or a digital input. *Start* arms it; recording keeps the chosen pre-trigger time before the edge and can stop by itself after a set time. The trigger moment is marked in the plots
- Continuous CSV logging (flushed while running) and reopening of saved logs
- ADC saturation indicator
- Plot screenshot to PNG (output folder) and clipboard – button under *View* or Ctrl+Shift+S
- Side panel sections can be collapsed from their titles; the state is remembered
- Dark (default) or light theme
- Multilingual UI, see [Languages](#languages)
- Warns if the serial read thread crashes or the board stops sending data
- Settings (port, resistors, channels, language, CSV folder, view, window size) are remembered between sessions

## Languages

| Language | File | Notes |
|---|---|---|
| Finnish (Suomi) | `lang/fi.json` | Base language |
| Savo | `lang/savo.json` | Humorous Savo dialect |
| Kainuu | `lang/kainuu.json` | Humorous Kainuu dialect |
| English | `lang/en.json` | |
| Swedish (Svenska) | `lang/sv.json` | |

The app starts in English; switch under *View → Language* (the choice is remembered).
Each language is a JSON file in `lang/` – add a file to add a language, missing texts fall back to Finnish.

## Download

Ready-built apps are on the [Releases](https://github.com/arttupii/Voltage-Tracer-for-Arduino/releases) page; no Python needed.
They are not code-signed, so the first start shows a warning:

- **Windows** – `VoltageTracer-Windows.exe`. SmartScreen: *More info → Run anyway*.
- **macOS** (Apple Silicon) – `VoltageTracer-macOS.zip`, unzip and open `VoltageTracer.app`. If macOS blocks it:
  *System Settings → Privacy & Security → Open Anyway*.
- **Linux** (x86-64) – `VoltageTracer-Linux.tar.gz`, unpack and run `./VoltageTracer`. Needs the Qt xcb libraries
  (on Ubuntu/Debian `sudo apt install libxcb-cursor0`) and serial port access (`sudo usermod -aG dialout $USER`, then log in again).

The apps are built by GitHub Actions (`.github/workflows/build.yml`) when a version tag such as `v1.0` is pushed.

## Setup

### 1. Arduino firmware

The shield needs its own firmware, **VoltageTracer** (see *Hardware* for why). Upload it once:

1. Install the [Arduino IDE](https://www.arduino.cc/en/software) and, in *Tools → Board → Boards Manager*, the
   **Arduino UNO R4 Boards** package. No extra libraries are needed.
2. Open `firmware/VoltageTracer/VoltageTracer.ino`.
3. *Tools → Board* → **Arduino UNO R4 Minima**, *Tools → Port* → the board's port.
4. Click **Upload** and wait for *Done uploading*.
5. Optional check: *Tools → Serial Monitor*, send `?` – the board answers `VoltageTracer 2 R4 14`.
6. Close the Serial Monitor / Arduino IDE (they keep the port open).

### 2. PC app

```bash
pip install -r requirements.txt
python voltage_tracer.py
```

## Usage

The app connects to the board on startup (and again when the port changes; ⟳ retries), checks for the
`VoltageTracer 2 R4 14` line and shows live values.
Pick the sample interval and divider resistors R1/R2, then press **Start** to record. **Stop** ends the recording but keeps the connection.
Mouse wheel zooms time, drag pans, right-click opens the view menu.

## Notes

- Vref is fixed to ≈ 3.58 V; see *Hardware*.
- The ADC scans A0–A5 continuously in hardware (14 bits) and the firmware sends a frame with the latest results at most
  every 100 µs (10 000 frames/s over native USB), so the minimum sample interval is 0.1 ms.
- The app keeps one frame per sample interval and shows the resulting CSV and RAM growth per hour next to it
  (e.g. 20 ms / 6 channels ≈ 17 MB CSV and 6 MB RAM, 1 ms ≈ 335 MB and 115 MB per hour).
- Timestamps come from the Arduino's `micros()` and are mapped to the PC clock (minimum-delay tracking, follows the clock
  drift), so USB latency does not show in the data.
- D2–D9: on the UNO R4 Minima only D2, D3 and D8 have external interrupts, so the firmware polls the port input registers
  on every loop pass; a change is timestamped with `micros()` (1 µs) and sent in its own packet before the next regular frame
  (up to 64 changes are queued while the USB buffer is full). Good for servo PWM, IR remotes, slow UART and handshakes – not
  for I²C/SPI.

## Protocol

USB serial (the baud rate is ignored). Single-character commands: `?` prints the id line `VoltageTracer 2 R4 14`
(protocol 2, board, ADC bits), `S` start streaming, `X` stop, `P` / `p` pull-ups on D2–D9 on / off.

While streaming, 19-byte little-endian packets are sent – regular frames and one packet per digital change:

| Bytes | Field |
|---|---|
| 1 | `0xAA` sync |
| 4 | `micros()` |
| 12 | A0–A5, `uint16` 0–16383 |
| 1 | D2–D9, D2 = bit 0 |
| 1 | XOR of the 17 bytes between sync and checksum |

`struct.unpack("<BI6HBB", packet)` decodes it. The firmware always uses the external AREF (VREFH0).

## Hardware

Arduino UNO R4 Minima shield: six analog input channels A0–A5, each with a voltage divider and a Zener clamp diode, plus eight
digital inputs D2–D9. Analog inputs on JP1, digital inputs on JP3, ground on JP2 and JP4. Designed in Fusion Electronics,
2-layer board, 68.6 mm wide.

| Schematic | PCB |
|---|---|
| ![Schematic](hardware/schematic.png) | ![PCB](hardware/pcb.png) |

| Part | Value | Function |
|---|---|---|
| R3–R8 | 15 kΩ | divider top (R1 in the app) |
| R11–R16 | 1 kΩ | divider to GND (R2 in the app) |
| D3–D8 | 5.1 V Zener | ADC input clamp |
| R1 | 1 kΩ | 3.3 V → AREF, short-circuit protection |
| JP3 | D2–D9 | digital inputs, straight to the microcontroller pins (0–5 V only) |

**Reference:** AREF gets the board's 3.3 V through R1 (1 kΩ), and the UNO R4 Minima itself has a 5.1 kΩ resistor from
AREF to 5 V (and a 1 µF capacitor on VREFH0), so AREF settles at (3.3 V / 1k + 5 V / 5.1k) / (1/1k + 1/5.1k) ≈ **3.58 V**.
Divider 16 → input range 0–57.3 V, resolution ≈ 3.5 mV (14 bits). About 0.3 mA flows from the board's 5 V into the
shield's 3.3 V line through these resistors.

The app uses this value. The readings are only right with the **VoltageTracer** firmware (external AREF), and the app
only connects to a board that identifies itself as `VoltageTracer 2 R4 14`.
The app's default divider values match these parts. With ¼ W resistors the top resistor limits the safe input to roughly 65 V.

- `hardware/jannitemittari_gerber.zip` – Gerber + drill files, ready to upload to a PCB manufacturer
- `hardware/gerber/` – the same files unzipped
- `hardware/assembly/` – BOM and pick-and-place

## Case

3D-printable two-part case (box and lid) for the UNO R4 Minima with the shield, outer size about
78 × 63 × 35 mm, with openings for the board's connectors and posts for the shield's mounting holes:
[`case/case_box.stl`](case/case_box.stl) and [`case/case_lid.stl`](case/case_lid.stl).

![Case](case/case.png)

## CSV format

Voltages:

```
# vref=3.579 r1=15k r2=1k ratio=16 interval_ms=20
time_unix,local_time,A0_V,A1_V
1797069779.588412,2026-12-12 12:02:59.588412,2.5000,4.1830
```

With a trigger the first line also has `trigger=A4 edge=rising level_V=30 trigger_time=… pre_s=0.5 post_s=1.5`.

Digital inputs go to a second file next to it, `…_digital.csv`, one row per state change (plus the initial state at start):

```
# pullup=false pins=D2,D3,D4,D5,D6,D7,D8,D9
time_unix,local_time,pin,value
1797086804.653207,2026-12-12 16:46:44.653207,D2,1
```

Comments go to `…_comments.csv`, rewritten whenever a comment is added, edited or deleted (also for an opened recording):

```
time_unix,local_time,comment
1797350727.081407,2026-12-15 18:05:27.081407,Motor starts
```

*Open saved CSV…* loads all three files.
