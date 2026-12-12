# Voltage Tracer for Arduino

Long-term voltage logger for Arduino analog inputs, with digital state lanes for D2–D9 – a bit like a logic analyzer, but for voltages.
The Arduino runs a minimal Firmata sketch (included); all logic is in a Python desktop app.

![Voltage Tracer for Arduino](docs/screenshot.png)

## Features

- Connects automatically and shows live voltages of all inputs even when not recording
- Records all (or selected) analog inputs A0–A5 / A0–A7 / A0–A15
- Digital inputs D2–D9 as 0/1 lanes under the voltage plots (state changes only, optional internal pull-ups)
- Divider ratio `(R1 + R2) / R2` is calculated from the resistor values (`100k`, `4k7`, `1M`…) and the resulting input range and resolution (one ADC step) are shown
- Stacked per-channel plots on a shared, zoomable time axis (pyqtgraph, peak downsampling – fast with hours of data)
- Follow mode with a 10 s … 7 day window, or full-history view
- Cursor readout of all channels at the mouse position
- Continuous CSV logging (flushed while running) and reopening of saved logs
- ADC saturation indicator
- Dark (default) or light theme
- Finnish and English UI (defaults to the system language, switch under *View → Language*)
- Warns if the serial read thread crashes or the board stops sending data
- Settings (port, board, resistors, channels, language, CSV folder, view, window size) are remembered between sessions

## Setup

### 1. Arduino firmware

The shield needs its own firmware, **VoltageTracerFirmata** (see *Hardware* for why). Upload it once:

1. **Remove the shield** from the Arduino for the first upload. The board may still run StandardFirmata or another
   sketch that uses the default reference, which fights the shield's 3.3 V on AREF (R1 limits the current, but don't rely on it).
2. Install the [Arduino IDE](https://www.arduino.cc/en/software).
3. *Tools → Manage Libraries…* → search **Firmata** → *Install*.
4. Open `firmware/VoltageTracerFirmata/VoltageTracerFirmata.ino`.
5. *Tools → Board* → **Arduino Uno** (or Nano; for an old Nano also *Processor → ATmega328P (Old Bootloader)*).
6. *Tools → Port* → the Arduino's port.
7. Click **Upload** and wait for *Done uploading*.
8. Close the Arduino IDE (it keeps the serial port open) and attach the shield.

The sketch is AnalogFirmata with `analogReference(EXTERNAL)` set before the first measurement and a fixed firmware name.
The app reads that name on connect and does not start measuring with any other firmware.

### 2. PC app

```bash
pip install -r requirements.txt
python voltage_tracer.py
```

## Usage

The app connects to the board on startup (and again when the port or board type changes; ⟳ retries) and shows live values.
Pick the sample interval and divider resistors R1/R2, then press **Start** to record. **Stop** ends the recording but keeps the connection.
Mouse wheel zooms time, drag pans, right-click opens the view menu.

## Notes

- Vref is fixed to ≈ 3.2 V (the shield's AREF through R1); see *Hardware*.
- The firmware samples every 20 ms (hard-coded), so the minimum sample interval is 20 ms. A longer interval keeps only part of the samples. At 20 ms with 6 channels: ≈ 16 MB CSV / 6 MB RAM per hour. Timestamps come from the host clock, so expect a few ms of USB jitter.
- Firmata reports 10-bit values regardless of the board's ADC resolution.
- Digital inputs are checked on every firmware loop pass (also between the six ADC conversions), so edges are seen within ~0.1–0.2 ms,
  but they are timestamped on the PC: expect a few ms of USB jitter. Pulses shorter than ~0.2 ms can be missed, and the serial link carries
  at most ~1500 state changes per second in total. Good for relays, enables, buttons and slow handshakes – not for decoding UART/I²C/SPI.

Settings are stored with QSettings: Windows registry `HKCU\Software\arttupii\VoltageTracer`, macOS `~/Library/Preferences/com.arttupii.VoltageTracer.plist`, Linux `~/.config/arttupii/VoltageTracer.conf`.

## Hardware

Arduino Uno shield: six analog input channels A0–A5, each with a voltage divider and a Zener clamp diode, plus eight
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
| JP3 | D2–D9 | digital inputs, straight to the ATmega pins (0–5 V only) |

**Reference:** AREF gets the Uno's 3.3 V through R1. The AREF pin has an internal resistance of about 32 kΩ to ground, so
the actual reference is ≈ 3.3 V × 32k / 33k ≈ **3.2 V**; the app uses this value. R1 also limits the current if a sketch
selects the DEFAULT (AVcc) or INTERNAL reference, which would otherwise short the ATmega's own reference against the 3.3 V
supply. The readings are only right with **VoltageTracerFirmata** (`analogReference(EXTERNAL)`), and the app does not start
measuring with any other firmware.

Divider ratio (15k + 1k) / 1k = 16 → input range 0–51.2 V, resolution ≈ 50 mV.
The app's default divider values match these parts. With ¼ W resistors the top resistor limits the safe input to roughly 65 V.

- `hardware/jannitemittari_gerber.zip` – Gerber + drill files, ready to upload to a PCB manufacturer
- `hardware/gerber/` – the same files unzipped
- `hardware/assembly/` – BOM and pick-and-place

## CSV format

Voltages:

```
# vref=3.2 r1=15k r2=1k ratio=16 interval_ms=20
time_unix,local_time,A0_V,A1_V
1797069779.588,2026-12-12 12:02:59.588,2.5000,4.1830
```

Digital inputs go to a second file next to it, `…_digital.csv`, one row per state change (plus the initial state at start):

```
# pullup=false pins=D2,D3,D4,D5,D6,D7,D8,D9
time_unix,local_time,pin,value
1797086804.653,2026-12-12 16:46:44.653,D2,1
```

*Open saved CSV…* loads both files.
