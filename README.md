# Voltage Tracer for Arduino

Long-term voltage logger for Arduino analog inputs – a bit like a logic analyzer, but for voltages.
The Arduino runs a minimal Firmata sketch (included); all logic is in a Python desktop app.

![Voltage Tracer for Arduino](docs/screenshot.png)

## Features

- Connects automatically and shows live voltages of all inputs even when not recording
- Records all (or selected) analog inputs A0–A5 / A0–A7 / A0–A15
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
   sketch that uses the default reference, which shorts AREF against the shield's 3.3 V.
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

- Vref is fixed to 3.3 V (the shield's AREF); see *Hardware*.
- The firmware samples every 20 ms (hard-coded), so the minimum sample interval is 20 ms. A longer interval keeps only part of the samples. At 20 ms with 6 channels: ≈ 16 MB CSV / 6 MB RAM per hour. Timestamps come from the host clock, so expect a few ms of USB jitter.
- Firmata reports 10-bit values regardless of the board's ADC resolution.

Settings are stored with QSettings: Windows registry `HKCU\Software\arttupii\VoltageTracer`, macOS `~/Library/Preferences/com.arttupii.VoltageTracer.plist`, Linux `~/.config/arttupii/VoltageTracer.conf`.

## Hardware

Arduino Uno shield: six input channels A0–A5, each with a voltage divider and a Zener clamp diode. Inputs on JP1, ground on JP2. Designed in Fusion Electronics, 2-layer board, 68.6 mm wide.

| Part | Value | Function |
|---|---|---|
| R3–R8 | 15 kΩ | divider top (R1 in the app) |
| R11–R16 | 1 kΩ | divider to GND (R2 in the app) |
| D3–D8 | 5.1 V Zener | ADC input clamp |
| AREF | 3.3 V | ADC reference (tied to the Uno's 3.3 V pin) |

Divider ratio (15k + 1k) / 1k = 16 → input range 0–52.8 V at Vref 3.3 V, resolution ≈ 52 mV.
The app's default R1/R2 match these values. With ¼ W resistors the top resistor limits the safe input to roughly 65 V.

**AREF is tied to 3.3 V.** The ATmega connects its own reference (AVcc or the internal 1.1 V) to the AREF pin whenever
the DEFAULT or INTERNAL reference is selected, which shorts it against the 3.3 V supply. Use the board only with
**VoltageTracerFirmata**, which selects `analogReference(EXTERNAL)` before the first `analogRead()`. The app checks the
firmware name on connect and does not start measuring with any other firmware (e.g. StandardFirmata / AnalogFirmata).

## CSV format

```
# vref=3.3 r1=15k r2=1k ratio=16 interval_ms=20
time_unix,local_time,A0_V,A1_V
1797069779.588,2026-12-12 12:02:59.588,2.5000,4.1830
```
