# Voltage Tracer for Arduino

Long-term voltage logger for Arduino analog inputs – a bit like a logic analyzer, but for voltages.
The Arduino runs the stock **AnalogFirmata** sketch; all logic is in a Python desktop app.

![Voltage Tracer for Arduino](docs/screenshot.png)

## Features

- Connects automatically and shows live voltages of all inputs even when not recording
- Records all (or selected) analog inputs A0–A5 / A0–A7 / A0–A15
- Selectable ADC reference voltage (Vref); divider ratio `(R1 + R2) / R2` is calculated from the resistor values (`100k`, `4k7`, `1M`…) and the resulting input range and resolution (one ADC step) are shown
- Stacked per-channel plots on a shared, zoomable time axis (pyqtgraph, peak downsampling – fast with hours of data)
- Follow mode with a 10 s … 7 day window, or full-history view
- Cursor readout of all channels at the mouse position
- Continuous CSV logging (flushed while running) and reopening of saved logs
- ADC saturation indicator
- Dark (default) or light theme
- Finnish and English UI (defaults to the system language, switch under *View → Language*)
- Warns if the serial read thread crashes or the board stops sending data
- Settings (port, board, Vref, resistors, channels, language, CSV folder, view, window size) are remembered between sessions

## Setup

1. Arduino IDE → **File → Examples → Firmata → AnalogFirmata** → upload.
   AnalogFirmata is recommended: StandardFirmata also pulls in Wire/I2C handling, and grounding A4/A5 (SDA/SCL) has been seen to stall it.
2. Install and run:

```bash
pip install -r requirements.txt
python voltage_tracer.py
```

## Usage

The app connects to the board on startup (and again when the port or board type changes; ⟳ retries) and shows live values.
Pick the sample interval, Vref and divider resistors R1/R2, then press **Start** to record. **Stop** ends the recording but keeps the connection.
Mouse wheel zooms time, drag pans, right-click opens the view menu.

## Notes

- **Vref is only used for scaling.** Firmata uses the board's default reference. On USB power the Uno's "5 V" is often 4.8–5.1 V – measure it and enter the real value.
  To use the internal 1.1 V or an external AREF, add `analogReference(...)` to the Firmata sketch's `setup()` – never feed a voltage into AREF before that.
- AnalogFirmata samples every 20 ms (hard-coded), so the minimum sample interval is 20 ms. A longer interval keeps only part of the samples. At 20 ms with 6 channels: ≈ 16 MB CSV / 6 MB RAM per hour. Timestamps come from the host clock, so expect a few ms of USB jitter.
- Firmata reports 10-bit values regardless of the board's ADC resolution.

Settings are stored with QSettings: Windows registry `HKCU\Software\arttupii\VoltageTracer`, macOS `~/Library/Preferences/com.arttupii.VoltageTracer.plist`, Linux `~/.config/arttupii/VoltageTracer.conf`.

## Hardware

Arduino Uno shield: six input channels A0–A5, each with a voltage divider and a Zener clamp diode. Inputs on JP1, ground on JP2. Designed in Fusion Electronics, 2-layer board, 68.6 mm wide.

| Part | Value | Function |
|---|---|---|
| R3–R8 | 15 kΩ | divider top (R1 in the app) |
| R11–R16 | 1.2 kΩ | divider to GND (R2 in the app) |
| D3–D8 | 5.1 V Zener | ADC input clamp |

Divider ratio (15k + 1.2k) / 1.2k = 13.5 → input range 0–67.5 V at Vref 5 V, resolution ≈ 66 mV.
The app's default R1/R2 match these values. With ¼ W resistors the top resistor limits the safe input to roughly 66 V.

| Schematic | PCB |
|---|---|
| ![Schematic](hardware/schematic.png) | ![PCB](hardware/pcb.png) |

- `hardware/jannitemittari_gerber.zip` – Gerber + drill files, ready to upload to a PCB manufacturer
- `hardware/gerber/` – the same files unzipped
- `hardware/assembly/` – BOM and pick-and-place

## CSV format

```
# vref=5.0 r1=100k r2=10k ratio=11 interval_ms=20
time_unix,local_time,A0_V,A1_V
1797069779.588,2026-12-12 12:02:59.588,2.5000,4.1830
```
