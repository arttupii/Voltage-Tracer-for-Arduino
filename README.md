# Voltage Tracer for Arduino

Long-term voltage logger for Arduino analog inputs – a bit like a logic analyzer, but for voltages.
The Arduino runs the stock **AnalogFirmata** sketch; all logic is in a Python desktop app.

## Features

- Records all (or selected) analog inputs A0–A5 / A0–A7 / A0–A15
- Selectable ADC reference voltage (Vref) and a common divider ratio `(R1 + R2) / R2`
- Stacked per-channel plots on a shared, zoomable time axis (pyqtgraph, peak downsampling – fast with hours of data)
- Follow mode with a 10 s … 7 day window, or full-history view
- Cursor readout of all channels at the mouse position
- Continuous CSV logging (flushed while running) and reopening of saved logs
- ADC saturation indicator
- Warns if the serial read thread crashes or the board stops sending data
- Settings (port, board, Vref, ratio, channels, CSV folder, view, window size) are remembered between sessions

## Setup

1. Arduino IDE → **File → Examples → Firmata → AnalogFirmata** → upload.
   AnalogFirmata is recommended: StandardFirmata also pulls in Wire/I2C handling, and grounding A4/A5 (SDA/SCL) has been seen to stall it.
2. Install and run:

```bash
pip install -r requirements.txt
python voltage_tracer.py
```

## Usage

Pick the port (or *Automaattinen*), board type, sample interval, Vref and divider ratio, then press **Aloita**.
Mouse wheel zooms time, drag pans, right-click opens the view menu.

## Notes

- **Vref is only used for scaling.** Firmata uses the board's default reference. On USB power the Uno's "5 V" is often 4.8–5.1 V – measure it and enter the real value.
  To use the internal 1.1 V or an external AREF, add `analogReference(...)` to the Firmata sketch's `setup()` – never feed a voltage into AREF before that.
- Practical minimum sample interval is ~10 ms for six channels (Firmata at 57600 baud). Timestamps come from the host clock, so expect a few ms of USB jitter.
- Firmata reports 10-bit values regardless of the board's ADC resolution.

Settings are stored with QSettings: Windows registry `HKCU\Software\arttupii\VoltageTracer`, macOS `~/Library/Preferences/com.arttupii.VoltageTracer.plist`, Linux `~/.config/arttupii/VoltageTracer.conf`.

## CSV format

```
# vref=5.0 ratio=11.0 interval_ms=20
time_unix,local_time,A0_V,A1_V
1797069779.588,2026-12-12 12:02:59.588,2.5000,4.1830
```
