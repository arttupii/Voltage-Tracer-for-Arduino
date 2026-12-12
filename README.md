# Voltage Tracer for Arduino

Long-term voltage logger for Arduino analog inputs, with digital state lanes for D2–D9 – a bit like a logic analyzer, but for voltages.
The Arduino runs a small binary-streaming sketch (included); all logic is in a Python desktop app.

![Voltage Tracer for Arduino](docs/screenshot.png)

## Features

- Connects automatically and shows live voltages of all inputs even when not recording
- Simulation mode (*Port → Simulation*) streams generated analog and digital signals, for trying out the UI without an Arduino
- Records all (or selected) analog inputs A0–A5
- Digital inputs D2–D9 as 0/1 lanes under the voltage plots (state changes only, optional internal pull-ups)
- Divider ratio `(R1 + R2) / R2` is calculated from the resistor values (`100k`, `4k7`, `1M`…) and the resulting input range and resolution (one ADC step) are shown
- Stacked per-channel plots on a shared, zoomable time axis (pyqtgraph, peak downsampling – fast with hours of data)
- Follow mode with a 1 s … 7 day window, or full-history view
- Cursor readout of all channels at the mouse position
- Continuous CSV logging (flushed while running) and reopening of saved logs
- ADC saturation indicator
- Dark (default) or light theme
- Finnish and English UI (defaults to the system language, switch under *View → Language*)
- Warns if the serial read thread crashes or the board stops sending data
- Settings (port, resistors, channels, language, CSV folder, view, window size) are remembered between sessions

## Setup

### 1. Arduino firmware

The shield needs its own firmware, **VoltageTracer** (see *Hardware* for why). Upload it once:

1. **Remove the shield** from the Arduino for the first upload. The board may still run a sketch that uses the
   default reference, which fights the shield's 3.3 V on AREF (R1 limits the current, but don't rely on it).
2. Install the [Arduino IDE](https://www.arduino.cc/en/software). No extra libraries are needed.
3. Open `firmware/VoltageTracer/VoltageTracer.ino`.
4. *Tools → Board* → **Arduino Uno** (or Nano; for an old Nano also *Processor → ATmega328P (Old Bootloader)*).
5. *Tools → Port* → the Arduino's port.
6. Click **Upload** and wait for *Done uploading*.
7. Optional check: *Tools → Serial Monitor*, **115200 baud** – after a reset the board prints `VoltageTracer 1`.
8. Close the Serial Monitor / Arduino IDE (they keep the port open) and attach the shield.

### 2. PC app

```bash
pip install -r requirements.txt
python voltage_tracer.py
```

## Usage

The app connects to the board on startup (and again when the port changes; ⟳ retries), checks for the `VoltageTracer 1` line and shows live values.
Pick the speed (default 1 000 000 baud), the sample interval and divider resistors R1/R2, then press **Start** to record. **Stop** ends the recording but keeps the connection.
Mouse wheel zooms time, drag pans, right-click opens the view menu.

## Notes

- Vref is fixed to ≈ 3.2 V (the shield's AREF through R1); see *Hardware*.
- The link speed sets the maximum sample rate. The board sends packets as fast as the link allows; each packet carries the
  current D2–D9 state and the latest A0–A5 values from the firmware's table. The ADC refreshes that table ≈ 1600 times
  per second, so at the fastest intervals consecutive analog values can repeat, while the digital inputs are sampled
  fresh for every packet:

  | Speed | Packets/s = max samples/s | Min interval |
  |---|---|---|
  | 115200 | ≈ 600 | 1.7 ms |
  | 250000 | ≈ 1300 | 0.8 ms |
  | 500000 | ≈ 2600 | 0.4 ms |
  | 1000000 | ≈ 5300 | 0.2 ms |
  | 2000000 | ≈ 10500 | 0.1 ms |

  The app keeps one frame per sample interval and shows the resulting CSV and RAM growth per hour next to it
  (e.g. 20 ms / 6 channels ≈ 17 MB CSV and 6 MB RAM, 1 ms ≈ 335 MB and 115 MB per hour).
- Timestamps come from the Arduino's `micros()` (4 µs) and are mapped to the PC clock (minimum-delay tracking, follows the resonator drift), so USB latency does not show in the data.
- D2–D9 use pin change interrupts: every change is timestamped with `micros()` (4 µs) in the interrupt and sent in its own
  packet before the next regular frame (up to 16 changes are queued while a packet is going out). Pulses shorter than the
  interrupt latency (a few µs) can be missed. If the inputs change faster than the link can report (queue full), the
  interrupts are switched off until the queue is half empty, so a fast signal cannot stall the ADC, the UART or the commands;
  the state is re-read when they come back on, so the lanes stay correct but edges in between are skipped. Good for servo PWM, IR remotes, slow UART (≤ 2400 baud) and handshakes – not for
  I²C/SPI.

## Protocol

After reset the board runs at **115200 baud**, prints `VoltageTracer 1` and waits for single-character commands:
`S` start streaming, `X` stop, `P` / `p` pull-ups on D2–D9 on / off, and `B` + speed to change the baud rate:
`B1` 115200, `B2` 250000, `B5` 500000, `BM` 1000000, `BD` 2000000. The board finishes sending at the old speed, switches, and prints
`VoltageTracer 1` again at the new speed; the app switches its port at the same time and waits for that line
(250k, 500k, 1M and 2M are exact from 16 MHz; 2M is the ATmega328P's maximum and needs a 16U2, CH340 or FTDI converter –
not a CP2102; a reset always returns to 115200).

While streaming the ADC converts A0–A5 round-robin without blocking, and 19-byte little-endian packets are written back to
back straight to the UART data register (no transmit interrupt per byte). D2–D9 changes are caught by pin change interrupts
and each gets its own packet with the time of the interrupt (up to 16 queued); regular frames carry the state of the newest
change already sent:

| Bytes | Field |
|---|---|
| 1 | `0xAA` sync |
| 4 | `micros()` |
| 12 | A0–A5, `uint16` 0–1023 (latest conversion of each) |
| 1 | D2–D9, D2 = bit 0 |
| 1 | XOR of the 17 bytes between sync and checksum |

`struct.unpack("<BI6HBB", packet)` decodes it. The ADC register ADMUX is always written with REFS1:0 = 00 (external AREF),
so the firmware can never connect AVcc to AREF.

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
supply. The readings are only right with the **VoltageTracer** firmware (external AREF), and the app only connects to
a board that identifies itself as `VoltageTracer 1`.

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
1797069779.588412,2026-12-12 12:02:59.588412,2.5000,4.1830
```

Digital inputs go to a second file next to it, `…_digital.csv`, one row per state change (plus the initial state at start):

```
# pullup=false pins=D2,D3,D4,D5,D6,D7,D8,D9
time_unix,local_time,pin,value
1797086804.653207,2026-12-12 16:46:44.653207,D2,1
```

*Open saved CSV…* loads both files.
