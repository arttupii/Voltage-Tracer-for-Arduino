#!/usr/bin/env python3
"""
Voltage Tracer for Arduino – logs Arduino analog inputs and plots them on a timeline.

Arduino:  firmware/VoltageTracer – upload with the Arduino IDE (see README)
Install:  pip install -r requirements.txt
Run:      python voltage_tracer.py

Plot mouse controls: wheel = zoom time, drag = pan, right click = view menu.
The cursor line shows all channel values in the status bar.
UI language: Finnish / English (View → Language).
"""
import csv
import struct
import json
import signal
import datetime as dt
import sys
import threading
import time
import traceback
from functools import reduce
from operator import xor
from pathlib import Path

import numpy as np
import pyqtgraph as pg
import serial
import serial.tools.list_ports
from PySide6 import QtCore, QtGui, QtWidgets

WINDOWS = [("1 s", 1), ("10 s", 10), ("1 min", 60), ("10 min", 600), ("1 h", 3600),
           ("6 h", 6 * 3600), ("24 h", 24 * 3600), ("7 d", 7 * 24 * 3600)]

LANGUAGES = {"fi": "Suomi", "savo": "Savo", "en": "English"}
LANG = "fi"

STRINGS = {
    "conn": ("Yhteys", "Connection"),
    "refresh_tip": ("Päivitä porttilista ja yhdistä uudelleen", "Refresh port list and reconnect"),
    "connecting": ("Yhdistetään {port}…", "Connecting {port}…"),
    "connected": ("Yhdistetty: {port}", "Connected: {port}"),
    "not_connected": ("Ei yhteyttä – ⟳ yrittää uudelleen", "Not connected – ⟳ retries"),
    "port": ("Portti", "Port"),
    "auto": ("Automaattinen", "Automatic"),
    "sim": ("Simulaatio (ei Arduinoa)", "Simulation (no Arduino)"),
    "sim_connected": ("Simuloitu data", "Simulated data"),
    "interval": ("Näyteväli", "Sample interval"),
    "interval_tip": ("Tallennusväli. Arduino lähettää paketteja niin nopeasti kuin yhteys sallii;\n"
                     "ohjelma tallentaa niistä yhden tämän välein. Pienin väli riippuu nopeudesta.\n"
                     "Arduino lähettää kehyksiä enintään 10 000/s.",
                     "Recording interval. The Arduino sends packets as fast as the link allows;\n"
                     "the app keeps one of them per interval. The minimum depends on the speed.\n"
                     "The Arduino sends up to 10 000 frames/s."),
    "ratio": ("Muuntosuhde", "Divider ratio"),
    "interval_info": ("{rate} näytettä/s · CSV ≈ {csv} · RAM ≈ {ram} / h",
                      "{rate} samples/s · CSV ≈ {csv} · RAM ≈ {ram} / h"),
    "r1": ("R1 (ylä)", "R1 (top)"),
    "r2": ("R2 (maahan)", "R2 (to GND)"),
    "r_tip": ("Vastuksen arvo ohmeina, esim. 100k, 4k7, 4.7k, 1M, 220.\n"
              "Jätä R1 tyhjäksi, jos jakajaa ei ole.",
              "Resistor value in ohms, e.g. 100k, 4k7, 4.7k, 1M, 220.\n"
              "Leave R1 empty if there is no divider."),
    "range": ("Mittausalue", "Input range"),
    "resolution": ("Tarkkuus", "Resolution"),
    "resolution_tip": ("Yhden ADC-askeleen jännite: mittausalue / 16383 (14 bittiä).\n"
                       "Ei sisällä vastusten toleranssia eikä Vrefin virhettä.",
                       "Voltage of one ADC step: input range / 16383 (14 bits).\n"
                       "Does not include resistor tolerance or Vref error."),
    "r_invalid": ("Vastusarvo ei kelpaa.", "Invalid resistor value."),
    "ratio_tip": ("Jännitteenjakajan muuntosuhde = (R1 + R2) / R2\n"
                  "R1 = ylävastus, R2 = vastus maahan.\nEsim. 15k / 1k → 16",
                  "Voltage divider ratio = (R1 + R2) / R2\n"
                  "R1 = top resistor, R2 = resistor to ground.\ne.g. 15k / 1k → 16"),
    "channels": ("Kanavat", "Channels"),
    "input": ("Tulo", "Input"),
    "now": ("Nyt", "Now"),
    "recording": ("Tallennus", "Recording"),
    "save_csv": ("Tallenna CSV-tiedostoon", "Save to CSV file"),
    "folder": ("Kansio", "Folder"),
    "folder_dlg": ("Tallennuskansio", "Output folder"),
    "start": ("▶ Aloita", "▶ Start"),
    "stop": ("■ Pysäytä", "■ Stop"),
    "open_csv": ("Avaa tallennettu CSV…", "Open saved CSV…"),
    "open_dlg": ("Avaa mittaus", "Open recording"),
    "view": ("Näkymä", "View"),
    "follow": ("Seuraa uusinta", "Follow latest"),
    "window": ("Ikkuna", "Window"),
    "yauto": ("Y-akseli automaattisesti", "Auto-scale Y axis"),
    "all": ("Koko historia", "Full history"),
    "screenshot": ("Kuvakaappaus kuvaajista", "Screenshot of the plots"),
    "screenshot_tip": ("Tallentaa kuvaajat PNG-kuvana tallennuskansioon ja kopioi kuvan leikepöydälle (Ctrl+Shift+S).",
                       "Saves the plots as a PNG to the output folder and copies the image to the clipboard (Ctrl+Shift+S)."),
    "screenshot_file": ("kuvaaja", "plot"),
    "screenshot_saved": ("Kuva tallennettu ja kopioitu leikepöydälle: {path}",
                         "Image saved and copied to the clipboard: {path}"),
    "language": ("Kieli", "Language"),
    "digital": ("Digitaali", "Digital"),
    "pullup": ("Ylösvetovastukset", "Pull-ups"),
    "pullup_tip": ("Kytkee mikrokontrollerin sisäiset ylösvetovastukset tuloihin D2–D9.\n"
                   "Pitää kytkemättömät tulot ykkösenä eikä kohinana.",
                   "Enables the microcontroller's internal pull-ups on D2–D9.\n"
                   "Keeps unconnected inputs at 1 instead of floating."),
    "vref_lbl": ("{v:.2f} V (AREF, ulkoinen)", "{v:.2f} V (AREF, external)"),
    "vref_tip2": ("Shieldillä AREF saa 3,3 V:n 1 kΩ:n vastuksen (R1) kautta, ja UNO R4 Miniman\n"
                  "oma 5,1 kΩ vetää AREFia 5 V:iin: (3,3/1k + 5/5,1k) / (1/1k + 1/5,1k) ≈ 3,58 V.\n"
                  "VoltageTracer-firmware käyttää aina ulkoista AREF-referenssiä.",
                  "On the shield AREF gets 3.3 V through a 1 kΩ resistor (R1), and the UNO R4 Minima's\n"
                  "own 5.1 kΩ pulls AREF to 5 V: (3.3/1k + 5/5.1k) / (1/1k + 1/5.1k) ≈ 3.58 V.\n"
                  "The VoltageTracer firmware always uses the external AREF."),
    "wrong_fw": ("VoltageTracer-firmwarea ei löytynyt ({port}). Lataa firmware/VoltageTracer "
                 "Arduino IDE:llä (README).",
                 "VoltageTracer firmware not found ({port}). Upload firmware/VoltageTracer "
                 "with the Arduino IDE (README)."),
    "unknown_fw": ("tuntematon firmware", "unknown firmware"),
    "dark": ("Tumma teema", "Dark theme"),
    "error": ("Virhe", "Error"),
    "no_channels": ("Valitse vähintään yksi kanava.", "Select at least one channel."),
    "conn_failed": ("Yhteys epäonnistui ({port}):\n{e}\n\nOnko Arduino kytketty "
                    "ja onko portti vapaa (esim. Serial Monitor kiinni)?",
                    "Connection failed ({port}):\n{e}\n\nIs the Arduino connected "
                    "and is the port free (e.g. Serial Monitor closed)?"),
    "csv_failed": ("CSV-tiedostoa ei voitu luoda:\n{e}", "Could not create CSV file:\n{e}"),
    "read_failed": ("Tiedoston luku epäonnistui:\n{e}", "Could not read file:\n{e}"),
    "saved": ("Tallennettu: {path}", "Saved: {path}"),
    "saving": ("Tallennetaan: {path}", "Recording to: {path}"),
    "thread_dead": ("Lukusäie kaatui – data ei päivity. Pysäytä ja aloita uudelleen.",
                    "Read thread crashed – data is not updating. Stop and start again."),
    "thread_silent": ("Lukusäie pysähtyi ilman virheilmoitusta.",
                      "Read thread stopped without an error message."),
    "read_error": ("Lukuvirhe", "Read error"),
    "no_data": ("Ei dataa Arduinolta {s:.0f} s", "No data from Arduino for {s:.0f} s"),
    "date_fmt": ("%d.%m.%Y %H:%M:%S.%f", "%Y-%m-%d %H:%M:%S.%f"),
    "default_dir": ("jannitelogi", "voltage_logs"),
}


def parse_ohms(text):
    """'100k', '4k7', '4.7k', '1M', '220', '220R', '' -> ohmit (float) tai None (tyhjä).
    Virheellinen arvo -> ValueError."""
    t = text.strip().replace(",", ".").replace(" ", "").replace("Ω", "").lower()
    if t.endswith("ohm"):
        t = t[:-3]
    if not t:
        return None
    mult = {"r": 1, "k": 1e3, "m": 1e6}
    for ch, m in mult.items():
        if ch in t:
            a, _, b = t.partition(ch)
            if b and not b.isdigit():
                raise ValueError(text)
            value = float(f"{a or 0}.{b}" if b else a) * m
            break
    else:
        value = float(t)
    if value < 0:
        raise ValueError(text)
    return value


def divider_ratio(r1, r2):
    """(R1 + R2) / R2. Ei jakajaa (R1 tyhjä/0) -> 1."""
    if not r1:
        return 1.0
    if not r2:
        raise ValueError("R2")
    return (r1 + r2) / r2


# Savon murre: puuttuvat avaimet tulevat yleiskielestä
SAVO = {
    "conn": "Yhteys, jos sattuu olemaan",
    "refresh_tip": "Kahtoo portit uuvestaan ja yrittää yhistää. Mittään ee luvata.",
    "connecting": "Yhistellään {port}… kahvit kerkiää keittyä",
    "connected": "Yhistetty: {port} – no niin, siinähän se",
    "not_connected": "Ee yhteyttä – ⟳ yrittää uuvestaan, ku ee se eka kerralla kuitenkaan",
    "auto": "Ihtestään",
    "sim": "Simulaatio (Arduino on lomalla)",
    "sim_connected": "Simuloetua dataa – ihan yhtä hyvvee ku oekee, melekeen",
    "interval": "Näytteiven väli",
    "interval_tip": "Tallennusväli. Arduino lähettää paketteja niin äkkiä ku yhteys antaa myöten;\n"
                    "ohjelma ottaa niistä talteen yhen tämän välein, loput männöö menojaan.\n"
                    "Arduino lähettää kehyksiä korkeentaan 10 000/s, eikä se siitä hikkoile.",
    "ratio": "Muuntosuhe",
    "r1": "R1 (ylähän)",
    "r2": "R2 (maahan)",
    "r_tip": "Vastuksen arvo ohmeina, vaekka 100k, 4k7, 4.7k, 1M, 220.\n"
             "Jätä R1 tyhjäks, jos jakajoo ee oo. Kyllä se siitä tietää.",
    "range": "Mittausalue",
    "resolution": "Tarkkuus, suunnilleen",
    "resolution_tip": "Yhen ADC-askeleen jännite: mittausalue / 16383 (14 bittiä).\n"
                      "Vastusten toleranssit ja Vrefin heitot on sitten kuulijan vastuulla.",
    "r_invalid": "Tuo vastusarvo ee kelepoo. Ee kelepoo ees savolaeselle.",
    "ratio_tip": "Jännitteenjakajan muuntosuhe = (R1 + R2) / R2\nR1 = ylävastus, R2 = vastus maahan.\n"
                 "Vaekka 15k / 1k → 16, tai jotaen sinne päen",
    "channels": "Kanavat",
    "input": "Tulo",
    "now": "Justiinsa",
    "recording": "Talteenotto",
    "save_csv": "Pistä CSV-tiedostoon, ettei unohu",
    "folder": "Kansio",
    "folder_dlg": "Mihinkä nämä nyt pannaan",
    "start": "▶ No alotetaanpa",
    "stop": "■ Seis, nyt riittää",
    "open_csv": "Avvoo vanha CSV…",
    "open_dlg": "Mitäs vanhoja kahottaan",
    "view": "Näkymä",
    "follow": "Kahto uusinta",
    "window": "Ikkuna",
    "yauto": "Y-akseli ihtestään",
    "all": "Koko historija (pitkä tarina)",
    "screenshot": "Kuva kuvaajista naapurille näytettäväks",
    "screenshot_tip": "Pistää kuvaajat PNG-kuvana tallennuskansioon ja leikepöyvälle (Ctrl+Shift+S).\n"
                      "Sitten voe näyttee kaekille, mitä tuli mitattua.",
    "screenshot_file": "kahtokee_tätä",
    "screenshot_saved": "Kuva tallessa ja leikepöyvällä: {path} – mee ja näytä",
    "language": "Kieli (tai murre)",
    "digital": "Ykköset ja nollat",
    "pullup": "Ylösvetovastukset",
    "pullup_tip": "Kytkee mikrokontrollerin omat ylösvetovastukset tuloihin D2–D9.\n"
                  "Muuten kytkemättömät tulot hyppii ku pässi narussa.",
    "vref_lbl": "{v:.2f} V (AREF, ulukoenen)",
    "vref_tip2": "Shieldillä AREF saa 3,3 V:n 1 kΩ:n vastuksen (R1) kautta, ja UNO R4 Miniman\n"
                 "oma 5,1 kΩ vettää AREFia 5 V:hen: (3,3/1k + 5/5,1k) / (1/1k + 1/5,1k) ≈ 3,58 V.\n"
                 "Ne siinä kahestaan vääntää, ja välistä tulloo tuo.\n"
                 "VoltageTracer-firmware käyttää aena ulukoista AREF-referenssiä.",
    "wrong_fw": "VoltageTracer-firmwarea ee löytyny ({port}). Siellä on jottae muuta. Lattaa "
                "firmware/VoltageTracer Arduino IDE:llä (README), niin päästään asiaan.",
    "unknown_fw": "outo firmware, mistä lie tullu",
    "dark": "Tumma teema (yövuoroon)",
    "error": "Ny meni pieleen",
    "no_channels": "Valihtekee eres yks kanava. Ee tyhjästä voe mitata, ee savossakaan.",
    "conn_failed": "Yhteys ee toeminu ({port}):\n{e}\n\nOnko Arduino kiinni ja onko portti vappaana "
                   "(Serial Monitor kiinni)? Vai onko se taas kaapelin vika?",
    "csv_failed": "CSV-tiedostoo ee saatu tehtyä:\n{e}\nEe se minun vika oo.",
    "read_failed": "Tiedostoo ee saatu luettua:\n{e}\nOnko se ees CSV?",
    "saved": "Tallessa: {path}",
    "saving": "Tallennetaan: {path}",
    "thread_dead": "Lukusäie heitti henkensä – data ee päevity. Pysäytä ja aloota uuvestaan.",
    "thread_silent": "Lukusäie lähti sanomatta mittään. Ihan ku Pekka viime juhannuksena.",
    "read_error": "Lukuvirhe",
    "no_data": "Arduinolta ee oo kuulunu mittään {s:.0f} s. Nukkuuko se?",
}


def tr(key, **kw):
    if LANG == "savo" and key in SAVO:
        text = SAVO[key]
    else:
        text = STRINGS[key][1 if LANG == "en" else 0]
    return text.format(**kw) if kw else text


THREAD_ERRORS = []  # taustasäikeiden kaatumiset (sarjaportin lukusäie)


def _thread_excepthook(args):
    THREAD_ERRORS.append("".join(traceback.format_exception(
        args.exc_type, args.exc_value, args.exc_traceback)))
    sys.__excepthook__(args.exc_type, args.exc_value, args.exc_traceback)


threading.excepthook = _thread_excepthook

SATURATION = 0.998  # raaka-arvo (0..1), jonka yli ADC katsotaan saturoituneeksi
# UNO R4 Minima + shield: AREF saa 3,3 V:n R1:n (1k) kautta, ja laudan oma 5,1 kΩ vetää sitä 5 V:iin.
# Firmware käyttää aina ulkoista AREFia (VREFH0).
AREF_SUPPLY, AREF_R1, AREF_PULLUP, PULLUP_V = 3.3, 1_000, 5_100, 5.0
VREF = round((AREF_SUPPLY / AREF_R1 + PULLUP_V / AREF_PULLUP) / (1 / AREF_R1 + 1 / AREF_PULLUP), 3)  # ≈ 3,58 V
ADC_MAX = 16383                    # 14 bittiä
ANALOG_COUNT = 6                   # A0–A5
DIGITAL_PINS = list(range(2, 10))  # D2–D9 = paketin digitaalitavun bitit 0..7
DIGITAL_COLOR = "#4fc3f7"

# Firmwaren protokolla (firmware/VoltageTracer/VoltageTracer.ino), USB-sarjaportti
FIRMWARE_ID = b"VoltageTracer 2 R4 14"
PACKET = struct.Struct("<BI6HBB")  # 0xAA | micros | A0..A5 | D2..D9 | XOR
SYNC = 0xAA
FRAME_RATE = 10_000                # firmware lähettää tavallisia kehyksiä enintään näin monta / s
MIN_INTERVAL_MS = 0.1


class SerialLink(threading.Thread):
    """Lukee firmwaren 19 tavun paketit taustasäikeessä ja muuntaa Arduinon micros()-ajan PC:n kelloon."""

    CLOCK_SLEW = 0.01  # s/s: kuinka nopeasti siirtymä saa kasvaa (resonaattorin ryömintä ≤ 0,5 %)

    def __init__(self, ser, on_packet):
        super().__init__(daemon=True)
        self.ser, self.on_packet = ser, on_packet
        self.running = True
        self.bad_packets = 0
        self._wrap = 0
        self._last_raw = None
        self._offset = None
        self._last_now = None

    def _host_time(self, raw_us, now):
        if self._last_raw is not None and raw_us < self._last_raw:  # micros() pyörähti ympäri (~71 min)
            self._wrap += 1 << 32
        self._last_raw = raw_us
        board_t = (raw_us + self._wrap) / 1e6
        # PC-aika = laudan aika + siirtymä. Pienin havaittu (now - board_t) on lähimpänä oikeaa,
        # koska USB-viive vain kasvattaa sitä; siirtymä saa hitaasti kasvaa kellojen ryöminnän takia.
        candidate = now - board_t
        if self._offset is None:
            self._offset = candidate
        else:
            self._offset = min(candidate, self._offset + self.CLOCK_SLEW * (now - self._last_now))
        self._last_now = now
        return board_t + self._offset

    def run(self):
        buf = bytearray()
        try:
            while self.running:
                chunk = self.ser.read(self.ser.in_waiting or 1)
                if not chunk:
                    continue
                now = time.time()
                buf += chunk
                while True:
                    i = buf.find(SYNC)
                    if i < 0:
                        buf.clear()
                        break
                    del buf[:i]
                    if len(buf) < PACKET.size:
                        break
                    pkt = bytes(buf[:PACKET.size])
                    if reduce(xor, pkt[1:-1]) != pkt[-1]:  # ei paketin alku tai vioittunut: etsi seuraava 0xAA
                        self.bad_packets += 1
                        del buf[:1]
                        continue
                    del buf[:PACKET.size]
                    fields = PACKET.unpack(pkt)
                    self.on_packet(self._host_time(fields[1], now), fields[2:8], fields[8])
        except Exception:
            if self.running:
                THREAD_ERRORS.append(traceback.format_exc())

    def send(self, cmd):
        try:
            self.ser.write(cmd)
        except Exception as e:
            THREAD_ERRORS.append(f"write {cmd!r}: {e}")

    def close(self):
        self.running = False
        try:
            self.ser.write(b"X")
        except Exception:
            pass
        try:
            self.ser.close()
        except Exception:
            pass


SIM_PORT = "SIM"


class SimLink(threading.Thread):
    """Simuloitu Arduino käyttöliittymän testaamiseen: sama rajapinta kuin SerialLinkillä,
    14-bittiset arvot, 10 000 pakettia/s."""

    def __init__(self, on_packet):
        super().__init__(daemon=True)
        self.on_packet = on_packet
        self.rate = FRAME_RATE
        self.running = True
        self.streaming = False
        self.pullups = False
        self.bad_packets = 0
        self.port = SIM_PORT
        self._rng = np.random.default_rng()
        self._button_until = 0.0

    def _analog(self, t):
        two_pi = 2 * np.pi
        a = (
            512 + 450 * np.sin(two_pi * 0.5 * t),                         # A0: sini 0,5 Hz
            512 + 300 * np.sin(two_pi * 2 * t) + self._rng.normal(0, 15),  # A1: sini 2 Hz + kohina
            1023 * ((t * 0.1) % 1),                                       # A2: saha 10 s
            900 - 400 * ((t / 120) % 1),                                  # A3: hidas purkautuminen 2 min
            800 if (t % 1) < 0.5 else 200,                                # A4: kanttiaalto 1 Hz
            300 + self._rng.normal(0, 4) + (600 if (t % 7) < 0.01 else 0),  # A5: kohina + piikki 7 s välein
        )
        return tuple(int(min(16383, max(0, v * 16))) for v in a)  # 10-bittisestä 14-bittiseksi

    def _digital(self, t):
        if self._rng.random() < 0.0002:  # D5: satunnainen "napin painallus"
            self._button_until = t + 0.15
        bits = (
            int(t * 20) % 2,                        # D2: 10 Hz
            int(t * 2) % 2,                         # D3: 1 Hz
            (t * 50) % 1 < 0.25,                    # D4: PWM 50 Hz, 25 %
            t < self._button_until,                 # D5: nappi
            int(t * 4) & 1, int(t * 4) >> 1 & 1,    # D6, D7: laskuri 4 Hz
            int(t * 4) >> 2 & 1,                    # D8
            1 if self.pullups else self._rng.random() < 0.02,  # D9: kytkemätön (kelluu ilman ylösvetoa)
        )
        return sum(int(b) << i for i, b in enumerate(bits))

    def run(self):
        next_t = time.time()
        try:
            while self.running:
                now = time.time()
                while self.streaming and next_t <= now:
                    self.on_packet(next_t, self._analog(next_t), self._digital(next_t))
                    next_t += 1 / self.rate
                if not self.streaming:
                    next_t = now
                time.sleep(0.005)
        except Exception:
            THREAD_ERRORS.append(traceback.format_exc())

    def send(self, cmd):
        for c in bytes(cmd):
            if c == ord("S"):
                self.streaming = True
            elif c == ord("X"):
                self.streaming = False
            elif c in (ord("P"), ord("p")):
                self.pullups = c == ord("P")

    def close(self):
        self.running = False


def _wait_id(ser, seconds):
    """Kysyy tunnistetta ("?") puolen sekunnin välein ja odottaa riviä "VoltageTracer 2 R4 14"."""
    seen = bytearray()
    deadline = time.time() + seconds
    next_query = 0.0
    while time.time() < deadline:
        if time.time() >= next_query:
            ser.write(b"X?")  # X: lopeta mahdollinen vanha striimaus
            next_query = time.time() + 0.5
        seen += ser.read(256)
        if FIRMWARE_ID in seen:
            return True
        if len(seen) > 4096:
            del seen[:-64]
    return False


def open_board(port, serial_factory=serial.Serial):
    """Avaa USB-sarjaportin ja tunnistaa firmwaren. Palauttaa (serial, None) tai (None, "wrong_fw")."""
    ser = serial_factory(port, 115_200, timeout=0.1)  # nopeudella ei ole merkitystä USB:llä
    try:
        if not _wait_id(ser, 3.0):
            ser.close()
            return None, "wrong_fw"
        ser.reset_input_buffer()
        return ser, None
    except Exception:
        ser.close()
        raise


def candidate_ports():
    """Automaattinen portti: USB-sarjaportit (Arduino ensin)."""
    ports = [p for p in serial.tools.list_ports.comports() if p.vid is not None]
    ports.sort(key=lambda p: ("arduino" not in (p.description or "").lower(), p.device))
    return [p.device for p in ports]


def apply_theme(dark):
    """Fusion-tyyli ja tumma tai vaalea paletti koko sovellukselle."""
    app = QtWidgets.QApplication.instance()
    app.setStyle("Fusion")
    if not dark:
        app.setPalette(app.style().standardPalette())
        return
    P, c = QtGui.QPalette, QtGui.QColor
    pal = P()
    for role, color in {
        P.Window: c(37, 37, 38), P.WindowText: c(220, 220, 220),
        P.Base: c(25, 25, 26), P.AlternateBase: c(45, 45, 48),
        P.ToolTipBase: c(45, 45, 48), P.ToolTipText: c(220, 220, 220),
        P.Text: c(220, 220, 220), P.Button: c(50, 50, 53), P.ButtonText: c(220, 220, 220),
        P.BrightText: c(255, 80, 80), P.Highlight: c(42, 130, 218),
        P.HighlightedText: c(255, 255, 255), P.Link: c(90, 160, 240),
        P.PlaceholderText: c(120, 120, 120),
    }.items():
        pal.setColor(role, color)
    for role in (P.WindowText, P.Text, P.ButtonText):
        pal.setColor(P.Disabled, role, c(110, 110, 110))
    pal.setColor(P.Disabled, P.Base, c(37, 37, 38))
    app.setPalette(pal)


def channel_color(idx):
    return pg.intColor(idx, hues=16, values=1, maxValue=255, minValue=200)


class DataBuffer:
    """Kasvava, säieturvallinen puskuri: aikaleimat + jännitteet (n × kanavat)."""

    def __init__(self, nch, capacity=100_000):
        self.lock = threading.Lock()
        self.t = np.empty(capacity, dtype=np.float64)
        self.v = np.empty((capacity, nch), dtype=np.float32)
        self.n = 0

    @classmethod
    def from_arrays(cls, t, v):
        buf = cls(v.shape[1], capacity=max(len(t), 1))
        buf.t[:len(t)] = t
        buf.v[:len(t)] = v
        buf.n = len(t)
        return buf

    def append(self, t, values):
        with self.lock:
            if self.n == len(self.t):
                self.t = np.resize(self.t, len(self.t) * 2)
                self.v = np.resize(self.v, (len(self.v) * 2, self.v.shape[1]))
            self.t[self.n] = t
            self.v[self.n] = values
            self.n += 1

    def view(self):
        with self.lock:
            return self.t[:self.n], self.v[:self.n]


class Connector(QtCore.QObject):
    """Välittää taustasäikeiden tulokset pääsäikeeseen."""
    done = QtCore.Signal(int, object, str)



class Section(QtWidgets.QWidget):
    """Sivupaneelin ryhmä, jonka voi pienentää otsikosta (▾ / ▸)."""

    toggled = QtCore.Signal(str, bool)

    def __init__(self, key, title):
        super().__init__()
        self.key = key
        self.header = QtWidgets.QToolButton(text=title, checkable=True, checked=True, autoRaise=True)
        self.header.setToolButtonStyle(QtCore.Qt.ToolButtonTextBesideIcon)
        self.header.setArrowType(QtCore.Qt.DownArrow)
        self.header.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
        self.header.setStyleSheet("QToolButton { font-weight: bold; text-align: left; border: none; }")
        self.body = QtWidgets.QFrame()
        self.body.setFrameShape(QtWidgets.QFrame.StyledPanel)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(2)
        lay.addWidget(self.header)
        lay.addWidget(self.body)
        self.header.toggled.connect(self._on_toggled)

    def _on_toggled(self, open_):
        self.body.setVisible(open_)
        self.header.setArrowType(QtCore.Qt.DownArrow if open_ else QtCore.Qt.RightArrow)
        self.toggled.emit(self.key, open_)

    def set_open(self, open_):
        self.header.setChecked(open_)


class ChannelRow:
    def __init__(self, grid, row, ch):
        self.cb = QtWidgets.QCheckBox(f"A{ch}", checked=True)
        self.cb.setStyleSheet(f"color: {channel_color(ch).name()}; font-weight: bold;")
        self.value = QtWidgets.QLabel("–")
        self.value.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
        self.value.setMinimumWidth(80)
        self.value.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
        grid.addWidget(self.cb, row, 0)
        grid.addWidget(self.value, row, 1)

    def set_enabled(self, on):
        self.cb.setEnabled(on)


class DigitalRow(ChannelRow):
    def __init__(self, grid, row, pin):
        super().__init__(grid, row, 0)
        self.cb.setText(f"D{pin}")
        self.cb.setStyleSheet(f"color: {DIGITAL_COLOR}; font-weight: bold;")


def step_xy(t, v, t_end):
    """Tapahtumat (t, arvo) -> porraskäyrä, joka jatkuu hetkeen t_end."""
    if not len(t):
        return np.empty(0), np.empty(0)
    x = np.empty(2 * len(t))
    x[0::2] = t
    x[1::2] = np.append(t[1:], max(t_end, t[-1]))
    return x, np.repeat(v, 2)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Voltage Tracer for Arduino")
        self.board = None
        self.recording = False
        self._ready = self._closing = False
        self._gen = 0
        self._raw_all = np.zeros(0)
        self._last_rx = 0.0
        self._warned = False
        self._connector = Connector()
        self._connector.done.connect(self._on_connected)

        self._conn_timer = QtCore.QTimer(self, singleShot=True, interval=300)
        self._conn_timer.timeout.connect(self._connect)
        self.buf = None
        self.names, self.chans = [], []
        self.plots, self.curves, self.vlines = [], [], []
        self.dpins, self.dcurves, self.dbufs = [], [], {}
        self._dig_state = {}
        self._dig_pending = []  # (t, pin, arvo) digitaali-CSV:hen
        self._dig_lock = threading.Lock()
        self.dcsv_file = self.dcsv_writer = None
        self.fullscales = []
        self.csv_file = self.csv_writer = None
        self.csv_written = 0
        self.settings = QtCore.QSettings()
        self._ch_cfg = self._read_json("channels", {})
        self._collapsed = set(self._read_json("collapsed", []))  # pienennetyt sivupaneelin ryhmät
        self._build_ui()
        self.resize(1400, 850)
        self._load_settings()
        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(100)
        self.timer.timeout.connect(self._refresh)
        self.timer.start()
        self._ready = True
        self._connect()

    # ---------- käyttöliittymä ----------
    def _build_ui(self):
        side = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(side)
        self.sections = {}

        g = self._section("conn")
        f = QtWidgets.QFormLayout(g.body)
        self.port_cb = QtWidgets.QComboBox()
        refresh = QtWidgets.QToolButton(text="⟳")
        refresh.setToolTip(tr("refresh_tip"))
        refresh.clicked.connect(self._refresh_and_connect)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.port_cb, 1)
        row.addWidget(refresh)
        f.addRow(tr("port"), row)
        self.port_cb.currentIndexChanged.connect(self._schedule_connect)
        self.conn_lbl = QtWidgets.QLabel()
        self.conn_lbl.setWordWrap(True)
        f.addRow("", self.conn_lbl)
        self.interval_sb = QtWidgets.QDoubleSpinBox(decimals=1, minimum=MIN_INTERVAL_MS,
                                                    maximum=3_600_000, value=20, singleStep=1, suffix=" ms")
        self.interval_sb.setToolTip(tr("interval_tip"))
        f.addRow(tr("interval"), self.interval_sb)
        self.interval_info = QtWidgets.QLabel()
        self.interval_info.setStyleSheet("color: gray;")
        self.interval_info.setWordWrap(True)
        self.interval_info.setToolTip(tr("interval_tip"))
        f.addRow("", self.interval_info)
        self.interval_sb.valueChanged.connect(self._update_interval_info)
        self.vref_lbl = QtWidgets.QLabel(tr("vref_lbl", v=VREF))
        self.vref_lbl.setToolTip(tr("vref_tip2"))
        f.addRow("Vref", self.vref_lbl)
        self.r1_le = QtWidgets.QLineEdit(placeholderText="15k")
        self.r2_le = QtWidgets.QLineEdit(placeholderText="1k")
        for le, key in ((self.r1_le, "r1"), (self.r2_le, "r2")):
            le.setToolTip(tr("r_tip"))
            le.textChanged.connect(self._update_ratio)
            f.addRow(tr(key), le)
        self.ratio_lbl = QtWidgets.QLabel()
        self.ratio_lbl.setToolTip(tr("ratio_tip"))
        f.addRow(tr("ratio"), self.ratio_lbl)
        self.range_lbl = QtWidgets.QLabel()
        f.addRow(tr("range"), self.range_lbl)
        self.res_lbl = QtWidgets.QLabel()
        self.res_lbl.setToolTip(tr("resolution_tip"))
        f.addRow(tr("resolution"), self.res_lbl)
        lay.addWidget(g)

        g = self._section("channels")
        self.ch_grid = QtWidgets.QGridLayout(g.body)
        self.ch_rows = []
        lay.addWidget(g)
        self._build_channel_rows()

        g = self._section("recording")
        f = QtWidgets.QFormLayout(g.body)
        self.save_cb = QtWidgets.QCheckBox(tr("save_csv"), checked=True)
        f.addRow(self.save_cb)
        self.dir_le = QtWidgets.QLineEdit(str(Path.home() / tr("default_dir")))
        browse = QtWidgets.QToolButton(text="…")
        browse.clicked.connect(self._browse_dir)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.dir_le, 1)
        row.addWidget(browse)
        f.addRow(tr("folder"), row)
        lay.addWidget(g)

        self.start_btn = QtWidgets.QPushButton(tr("start"))
        self.start_btn.setMinimumHeight(36)
        self.start_btn.clicked.connect(self._toggle)
        lay.addWidget(self.start_btn)
        self.open_btn = QtWidgets.QPushButton(tr("open_csv"))
        self.open_btn.clicked.connect(self._load_csv)
        lay.addWidget(self.open_btn)

        g = self._section("view")
        f = QtWidgets.QFormLayout(g.body)
        self.follow_cb = QtWidgets.QCheckBox(tr("follow"), checked=True)
        f.addRow(self.follow_cb)
        self.window_cb = QtWidgets.QComboBox()
        for label, sec in WINDOWS:
            self.window_cb.addItem(label, sec)
        self.window_cb.setCurrentIndex(1)
        self.window_cb.currentIndexChanged.connect(lambda *_: self.follow_cb.setChecked(True))
        f.addRow(tr("window"), self.window_cb)
        self.yauto_cb = QtWidgets.QCheckBox(tr("yauto"))
        self.yauto_cb.toggled.connect(self._apply_y)
        f.addRow(self.yauto_cb)
        all_btn = QtWidgets.QPushButton(tr("all"))
        all_btn.clicked.connect(self._show_all)
        f.addRow(all_btn)
        shot_btn = QtWidgets.QPushButton(tr("screenshot"))
        shot_btn.setToolTip(tr("screenshot_tip"))
        shot_btn.clicked.connect(self._screenshot)
        f.addRow(shot_btn)
        QtGui.QShortcut(QtGui.QKeySequence("Ctrl+Shift+S"), self, activated=self._screenshot)
        self.dark_cb = QtWidgets.QCheckBox(tr("dark"))
        self.dark_cb.setChecked(self.settings.value("dark", "true") in (True, "true"))
        self.dark_cb.toggled.connect(apply_theme)
        f.addRow(self.dark_cb)
        self.lang_cb = QtWidgets.QComboBox()
        for code, name in LANGUAGES.items():
            self.lang_cb.addItem(name, code)
        self.lang_cb.setCurrentIndex(self.lang_cb.findData(LANG))
        self.lang_cb.currentIndexChanged.connect(self._change_language)
        f.addRow(tr("language"), self.lang_cb)
        lay.addWidget(g)
        lay.addStretch()

        scroll = QtWidgets.QScrollArea(widgetResizable=True)
        scroll.setWidget(side)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        scroll.setMinimumWidth(max(320, side.minimumSizeHint().width()
                                   + scroll.verticalScrollBar().sizeHint().width() + 4))

        self.glw = pg.GraphicsLayoutWidget()
        self.glw.scene().sigMouseMoved.connect(self._mouse_moved)

        split = QtWidgets.QSplitter()
        split.addWidget(scroll)
        split.addWidget(self.glw)
        split.setStretchFactor(1, 1)
        self.setCentralWidget(split)

        self.readout = QtWidgets.QLabel()
        self.readout.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
        self.statusBar().addPermanentWidget(self.readout, 1)

        self._settings_widgets = [self.port_cb, refresh, self.interval_sb,
                                  self.r1_le, self.r2_le, self.save_cb, self.dir_le, browse,
                                  self.lang_cb]
        self._fill_ports()
        self._update_ratio()

    def _update_interval_info(self, *_):
        """Näytenopeus ja datamäärä tunnissa valitulla välillä ja kanavamäärällä."""
        if not hasattr(self, "interval_info") or not hasattr(self, "ch_rows"):
            return
        n = sum(r.cb.isChecked() for r in self.ch_rows)
        rate = min(1000 / self.interval_sb.value(), FRAME_RATE)
        frames_h = rate * 3600
        csv_b = frames_h * (45 + 8 * n)  # aikaleimat µs-tarkkuudella + "x.xxxx," / kanava
        ram_b = frames_h * (8 + 4 * n)   # float64 aika + float32 / kanava

        def size(b):
            return f"{b / 1e9:.1f} GB" if b >= 1e9 else f"{b / 1e6:.0f} MB"
        self.interval_info.setText(tr("interval_info", rate=f"{rate:.0f}", csv=size(csv_b), ram=size(ram_b)))

    def _ratio(self):
        """Palauttaa (vref, muuntosuhde). Virheellinen syöte -> ValueError."""
        return VREF, divider_ratio(parse_ohms(self.r1_le.text()), parse_ohms(self.r2_le.text()))

    def _update_ratio(self, *_):
        try:
            vref, ratio = self._ratio()
        except (ValueError, ZeroDivisionError):
            self.ratio_lbl.setText("–")
            self.range_lbl.setText("–")
            self.res_lbl.setText("–")
            self.ratio_lbl.setStyleSheet("color: red;")
            return
        self.ratio_lbl.setStyleSheet("")
        self.ratio_lbl.setText(f"{ratio:.4g}")
        self.range_lbl.setText(f"0 – {vref * ratio:.4g} V")
        step = vref * ratio / ADC_MAX
        self.res_lbl.setText(f"{step * 1000:.3g} mV" if step < 1 else f"{step:.3g} V")

    def _screenshot(self):
        """Kuvaajat PNG:ksi tallennuskansioon ja leikepöydälle."""
        pix = self.glw.grab()
        QtWidgets.QApplication.clipboard().setPixmap(pix)
        try:
            folder = Path(self.dir_le.text()).expanduser()
            folder.mkdir(parents=True, exist_ok=True)
            path = folder / f"{tr('screenshot_file')}_{dt.datetime.now():%Y%m%d_%H%M%S}.png"
            if not pix.save(str(path), "PNG"):
                raise OSError(path)
        except OSError as e:
            return self._error(tr("csv_failed", e=e).replace("CSV", "PNG"))
        self.statusBar().showMessage(tr("screenshot_saved", path=path), 10000)

    def _section(self, key):
        sec = Section(key, tr(key))
        sec.set_open(key not in self._collapsed)
        sec.toggled.connect(self._on_section_toggled)
        self.sections[key] = sec
        return sec

    def _on_section_toggled(self, key, open_):
        if open_:
            self._collapsed.discard(key)
        else:
            self._collapsed.add(key)
        self.settings.setValue("collapsed", json.dumps(sorted(self._collapsed)))

    def _fill_ports(self):
        current = self.port_cb.currentData()
        self.port_cb.blockSignals(True)
        self.port_cb.clear()
        self.port_cb.addItem(tr("auto"), None)
        self.port_cb.addItem(tr("sim"), SIM_PORT)
        for p in sorted(serial.tools.list_ports.comports(), key=lambda p: p.device):
            self.port_cb.addItem(f"{p.device} – {p.description}", p.device)
        i = self.port_cb.findData(current)
        self.port_cb.setCurrentIndex(max(i, 0))
        self.port_cb.blockSignals(False)

    def _refresh_and_connect(self):
        self._fill_ports()
        self._connect()

    def _build_channel_rows(self, *_):
        while self.ch_grid.count():
            w = self.ch_grid.takeAt(0).widget()
            if w:
                w.deleteLater()
        self.ch_grid.addWidget(QtWidgets.QLabel(f"<b>{tr('input')}</b>"), 0, 0)
        self.ch_grid.addWidget(QtWidgets.QLabel(f"<b>{tr('now')}</b>"), 0, 1, QtCore.Qt.AlignRight)
        n = ANALOG_COUNT
        self.ch_rows = [ChannelRow(self.ch_grid, ch + 1, ch) for ch in range(n)]
        for ch, r in enumerate(self.ch_rows):
            enabled = self._ch_cfg.get(str(ch), True)
            if isinstance(enabled, list):  # vanha muoto [enabled, ratio]
                enabled = enabled[0]
            r.cb.setChecked(bool(enabled))
            r.cb.toggled.connect(self._update_interval_info)
        self._update_interval_info()
        row = n + 1
        self.ch_grid.addWidget(QtWidgets.QLabel(f"<b>{tr('digital')}</b>"), row, 0)
        self.pullup_cb = QtWidgets.QCheckBox(tr("pullup"))
        self.pullup_cb.setToolTip(tr("pullup_tip"))
        self.pullup_cb.setChecked(self.settings.value("pullup", "false") in (True, "true"))
        self.pullup_cb.toggled.connect(self._send_pullups)
        self.ch_grid.addWidget(self.pullup_cb, row, 1)
        self.dig_rows = {}
        for i, pin in enumerate(DIGITAL_PINS):
            r = DigitalRow(self.ch_grid, row + 1 + i, pin)
            r.cb.setChecked(bool(self._ch_cfg.get(f"D{pin}", True)))
            self.dig_rows[pin] = r

    # ---------- asetukset ----------
    def _read_json(self, key, default):
        try:
            return json.loads(self.settings.value(key, ""))
        except (TypeError, ValueError):
            return default

    def _load_settings(self):
        s = self.settings
        i = self.port_cb.findData(s.value("port", ""))
        if i >= 0:
            self.port_cb.setCurrentIndex(i)
        self.interval_sb.setValue(float(s.value("interval_ms", 20)))
        self.r1_le.setText(str(s.value("r1", "15k")))   # shieldin vastukset (README: Hardware)
        self.r2_le.setText(str(s.value("r2", "1k")))
        self.save_cb.setChecked(s.value("save_csv", "true") in (True, "true"))
        self.dir_le.setText(str(s.value("csv_dir", self.dir_le.text())))
        self.window_cb.setCurrentIndex(int(s.value("window_idx", self.window_cb.currentIndex())))
        self.follow_cb.setChecked(True)
        self.yauto_cb.setChecked(s.value("y_auto", "false") in (True, "true"))
        geom = s.value("geometry")
        if geom is not None:
            self.restoreGeometry(geom)

    def _change_language(self, *_):
        """Vaihtaa kielen rakentamalla ikkunan uudelleen (vain kun mittaus ei ole käynnissä)."""
        global LANG
        self._save_settings()
        LANG = self.lang_cb.currentData()
        self.settings.setValue("language", LANG)
        self._disconnect()  # vapauta portti uudelle ikkunalle
        new = MainWindow()
        if self.buf is not None or self.dbufs:  # siirrä avattu data uuteen ikkunaan
            new.buf, new.names, new.dbufs = self.buf, self.names, self.dbufs
            new._build_plots(self.names, self.fullscales, self._color_idx, self.dpins)
            new._refresh()
        new.show()
        QtWidgets.QApplication.instance().main_window = new
        self.close()

    def _save_settings(self):
        for ch, r in enumerate(self.ch_rows):
            self._ch_cfg[str(ch)] = r.cb.isChecked()
        for pin, r in self.dig_rows.items():
            self._ch_cfg[f"D{pin}"] = r.cb.isChecked()
        s = self.settings
        s.setValue("pullup", "true" if self.pullup_cb.isChecked() else "false")
        s.setValue("channels", json.dumps(self._ch_cfg))
        s.setValue("port", self.port_cb.currentData() or "")
        s.setValue("interval_ms", self.interval_sb.value())
        s.setValue("r1", self.r1_le.text())
        s.setValue("r2", self.r2_le.text())
        s.setValue("save_csv", "true" if self.save_cb.isChecked() else "false")
        s.setValue("csv_dir", self.dir_le.text())
        s.setValue("window_idx", self.window_cb.currentIndex())
        s.setValue("dark", "true" if self.dark_cb.isChecked() else "false")
        s.setValue("y_auto", "true" if self.yauto_cb.isChecked() else "false")
        s.setValue("geometry", self.saveGeometry())
        s.sync()

    def _browse_dir(self):
        d = QtWidgets.QFileDialog.getExistingDirectory(self, tr("folder_dlg"), self.dir_le.text())
        if d:
            self.dir_le.setText(d)

    def _set_running(self, running):
        for w in self._settings_widgets:
            w.setEnabled(not running)
        for r in [*self.ch_rows, *self.dig_rows.values()]:
            r.set_enabled(not running)
        self.pullup_cb.setEnabled(not running)
        self.open_btn.setEnabled(not running)
        self.start_btn.setText(tr("stop") if running else tr("start"))

    def _error(self, msg):
        QtWidgets.QMessageBox.warning(self, tr("error"), msg)

    # ---------- kuvaajat ----------
    def _build_plots(self, names, fullscales, color_idx, dpins=()):
        self.glw.clear()
        self.plots, self.curves, self.vlines = [], [], []
        self.dpins, self.dcurves = list(dpins), []
        self.fullscales = fullscales
        self._color_idx = color_idx
        for i, name in enumerate(names):
            p = self.glw.addPlot(row=i, col=0, axisItems={"bottom": pg.DateAxisItem()})
            p.showGrid(x=True, y=True, alpha=0.25)
            p.setLabel("left", name, units="V", color=channel_color(color_idx[i]).name())
            p.setMouseEnabled(x=True, y=False)
            p.setDownsampling(auto=True, mode="peak")
            p.setClipToView(True)
            if i:
                p.setXLink(self.plots[0])
            curve = p.plot(pen=pg.mkPen(channel_color(color_idx[i]), width=1), connect="finite")
            vline = pg.InfiniteLine(angle=90, movable=False, pen=pg.mkPen((200, 200, 200, 110)))
            p.addItem(vline, ignoreBounds=True)
            p.vb.sigRangeChangedManually.connect(lambda *_: self.follow_cb.setChecked(False))
            self.plots.append(p)
            self.curves.append(curve)
            self.vlines.append(vline)
        for j, pin in enumerate(self.dpins):  # digitaalikaistat analogisten alle
            p = self.glw.addPlot(row=len(names) + j, col=0, axisItems={"bottom": pg.DateAxisItem()})
            p.setMaximumHeight(60)
            p.showGrid(x=True, y=False, alpha=0.25)
            p.setLabel("left", f"D{pin}", color=DIGITAL_COLOR)
            p.getAxis("left").setTicks([[(0, "0"), (1, "1")]])
            p.setMouseEnabled(x=True, y=False)
            p.setYRange(-0.15, 1.15, padding=0)
            p.setDownsampling(auto=True, mode="peak")
            p.setClipToView(True)
            if self.plots:
                p.setXLink(self.plots[0])
            curve = p.plot(pen=pg.mkPen(DIGITAL_COLOR, width=1))
            vline = pg.InfiniteLine(angle=90, movable=False, pen=pg.mkPen((200, 200, 200, 110)))
            p.addItem(vline, ignoreBounds=True)
            p.vb.sigRangeChangedManually.connect(lambda *_: self.follow_cb.setChecked(False))
            self.plots.append(p)
            self.dcurves.append(curve)
            self.vlines.append(vline)
        for p in self.plots[:-1]:
            p.getAxis("bottom").setStyle(showValues=False)
        self._apply_y()

    def _apply_y(self, *_):
        for p, fs in zip(self.plots, self.fullscales):
            if self.yauto_cb.isChecked() or not fs:
                p.enableAutoRange(y=True)
            else:
                p.setYRange(0, fs, padding=0.02)

    def _time_span(self):
        """Datan alku ja loppu kaikista puskureista (analogi + digitaali)."""
        ts = []
        for b in ([self.buf] if self.buf else []) + list(self.dbufs.values()):
            t, _ = b.view()
            if len(t):
                ts += [t[0], t[-1]]
        return (min(ts), max(ts)) if ts else None

    def _show_all(self):
        self.follow_cb.setChecked(False)
        span = self._time_span()
        if span and self.plots and span[1] > span[0]:
            self.plots[0].setXRange(*span, padding=0.01)

    def _mouse_moved(self, pos):
        if not self.plots:
            return
        if not any(p.sceneBoundingRect().contains(pos) for p in self.plots):
            return
        x = self.plots[0].vb.mapSceneToView(pos).x()
        for vl in self.vlines:
            vl.setPos(x)
        when_t, parts = x, []
        if self.buf and self.names:
            t, v = self.buf.view()
            if len(t):
                i = int(np.clip(np.searchsorted(t, x), 0, len(t) - 1))
                if i > 0 and abs(t[i - 1] - x) < abs(t[i] - x):
                    i -= 1
                when_t = t[i]
                parts += [f"{n}={v[i, k]:7.3f} V" for k, n in enumerate(self.names)]
        for pin in self.dpins:
            t, v = self.dbufs[pin].view()
            i = np.searchsorted(t, x, side="right") - 1
            parts.append(f"D{pin}={int(v[i, 0]) if i >= 0 else '–'}")
        try:
            when = dt.datetime.fromtimestamp(when_t).strftime(tr("date_fmt"))[:-3]
        except (OverflowError, OSError, ValueError):
            return
        self.readout.setText(f"{when}   " + "   ".join(parts))

    # ---------- mittaus ----------
    # ---------- yhteys ----------
    def _set_conn(self, text, color):
        self.conn_lbl.setText(text)
        self.conn_lbl.setStyleSheet(f"color: {color};")

    def _schedule_connect(self, *_):
        if self._ready and not self.recording:
            self._conn_timer.start()

    def _connect(self):
        """Avaa yhteyden taustasäikeessä (Uno resetoituu avattaessa, tunniste tulee ~1,5 s päästä)."""
        if self.recording or self._closing:
            return
        self._disconnect()
        self._gen += 1
        gen = self._gen
        chosen = self.port_cb.currentData()
        ports = [chosen] if chosen else candidate_ports()
        self._set_conn(tr("connecting", port=chosen or tr("auto")), "gray")
        self.start_btn.setEnabled(False)

        if chosen == SIM_PORT:
            self._connector.done.emit(gen, SIM_PORT, "")
            return

        def work():
            ser, err = None, "no ports"
            for port in ports:
                try:
                    ser, err = open_board(port)
                except Exception as e:
                    ser, err = None, f"{port}: {e}"
                if ser:
                    break
                if err == "wrong_fw":
                    err = f"wrong_fw:{port}"
            self._connector.done.emit(gen, ser, err)
        threading.Thread(target=work, daemon=True).start()

    def _on_connected(self, gen, ser, err):
        if gen != self._gen or self._closing:  # vanhentunut yritys
            if ser is not None and ser != SIM_PORT:
                ser.close()
            return
        if ser is None:
            if err.startswith("wrong_fw:"):
                self._set_conn(tr("wrong_fw", port=err.split(":", 1)[1]), "red")
                self.conn_lbl.setToolTip("")
            else:
                self._set_conn(tr("not_connected"), "red")
                self.conn_lbl.setToolTip(tr("conn_failed", port=self.port_cb.currentText(), e=err))
            return
        self._raw_all = np.full(ANALOG_COUNT, np.nan)
        self._digital = None
        self._dig_state = {}
        self._last_rx = time.time()
        self._warned = False
        THREAD_ERRORS.clear()
        if ser == SIM_PORT:
            self.board = SimLink(self._on_packet)
            text = tr("sim_connected")
        else:
            self.board = SerialLink(ser, self._on_packet)
            text = tr("connected", port=ser.port)
        self.board.start()
        self._send_pullups()
        self.board.send(b"S")
        self._set_conn(text, "#4caf50")
        self.conn_lbl.setToolTip("")
        self.start_btn.setEnabled(True)

    def _send_pullups(self, *_):
        if self.board is not None:
            self.board.send(b"P" if self.pullup_cb.isChecked() else b"p")

    def _on_packet(self, t, analog, digital):
        """Kutsutaan lukusäikeestä jokaiselle paketille (jopa ~10 000/s)."""
        try:
            self._last_rx = time.time()
            self._raw_all = analog  # ADC-raaka-arvot, muunnetaan vasta kun tarvitaan (jopa ~10 000 pakettia/s)
            if digital != self._digital:  # digitaalireunat laudan aikaleimalla
                self._digital = digital
                for i, pin in enumerate(DIGITAL_PINS):
                    value = (digital >> i) & 1
                    if self._dig_state.get(pin) == value:
                        continue
                    self._dig_state[pin] = value
                    if self.recording and pin in self.dbufs:
                        self.dbufs[pin].append(t, value)
                        with self._dig_lock:
                            self._dig_pending.append((t, pin, value))
            # analogit: yksi kehys tallennusväliä kohden
            if self.recording and t >= self._next_keep:
                self._next_keep += self._keep_s
                if self._next_keep <= t:  # jäätiin jälkeen (tai ensimmäinen kehys): ei kuroa kiinni
                    self._next_keep = t + self._keep_s
                if len(self._chans_idx):
                    raw = np.asarray(analog, dtype=np.float64)[self._chans_idx] / ADC_MAX
                    self.buf.append(t, raw * self.scale)
        except Exception:
            THREAD_ERRORS.append(traceback.format_exc())

    def _disconnect(self):
        self._gen += 1  # mitätöi kesken olevat yhdistämiset
        if self.board is not None:
            link, self.board = self.board, None
            link.close()
        self._raw_all = np.zeros(0)
        self._dig_state = {}
        if hasattr(self, "start_btn") and not self.recording:
            self.start_btn.setEnabled(False)

    # ---------- mittaus ----------
    def _toggle(self):
        if self.recording:
            self._stop()
        else:
            self._start()

    def _start(self):
        if self.board is None:
            return
        try:
            vref, ratio = self._ratio()
        except (ValueError, ZeroDivisionError):
            return self._error(tr("r_invalid"))
        self._ratio_value = ratio
        sel = [ch for ch, r in enumerate(self.ch_rows) if r.cb.isChecked() and ch < len(self._raw_all)]
        dsel = [pin for pin, r in self.dig_rows.items() if r.cb.isChecked()]
        if not sel and not dsel:
            return self._error(tr("no_channels"))
        self._save_settings()

        self.chans = sel
        self._chans_idx = np.array(sel)
        self.names = [f"A{ch}" for ch in sel]
        self.scale = np.float32(vref * ratio)
        self._keep_s = self.interval_sb.value() / 1000
        self._next_keep = 0.0
        self.buf = DataBuffer(len(sel))
        self.dbufs = {pin: DataBuffer(1, capacity=1000) for pin in dsel}
        self._build_plots(self.names, [vref * ratio] * len(sel), self.chans, dsel)
        self.follow_cb.setChecked(True)
        self.setWindowTitle("Voltage Tracer for Arduino")

        if self.save_cb.isChecked():
            try:
                self._open_csv(vref, sel)
            except OSError as e:
                return self._error(tr("csv_failed", e=e))
        t0 = time.time()
        with self._dig_lock:
            self._dig_pending = []
            for pin in dsel:  # lähtötila kaistan alkuun
                if self._dig_state.get(pin) is not None:
                    self.dbufs[pin].append(t0, self._dig_state[pin])
                    self._dig_pending.append((t0, pin, self._dig_state[pin]))
        self.recording = True
        self._set_running(True)

    def _stop(self):
        self.recording = False
        self._write_csv()
        if self.csv_file:
            self.csv_file.close()
            self.statusBar().showMessage(tr("saved", path=self.csv_file.name), 10000)
        self.csv_file = self.csv_writer = None
        if self.dcsv_file:
            self.dcsv_file.close()
        self.dcsv_file = self.dcsv_writer = None
        self._set_running(False)

    # ---------- CSV ----------
    def _open_csv(self, vref, chans):
        folder = Path(self.dir_le.text()).expanduser()
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f"jannite_{dt.datetime.now():%Y%m%d_%H%M%S}.csv"
        self.csv_file = open(path, "w", newline="", encoding="utf-8")
        self.csv_file.write(f"# vref={vref} r1={self.r1_le.text() or '-'} "
                            f"r2={self.r2_le.text() or '-'} ratio={self._ratio_value:.6g} "
                            f"interval_ms={self.interval_sb.value():g}\n")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(["time_unix", "local_time", *[f"{n}_V" for n in self.names]])
        self.csv_written = 0
        if self.dbufs:  # digitaalitapahtumat omaan tiedostoon: vain muutokset
            self.dcsv_file = open(path.with_name(path.stem + "_digital.csv"), "w", newline="", encoding="utf-8")
            self.dcsv_file.write(f"# pullup={str(self.pullup_cb.isChecked()).lower()} "
                                 f"pins={','.join(f'D{p}' for p in self.dbufs)}\n")
            self.dcsv_writer = csv.writer(self.dcsv_file)
            self.dcsv_writer.writerow(["time_unix", "local_time", "pin", "value"])
        self.statusBar().showMessage(tr("saving", path=path), 10000)

    def _write_csv(self):
        if self.dcsv_writer:
            with self._dig_lock:
                events, self._dig_pending = self._dig_pending, []
            for ti, pin, value in events:
                stamp = dt.datetime.fromtimestamp(ti).isoformat(sep=" ", timespec="microseconds")
                self.dcsv_writer.writerow([f"{ti:.6f}", stamp, f"D{pin}", value])
            if events:
                self.dcsv_file.flush()
        if not (self.csv_writer and self.buf):
            return
        t, v = self.buf.view()
        if len(t) <= self.csv_written:
            return
        for ti, row in zip(t[self.csv_written:], v[self.csv_written:]):
            stamp = dt.datetime.fromtimestamp(ti).isoformat(sep=" ", timespec="microseconds")
            self.csv_writer.writerow([f"{ti:.6f}", stamp, *(f"{x:.4f}" for x in row)])
        self.csv_written = len(t)
        self.csv_file.flush()

    def _load_csv(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, tr("open_dlg"), self.dir_le.text(), "CSV (*.csv)")
        if not path:
            return
        if path.endswith("_digital.csv"):  # avattiin digitaalitiedosto: käytä sen paria
            path = path[:-len("_digital.csv")] + ".csv"
        dpath = Path(path).with_name(Path(path).stem + "_digital.csv")
        try:
            dbufs = {}
            if dpath.exists():
                d = np.loadtxt(dpath, delimiter=",", skiprows=2, usecols=(0, 3), ndmin=2,
                               converters=None)
                pins = np.loadtxt(dpath, delimiter=",", skiprows=2, usecols=2, dtype=str, ndmin=1)
                for name in dict.fromkeys(pins):
                    m = pins == name
                    dbufs[int(name[1:])] = DataBuffer.from_arrays(d[m, 0], d[m, 1:2])
        except Exception as e:
            return self._error(tr("read_failed", e=e))
        if not Path(path).exists():
            self.buf, self.names, self.dbufs = None, [], dbufs
            self._build_plots([], [], [], sorted(dbufs))
            self._refresh()
            self._show_all()
            self.setWindowTitle(f"Voltage Tracer for Arduino – {dpath.name}")
            return
        try:
            skip, header = 0, None
            with open(path, encoding="utf-8") as f:
                for line in f:
                    skip += 1
                    if not line.startswith("#"):
                        header = line.strip().split(",")
                        break
            vcols = [i for i, h in enumerate(header) if h.endswith("_V")]
            data = np.loadtxt(path, delimiter=",", skiprows=skip,
                              usecols=[0, *vcols], ndmin=2)
        except Exception as e:
            return self._error(tr("read_failed", e=e))
        self.names = [header[i][:-2] for i in vcols]
        idx = [int(n[1:]) if n[1:].isdigit() else i for i, n in enumerate(self.names)]
        self.buf = DataBuffer.from_arrays(data[:, 0], data[:, 1:])
        self.dbufs = dbufs
        self._build_plots(self.names, [None] * len(self.names), idx, sorted(dbufs))
        self._refresh()
        self._show_all()
        self.setWindowTitle(f"Voltage Tracer for Arduino – {Path(path).name}")

    # ---------- päivitys ----------
    def _check_alive(self):
        """Varoittaa, jos lukusäie on kaatunut tai Arduinolta ei tule dataa."""
        dead = not self.board.is_alive()
        silent = time.time() - self._last_rx
        if dead or THREAD_ERRORS:
            self.statusBar().setStyleSheet("color: red;")
            self.statusBar().showMessage(tr("thread_dead"))
            if not self._warned:
                self._warned = True
                msg = THREAD_ERRORS[-1] if THREAD_ERRORS else tr("thread_silent")
                QtWidgets.QMessageBox.critical(self, tr("read_error"), msg[-3000:])
        elif silent > 3.0:
            self.statusBar().setStyleSheet("color: red;")
            self.statusBar().showMessage(tr("no_data", s=silent))
        else:
            self.statusBar().setStyleSheet("")

    def _update_live_values(self):
        """Kanavien nykyarvot aina kun yhteys on auki, myös ilman tallennusta."""
        try:
            vref, ratio = self._ratio()
            scale = vref * ratio
        except (ValueError, ZeroDivisionError):
            scale = None
        for ch, r in enumerate(self.ch_rows):
            raw = self._raw_all[ch] / ADC_MAX if ch < len(self._raw_all) else np.nan
            if scale is None or np.isnan(raw):
                r.value.setText("–")
                r.value.setStyleSheet("")
            else:
                r.value.setText(f"{raw * scale:.3f} V")
                r.value.setStyleSheet("color: red;" if raw >= SATURATION else "")
        for pin, r in self.dig_rows.items():
            state = self._dig_state.get(pin)
            r.value.setText("–" if state is None else str(state))

    def _refresh(self):
        if self.board is not None:
            self._check_alive()
        self._update_live_values()
        if not self.plots:
            return
        if self.buf and self.curves:
            t, v = self.buf.view()
            for i, c in enumerate(self.curves):
                c.setData(t, v[:, i])
        span = self._time_span()
        t_end = time.time() if self.recording else (span[1] if span else 0)
        for pin, c in zip(self.dpins, self.dcurves):
            dtimes, dvals = self.dbufs[pin].view()
            c.setData(*step_xy(dtimes, dvals[:, 0], t_end))
        if not self.recording:
            return
        self._write_csv()
        if self.follow_cb.isChecked():
            w = self.window_cb.currentData()
            self.plots[0].setXRange(t_end - w, t_end, padding=0)

    def closeEvent(self, e):
        self._closing = True
        if self.recording:
            self._stop()
        self._disconnect()
        self._save_settings()
        super().closeEvent(e)


def main():
    pg.setConfigOptions(antialias=False)
    app = QtWidgets.QApplication(sys.argv)
    app.setOrganizationName("arttupii")
    app.setApplicationName("VoltageTracer")
    global LANG
    saved = QtCore.QSettings().value("language", "")
    LANG = saved if saved in LANGUAGES else (
        "fi" if QtCore.QLocale.system().name().startswith("fi") else "en")
    apply_theme(QtCore.QSettings().value("dark", "true") in (True, "true"))
    app.main_window = MainWindow()
    app.main_window.show()

    # Ctrl+C konsolissa: sulje ikkuna hallitusti (mittaus pysähtyy, CSV ja asetukset tallentuvat).
    # Qt:n tapahtumasilmukka ei päästä Pythonia käsittelemään signaaleja, joten herätetään se ajastimella.
    def on_sigint(*_):
        app.main_window.close()
        app.quit()
    signal.signal(signal.SIGINT, on_sigint)
    wake = QtCore.QTimer()
    wake.timeout.connect(lambda: None)
    wake.start(200)
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
