#!/usr/bin/env python3
"""
Voltage Tracer for Arduino – nauhoittaa Arduinon analogiatulot ja piirtää ne aikajanalle.

Arduinoon:  Arduino IDE → File → Examples → Firmata → AnalogFirmata
Asennus:    pip install pyfirmata2 pyqtgraph PySide6 numpy
Käyttö:     python voltage_tracer.py

Hiiri kuvaajassa:  rulla = zoomaa aikaa, vedä = siirrä, oikea nappi = näkymävalikko.
Kursoriviiva näyttää kaikkien kanavien arvot tilarivillä.
"""
import csv
import json
import datetime as dt
import sys
import threading
import time
import traceback
from functools import partial
from pathlib import Path

import numpy as np
import pyfirmata2
import pyqtgraph as pg
import serial.tools.list_ports
from PySide6 import QtCore, QtGui, QtWidgets

# Näyttönimi -> (pyfirmata2-luokka, analogitulojen määrä)
BOARD_TYPES = {
    "Uno / Leonardo (A0–A5)": ("Arduino", 6),
    "Nano (A0–A7)": ("ArduinoNano", 8),
    "Mega (A0–A15)": ("ArduinoMega", 16),
}
BOARD_TYPES = {k: v for k, v in BOARD_TYPES.items() if hasattr(pyfirmata2, v[0])}

WINDOWS = [("10 s", 10), ("1 min", 60), ("10 min", 600), ("1 h", 3600),
           ("6 h", 6 * 3600), ("24 h", 24 * 3600), ("7 vrk", 7 * 24 * 3600)]

THREAD_ERRORS = []  # taustasäikeiden kaatumiset (pyfirmata2:n lukusäie)


def _thread_excepthook(args):
    THREAD_ERRORS.append("".join(traceback.format_exception(
        args.exc_type, args.exc_value, args.exc_traceback)))
    sys.__excepthook__(args.exc_type, args.exc_value, args.exc_traceback)


threading.excepthook = _thread_excepthook

SATURATION = 0.998  # raaka-arvo (0..1), jonka yli ADC katsotaan saturoituneeksi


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


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Voltage Tracer for Arduino")
        self.board = None
        self.buf = None
        self.names, self.chans = [], []
        self.plots, self.curves, self.vlines = [], [], []
        self.fullscales = []
        self.csv_file = self.csv_writer = None
        self.csv_written = 0
        self.settings = QtCore.QSettings()
        self._ch_cfg = self._read_json("channels", {})
        self._build_ui()
        self.resize(1400, 850)
        self._load_settings()
        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(100)
        self.timer.timeout.connect(self._refresh)
        self.timer.start()

    # ---------- käyttöliittymä ----------
    def _build_ui(self):
        side = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(side)

        g = QtWidgets.QGroupBox("Yhteys")
        f = QtWidgets.QFormLayout(g)
        self.port_cb = QtWidgets.QComboBox()
        refresh = QtWidgets.QToolButton(text="⟳")
        refresh.setToolTip("Päivitä porttilista")
        refresh.clicked.connect(self._fill_ports)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.port_cb, 1)
        row.addWidget(refresh)
        f.addRow("Portti", row)
        self.board_cb = QtWidgets.QComboBox()
        self.board_cb.addItems(list(BOARD_TYPES))
        self.board_cb.currentTextChanged.connect(self._build_channel_rows)
        f.addRow("Lauta", self.board_cb)
        self.interval_sb = QtWidgets.QSpinBox(minimum=1, maximum=60000, value=20, suffix=" ms")
        self.interval_sb.setToolTip("Firmatan näytteenväli. Käytännön minimi ~10 ms (57600 baud).")
        f.addRow("Näytteenväli", self.interval_sb)
        self.vref_cb = QtWidgets.QComboBox(editable=True)
        self.vref_cb.addItems(["5.0", "3.3", "1.1", "2.56"])
        self.vref_cb.setToolTip("ADC:n referenssijännite. Tarkkuutta varten mittaa todellinen\n"
                                "5 V / AREF yleismittarilla ja kirjoita arvo tähän.")
        f.addRow("Vref (V)", self.vref_cb)
        self.ratio_sb = QtWidgets.QDoubleSpinBox(decimals=3, minimum=0.001, maximum=10000,
                                                 value=1.0, singleStep=0.1)
        self.ratio_sb.setToolTip("Jännitteenjakajan muuntosuhde = (R1 + R2) / R2\n"
                                 "R1 = ylävastus, R2 = vastus maahan.\n"
                                 "Esim. 100k / 10k → 11")
        f.addRow("Muuntosuhde", self.ratio_sb)
        lay.addWidget(g)

        g = QtWidgets.QGroupBox("Kanavat")
        self.ch_grid = QtWidgets.QGridLayout(g)
        self.ch_rows = []
        lay.addWidget(g)
        self._build_channel_rows()

        g = QtWidgets.QGroupBox("Tallennus")
        f = QtWidgets.QFormLayout(g)
        self.save_cb = QtWidgets.QCheckBox("Tallenna CSV-tiedostoon", checked=True)
        f.addRow(self.save_cb)
        self.dir_le = QtWidgets.QLineEdit(str(Path.home() / "jannitelogi"))
        browse = QtWidgets.QToolButton(text="…")
        browse.clicked.connect(self._browse_dir)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.dir_le, 1)
        row.addWidget(browse)
        f.addRow("Kansio", row)
        lay.addWidget(g)

        self.start_btn = QtWidgets.QPushButton("▶ Aloita")
        self.start_btn.setMinimumHeight(36)
        self.start_btn.clicked.connect(self._toggle)
        lay.addWidget(self.start_btn)
        self.open_btn = QtWidgets.QPushButton("Avaa tallennettu CSV…")
        self.open_btn.clicked.connect(self._load_csv)
        lay.addWidget(self.open_btn)

        g = QtWidgets.QGroupBox("Näkymä")
        f = QtWidgets.QFormLayout(g)
        self.follow_cb = QtWidgets.QCheckBox("Seuraa uusinta", checked=True)
        f.addRow(self.follow_cb)
        self.window_cb = QtWidgets.QComboBox()
        for label, sec in WINDOWS:
            self.window_cb.addItem(label, sec)
        self.window_cb.setCurrentIndex(1)
        self.window_cb.currentIndexChanged.connect(lambda *_: self.follow_cb.setChecked(True))
        f.addRow("Ikkuna", self.window_cb)
        self.yauto_cb = QtWidgets.QCheckBox("Y-akseli automaattisesti")
        self.yauto_cb.toggled.connect(self._apply_y)
        f.addRow(self.yauto_cb)
        all_btn = QtWidgets.QPushButton("Koko historia")
        all_btn.clicked.connect(self._show_all)
        f.addRow(all_btn)
        lay.addWidget(g)
        lay.addStretch()

        scroll = QtWidgets.QScrollArea(widgetResizable=True)
        scroll.setWidget(side)
        scroll.setMinimumWidth(320)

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

        self._settings_widgets = [self.port_cb, refresh, self.board_cb, self.interval_sb,
                                  self.vref_cb, self.ratio_sb, self.save_cb, self.dir_le, browse]
        self._fill_ports()

    def _fill_ports(self):
        self.port_cb.clear()
        self.port_cb.addItem("Automaattinen", None)
        for p in sorted(serial.tools.list_ports.comports(), key=lambda p: p.device):
            self.port_cb.addItem(f"{p.device} – {p.description}", p.device)

    def _build_channel_rows(self, *_):
        while self.ch_grid.count():
            w = self.ch_grid.takeAt(0).widget()
            if w:
                w.deleteLater()
        for col, h in enumerate(("Tulo", "Nyt")):
            self.ch_grid.addWidget(QtWidgets.QLabel(f"<b>{h}</b>"), 0, col)
        n = BOARD_TYPES[self.board_cb.currentText()][1]
        self.ch_rows = [ChannelRow(self.ch_grid, ch + 1, ch) for ch in range(n)]
        for ch, r in enumerate(self.ch_rows):
            enabled = self._ch_cfg.get(str(ch), True)
            if isinstance(enabled, list):  # vanha muoto [enabled, ratio]
                enabled = enabled[0]
            r.cb.setChecked(bool(enabled))

    # ---------- asetukset ----------
    def _read_json(self, key, default):
        try:
            return json.loads(self.settings.value(key, ""))
        except (TypeError, ValueError):
            return default

    def _load_settings(self):
        s = self.settings
        board = s.value("board", "")
        if board in BOARD_TYPES:
            self.board_cb.setCurrentText(board)  # rakentaa kanavarivit tallennetuilla arvoilla
        i = self.port_cb.findData(s.value("port", ""))
        if i >= 0:
            self.port_cb.setCurrentIndex(i)
        self.interval_sb.setValue(int(s.value("interval_ms", self.interval_sb.value())))
        self.vref_cb.setCurrentText(str(s.value("vref", self.vref_cb.currentText())))
        self.ratio_sb.setValue(float(s.value("ratio", self.ratio_sb.value())))
        self.save_cb.setChecked(s.value("save_csv", "true") in (True, "true"))
        self.dir_le.setText(str(s.value("csv_dir", self.dir_le.text())))
        self.window_cb.setCurrentIndex(int(s.value("window_idx", self.window_cb.currentIndex())))
        self.follow_cb.setChecked(True)
        self.yauto_cb.setChecked(s.value("y_auto", "false") in (True, "true"))
        geom = s.value("geometry")
        if geom is not None:
            self.restoreGeometry(geom)

    def _save_settings(self):
        for ch, r in enumerate(self.ch_rows):
            self._ch_cfg[str(ch)] = r.cb.isChecked()
        s = self.settings
        s.setValue("channels", json.dumps(self._ch_cfg))
        s.setValue("board", self.board_cb.currentText())
        s.setValue("port", self.port_cb.currentData() or "")
        s.setValue("interval_ms", self.interval_sb.value())
        s.setValue("vref", self.vref_cb.currentText())
        s.setValue("ratio", self.ratio_sb.value())
        s.setValue("save_csv", "true" if self.save_cb.isChecked() else "false")
        s.setValue("csv_dir", self.dir_le.text())
        s.setValue("window_idx", self.window_cb.currentIndex())
        s.setValue("y_auto", "true" if self.yauto_cb.isChecked() else "false")
        s.setValue("geometry", self.saveGeometry())
        s.sync()

    def _browse_dir(self):
        d = QtWidgets.QFileDialog.getExistingDirectory(self, "Tallennuskansio", self.dir_le.text())
        if d:
            self.dir_le.setText(d)

    def _set_running(self, running):
        for w in self._settings_widgets:
            w.setEnabled(not running)
        for r in self.ch_rows:
            r.set_enabled(not running)
        self.open_btn.setEnabled(not running)
        self.start_btn.setText("■ Pysäytä" if running else "▶ Aloita")

    def _error(self, msg):
        QtWidgets.QMessageBox.warning(self, "Virhe", msg)

    # ---------- kuvaajat ----------
    def _build_plots(self, names, fullscales, color_idx):
        self.glw.clear()
        self.plots, self.curves, self.vlines = [], [], []
        self.fullscales = fullscales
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
        for p in self.plots[:-1]:
            p.getAxis("bottom").setStyle(showValues=False)
        self._apply_y()

    def _apply_y(self, *_):
        for p, fs in zip(self.plots, self.fullscales):
            if self.yauto_cb.isChecked() or not fs:
                p.enableAutoRange(y=True)
            else:
                p.setYRange(0, fs, padding=0.02)

    def _show_all(self):
        self.follow_cb.setChecked(False)
        if self.buf and self.plots:
            t, _ = self.buf.view()
            if len(t) > 1:
                self.plots[0].setXRange(t[0], t[-1], padding=0.01)

    def _mouse_moved(self, pos):
        if not self.plots or not self.buf:
            return
        if not any(p.sceneBoundingRect().contains(pos) for p in self.plots):
            return
        x = self.plots[0].vb.mapSceneToView(pos).x()
        for vl in self.vlines:
            vl.setPos(x)
        t, v = self.buf.view()
        if not len(t):
            return
        i = int(np.clip(np.searchsorted(t, x), 0, len(t) - 1))
        if i > 0 and abs(t[i - 1] - x) < abs(t[i] - x):
            i -= 1
        when = dt.datetime.fromtimestamp(t[i]).strftime("%d.%m.%Y %H:%M:%S.%f")[:-3]
        vals = "   ".join(f"{n}={v[i, k]:7.3f} V" for k, n in enumerate(self.names))
        self.readout.setText(f"{when}   {vals}")

    # ---------- mittaus ----------
    def _toggle(self):
        if self.board:
            self._stop()
        else:
            self._start()

    def _start(self):
        try:
            vref = float(self.vref_cb.currentText().replace(",", "."))
        except ValueError:
            return self._error("Vref ei ole luku.")
        ratio = self.ratio_sb.value()
        sel = [(ch, ratio) for ch, r in enumerate(self.ch_rows) if r.cb.isChecked()]
        if not sel:
            return self._error("Valitse vähintään yksi kanava.")
        self._save_settings()

        cls = getattr(pyfirmata2, BOARD_TYPES[self.board_cb.currentText()][0])
        port = self.port_cb.currentData() or cls.AUTODETECT
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            board = cls(port)
        except Exception as e:
            return self._error(f"Yhteys epäonnistui ({port}):\n{e}\n\n"
                               "Onko Arduinossa AnalogFirmata (tai StandardFirmata) ja onko portti vapaa "
                               "(esim. Serial Monitor kiinni)?")
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()

        self.chans = [ch for ch, _ in sel]
        self.names = [f"A{ch}" for ch in self.chans]
        self.scale = np.array([vref * r for _, r in sel], dtype=np.float32)
        self._raw = np.zeros(len(sel))
        self._latest = np.full(len(sel), np.nan, dtype=np.float32)
        self._last_k = len(sel) - 1
        self._warned = False
        self._started_at = time.time()
        THREAD_ERRORS.clear()
        self.buf = DataBuffer(len(sel))
        self._build_plots(self.names, list(self.scale), self.chans)
        self.follow_cb.setChecked(True)

        if self.save_cb.isChecked():
            try:
                self._open_csv(vref, sel)
            except OSError as e:
                board.exit()
                return self._error(f"CSV-tiedostoa ei voitu luoda:\n{e}")

        self.board = board
        board.samplingOn(self.interval_sb.value())
        for k, ch in enumerate(self.chans):
            pin = board.analog[ch]
            pin.register_callback(partial(self._on_sample, k))
            pin.enable_reporting()
        self._set_running(True)

    def _on_sample(self, k, value):
        """Kutsutaan pyfirmata2:n säikeestä. value = 0..1 (ADC / 1023)."""
        if value is None:
            return
        try:
            self._raw[k] = value
            self._latest[k] = value * self.scale[k]
            # Firmata raportoi pinnit nousevassa järjestyksessä: viimeinen pinni sulkee kehyksen
            if k == self._last_k:
                self.buf.append(time.time(), self._latest)
        except Exception:
            THREAD_ERRORS.append(traceback.format_exc())

    def _stop(self):
        board, self.board = self.board, None
        for fn in (board.samplingOff, board.exit):
            try:
                fn()
            except Exception:
                pass
        self._write_csv()
        if self.csv_file:
            self.csv_file.close()
            self.statusBar().showMessage(f"Tallennettu: {self.csv_file.name}", 10000)
        self.csv_file = self.csv_writer = None
        self._set_running(False)

    # ---------- CSV ----------
    def _open_csv(self, vref, sel):
        folder = Path(self.dir_le.text()).expanduser()
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f"jannite_{dt.datetime.now():%Y%m%d_%H%M%S}.csv"
        self.csv_file = open(path, "w", newline="", encoding="utf-8")
        self.csv_file.write(f"# vref={vref} ratio={self.ratio_sb.value()} "
                            f"interval_ms={self.interval_sb.value()}\n")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(["time_unix", "local_time", *[f"{n}_V" for n in self.names]])
        self.csv_written = 0
        self.statusBar().showMessage(f"Tallennetaan: {path}", 10000)

    def _write_csv(self):
        if not (self.csv_writer and self.buf):
            return
        t, v = self.buf.view()
        if len(t) <= self.csv_written:
            return
        for ti, row in zip(t[self.csv_written:], v[self.csv_written:]):
            stamp = dt.datetime.fromtimestamp(ti).isoformat(sep=" ", timespec="milliseconds")
            self.csv_writer.writerow([f"{ti:.3f}", stamp, *(f"{x:.4f}" for x in row)])
        self.csv_written = len(t)
        self.csv_file.flush()

    def _load_csv(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Avaa mittaus", self.dir_le.text(), "CSV (*.csv)")
        if not path:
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
            return self._error(f"Tiedoston luku epäonnistui:\n{e}")
        self.names = [header[i][:-2] for i in vcols]
        idx = [int(n[1:]) if n[1:].isdigit() else i for i, n in enumerate(self.names)]
        self.buf = DataBuffer.from_arrays(data[:, 0], data[:, 1:])
        self._build_plots(self.names, [None] * len(self.names), idx)
        self._refresh()
        self._show_all()
        self.setWindowTitle(f"Voltage Tracer for Arduino – {Path(path).name}")

    # ---------- päivitys ----------
    def _check_alive(self, t):
        """Varoittaa, jos lukusäie on kaatunut tai Arduinolta ei tule dataa."""
        thread = getattr(self.board, "samplerThread", None)
        dead = thread is not None and not thread.is_alive()
        last = t[-1] if len(t) else self._started_at
        silent = time.time() - last
        limit = max(3.0, 10 * self.interval_sb.value() / 1000)
        if dead or THREAD_ERRORS:
            self.statusBar().setStyleSheet("color: red;")
            self.statusBar().showMessage("Lukusäie kaatui – data ei päivity. Pysäytä ja aloita uudelleen.")
            if not self._warned:
                self._warned = True
                msg = THREAD_ERRORS[-1] if THREAD_ERRORS else "Lukusäie pysähtyi ilman virheilmoitusta."
                QtWidgets.QMessageBox.critical(self, "Lukuvirhe", msg[-3000:])
        elif silent > limit:
            self.statusBar().setStyleSheet("color: red;")
            self.statusBar().showMessage(f"Ei dataa Arduinolta {silent:.0f} s")
        else:
            self.statusBar().setStyleSheet("")

    def _refresh(self):
        if not self.buf or not self.curves:
            return
        t, v = self.buf.view()
        if self.board:
            self._check_alive(t)
        if not len(t):
            return
        for i, c in enumerate(self.curves):
            c.setData(t, v[:, i])
        if not self.board:
            return
        for k, ch in enumerate(self.chans):
            lbl = self.ch_rows[ch].value
            lbl.setText(f"{v[-1, k]:.3f} V")
            lbl.setStyleSheet("color: red;" if self._raw[k] >= SATURATION else "")
        self._write_csv()
        if self.follow_cb.isChecked():
            w = self.window_cb.currentData()
            self.plots[0].setXRange(t[-1] - w, t[-1], padding=0)

    def closeEvent(self, e):
        if self.board:
            self._stop()
        self._save_settings()
        super().closeEvent(e)


def main():
    pg.setConfigOptions(antialias=False)
    app = QtWidgets.QApplication(sys.argv)
    app.setOrganizationName("arttupii")
    app.setApplicationName("VoltageTracer")
    w = MainWindow()
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
