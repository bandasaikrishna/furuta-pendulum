#!/usr/bin/env python3
"""
Furuta pendulum - live plotter for the video (Third I Robotics, SMC board demo)

Opens the controller ESP32's serial port, switches its live stream on ('r'),
and plots, in real time:
    pendulum angle [deg]   arm angle [deg]   motor command [rad/s^2]
over a scrolling time window. Commands (b, u, x, a 90, j -45, ...) are typed in
the box at the bottom - the plotter owns the serial port, so the Arduino
Serial Monitor must be closed. Every line received is also written to a log
file (logs/furuta_<date>_<time>.csv) with a PC timestamp.

Install once:   pip install pyserial pyqtgraph PyQt5
Run:            python live_plotter.py --port COM5
                python live_plotter.py --list           (show serial ports)
Options:        --window 6   (seconds shown)   --upright 15   (pendulum zoom, deg)
                --light      (white background for a bright video edit)

Keys: Enter = send the command, Up/Down = command history, F11 = full screen,
      Space (in the plot) = freeze / unfreeze the traces.
"""
import argparse
import collections
import os
import queue
import sys
import threading
import time
import traceback

import serial
import serial.tools.list_ports
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

BAUD = 921600
STREAM_HZ = 100
MODES = ["IDLE", "ARMED", "BALANCE", "SWINGUP", "SIGNTEST", "CALIB", "MOVETEST", "STILLTEST"]

# colours: pendulum and arm match the physics animation (one accent each)
C_PEND = (255, 159, 67)     # orange
C_ARM = (84, 160, 255)      # blue
C_CMD = (180, 180, 180)     # grey


def parse_stream(line):
    """'theta,alpha,u,w,follow,mode' -> tuple, or None for any other line."""
    p = line.split(",")
    if len(p) != 6:
        return None
    try:
        th, al, u, w, fo = (float(x) for x in p[:5])
        mode = int(p[5])
    except ValueError:
        return None
    return th, al, u, w, fo, mode


class SerialWorker(threading.Thread):
    """Reads lines, timestamps them, logs them, hands them to the GUI."""

    def __init__(self, port, baud, log_path):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.log = open(log_path, "w", buffering=1, encoding="utf-8")
        self.log.write("pc_time_s,line\n")
        self.t0 = time.perf_counter()
        self.data = queue.Queue()     # (t, th, al, u, w, mode)
        self.text = queue.Queue()     # message lines for the text pane
        self.running = True
        self.last_t = None
        self.bytes_in = 0
        self.lock = threading.Lock()

    def send(self, cmd):
        with self.lock:
            self.ser.write((cmd.strip() + "\n").encode())
        self.log.write(f"{time.perf_counter() - self.t0:.4f},>>> {cmd.strip()}\n")

    def run(self):
        buf = b""
        while self.running:
            try:
                chunk = self.ser.read(4096)
            except (serial.SerialException, OSError, TypeError) as e:
                if self.running:                  # not just the port closing on exit
                    self.text.put(f"# !! serial error: {e}  (USB unplugged? restart the plotter)")
                break
            if not chunk:
                continue
            self.bytes_in += len(chunk)
            try:
                buf = self._process(buf + chunk)
            except Exception:                     # never let one bad line kill the reader
                tb = traceback.format_exc()
                print(tb, file=sys.stderr)
                self.text.put("# !! plotter error (details in the console): " + tb.strip().splitlines()[-1])
                buf = b""

    def _process(self, buf):
        if True:
            *lines, buf = buf.split(b"\n")
            now = time.perf_counter() - self.t0
            # USB delivers several 10 ms samples in one chunk: spread them evenly between the
            # previous chunk and now, so the traces are smooth instead of stepped
            nd = sum(1 for raw in lines if parse_stream(raw.decode(errors="replace").strip()))
            start = self.last_t if (self.last_t is not None and now - self.last_t < 0.2) else now - nd / STREAM_HZ
            k = 0
            for raw in lines:
                line = raw.decode(errors="replace").strip()
                if not line:
                    continue
                s = parse_stream(line)
                if s:
                    k += 1
                    t = start + (now - start) * k / nd
                    self.log.write(f"{t:.4f},{line}\n")
                    self.data.put((t,) + s)
                    self.last_t = t
                    continue
                self.log.write(f"{now:.4f},{line}\n")
                if line.startswith("#") or not line[:1].isdigit():
                    # '#' messages and status lines; RECORD rows (digits first) go to the log only
                    self.text.put(line)
        return buf

    def close(self):
        self.running = False
        self.join(timeout=0.5)                    # let the reader finish its last read
        try:
            self.ser.close()
        finally:
            self.log.close()


class Plotter(QtWidgets.QMainWindow):
    def __init__(self, worker, window_s, upright_deg, light):
        super().__init__()
        self.w = worker
        self.window_s = window_s
        self.upright = upright_deg
        self.frozen = False
        self.stream_seen = 0.0
        self.r_sent_at = None
        self.history, self.hist_i = [], 0
        n = int(window_s * STREAM_HZ * 1.5)
        self.t, self.th, self.al, self.u = (collections.deque(maxlen=n) for _ in range(4))
        self.mode = 0
        self.warned = False

        self.setWindowTitle("Furuta pendulum - live data (SMC board)")
        central = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(central)
        lay.setContentsMargins(8, 8, 8, 8)

        # header: mode + live numbers
        self.header = QtWidgets.QLabel()
        f = self.header.font(); f.setPointSize(16); f.setBold(True); self.header.setFont(f)
        lay.addWidget(self.header)

        # plots
        pg.setConfigOptions(antialias=True, background="w" if light else "k",
                            foreground="k" if light else "w")
        self.gl = pg.GraphicsLayoutWidget()
        lay.addWidget(self.gl, stretch=1)
        self.p_th = self.gl.addPlot(row=0, col=0)
        self.p_al = self.gl.addPlot(row=1, col=0)
        self.p_u = self.gl.addPlot(row=2, col=0)
        for p, name, unit, c in ((self.p_th, "Pendulum angle", "deg", C_PEND),
                                 (self.p_al, "Arm angle", "deg", C_ARM),
                                 (self.p_u, "Motor command (arm acceleration)", "rad/s²", C_CMD)):
            p.setTitle(f"{name} [{unit}]", color=pg.mkColor(c), size="13pt", justify="left")
            p.showGrid(x=True, y=True, alpha=0.25)
            p.setMouseEnabled(x=False, y=False)
            p.hideButtons()
            p.getAxis("left").setWidth(56)
            if p is self.p_u:
                p.setLabel("bottom", "seconds ago  (0 = now)")
            else:
                p.getAxis("bottom").setStyle(showValues=False)
            p.addLine(y=0, pen=pg.mkPen((128, 128, 128), width=1, style=QtCore.Qt.DashLine))
        self.p_al.setXLink(self.p_th)
        self.p_u.setXLink(self.p_th)
        self.c_th = self.p_th.plot(pen=pg.mkPen(C_PEND, width=2.5))
        self.c_al = self.p_al.plot(pen=pg.mkPen(C_ARM, width=2.5))
        self.c_u = self.p_u.plot(pen=pg.mkPen(C_CMD, width=1.5))

        # messages
        self.msgs = QtWidgets.QPlainTextEdit()
        self.msgs.setReadOnly(True)
        self.msgs.setMaximumBlockCount(300)
        self.msgs.setFixedHeight(110)
        mono = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont)
        mono.setPointSize(10)
        self.msgs.setFont(mono)
        lay.addWidget(self.msgs)

        # command row
        row = QtWidgets.QHBoxLayout()
        self.cmd = QtWidgets.QLineEdit()
        self.cmd.setPlaceholderText("command:  b  u  x  a 90  j -45  a 0 20  p ...   (Enter to send)")
        cf = self.cmd.font(); cf.setPointSize(13); self.cmd.setFont(cf)
        self.cmd.returnPressed.connect(self.send_cmd)
        self.cmd.installEventFilter(self)
        row.addWidget(self.cmd, stretch=1)
        for label in ("b", "u", "x", "a 0"):
            btn = QtWidgets.QPushButton(label)
            btn.setFixedWidth(60)
            btn.clicked.connect(lambda _=False, c=label: self.send(c))
            row.addWidget(btn)
        lay.addLayout(row)
        self.setCentralWidget(central)
        self.resize(1280, 860)

        QtWidgets.QShortcut(QtGui.QKeySequence("F11"), self, self.toggle_full)
        self.gl.keyPressEvent = self.plot_key

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(30)
        # the ESP32-S3 may reboot when the port opens: switch the stream on after it has booted
        QtCore.QTimer.singleShot(2500, self.ensure_stream)

    # ---- stream on/off: 'r' toggles, so check the reply -------------------------------------
    def ensure_stream(self):
        if time.perf_counter() - self.w.t0 - self.stream_seen > 0.5:
            self.send("r", echo=False)
            self.r_sent_at = time.perf_counter()

    def send(self, c, echo=True):
        try:
            self.w.send(c)
        except serial.SerialException as e:
            self.msgs.appendPlainText(f"# !! could not send: {e}")
            return
        if echo:
            self.msgs.appendPlainText(f">>> {c}")

    def send_cmd(self):
        c = self.cmd.text().strip()
        if not c:
            return
        if c == "r":
            self.msgs.appendPlainText("# the plotter keeps the live stream on by itself ('r' not sent)")
        else:
            self.send(c)
        self.history.append(c)
        self.hist_i = len(self.history)
        self.cmd.clear()

    def eventFilter(self, obj, ev):
        if obj is self.cmd and ev.type() == QtCore.QEvent.KeyPress and self.history:
            if ev.key() == QtCore.Qt.Key_Up:
                self.hist_i = max(0, self.hist_i - 1)
                self.cmd.setText(self.history[self.hist_i]); return True
            if ev.key() == QtCore.Qt.Key_Down:
                self.hist_i = min(len(self.history), self.hist_i + 1)
                self.cmd.setText(self.history[self.hist_i] if self.hist_i < len(self.history) else "")
                return True
        return super().eventFilter(obj, ev)

    def plot_key(self, ev):
        if ev.key() == QtCore.Qt.Key_Space:
            self.frozen = not self.frozen

    def toggle_full(self):
        self.showNormal() if self.isFullScreen() else self.showFullScreen()

    # ---- refresh ----------------------------------------------------------------------------
    def tick(self):
        while True:
            try:
                line = self.w.text.get_nowait()
            except queue.Empty:
                break
            self.msgs.appendPlainText(line)
            if "live data OFF" in line:            # our 'r' found it already on: switch it back on
                self.send("r", echo=False)
            if "controller reset reason" in line:  # board rebooted: stream is off again
                QtCore.QTimer.singleShot(2000, self.ensure_stream)
        got = False
        while True:
            try:
                t, th, al, u, _w, _fo, mode = self.w.data.get_nowait()
            except queue.Empty:
                break
            got = True
            self.t.append(t); self.th.append(th); self.al.append(al); self.u.append(u)
            self.mode = mode
            self.stream_seen = t
        if not self.t:
            self.header.setText("waiting for data ...  (Serial Monitor closed? right COM port?)")
            return
        name = MODES[self.mode] if 0 <= self.mode < len(MODES) else str(self.mode)
        # watchdog: tell apart "controller went quiet" from "plotter stopped reading"
        silent = time.perf_counter() - self.w.t0 - self.t[-1]
        if not self.w.is_alive():
            self.header.setText("READER STOPPED - see the message box / console, restart the plotter")
            self.header.setStyleSheet("color: red")
            return
        if silent > 1.0:
            self.header.setText(f"NO DATA from the controller for {silent:.0f} s"
                                f"   (bytes received so far: {self.w.bytes_in})")
            self.header.setStyleSheet("color: red")
            if not self.warned:
                self.warned = True
                self.msgs.appendPlainText(f"# !! controller stopped sending at {self.t[-1]:.2f} s "
                                          f"(last mode {name}) - log: {self.w.log.name}")
            return
        self.warned = False
        self.header.setStyleSheet("")
        self.header.setText(f"{name}     pendulum {self.th[-1]:+7.1f}°     arm {self.al[-1]:+7.1f}°")
        if self.frozen or not got:
            return
        tn = self.t[-1]
        t = [x - tn for x in self.t]                # 0 = now, history to the left
        self.c_th.setData(t, list(self.th))
        self.c_al.setData(t, list(self.al))
        self.c_u.setData(t, list(self.u))
        self.p_th.setXRange(-self.window_s, 0, padding=0)
        # pendulum: zoom on upright while balancing, full circle while swinging
        if name in ("BALANCE", "ARMED") and abs(self.th[-1]) < self.upright:
            self.p_th.setYRange(-self.upright, self.upright, padding=0)
        else:
            self.p_th.setYRange(-180, 180, padding=0)
        vis = [a for x, a in zip(t, self.al) if x > -self.window_s]
        lo, hi = min(vis + [-10.0]), max(vis + [10.0])
        self.p_al.setYRange(lo - 5, hi + 5, padding=0)
        self.p_u.setYRange(-80, 80, padding=0)

    def closeEvent(self, ev):
        try:
            self.w.send("x")                      # stop the motor when the plotter closes
            self.w.send("r")                      # and leave the stream off
        except Exception:
            pass
        self.w.close()
        super().closeEvent(ev)


def main():
    ap = argparse.ArgumentParser(description="Furuta pendulum live plotter")
    ap.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--window", type=float, default=6.0, help="seconds shown (default 6)")
    ap.add_argument("--upright", type=float, default=15.0, help="pendulum zoom while balancing, +/- deg")
    ap.add_argument("--light", action="store_true", help="white background")
    ap.add_argument("--logdir", default="logs")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    a = ap.parse_args()

    if a.list or not a.port:
        for p in serial.tools.list_ports.comports():
            print(f"{p.device:12s} {p.description}")
        if not a.port:
            print("\nrun again with --port <one of the above>")
        return
    os.makedirs(a.logdir, exist_ok=True)
    log_path = os.path.join(a.logdir, time.strftime("furuta_%Y%m%d_%H%M%S.csv"))
    w = SerialWorker(a.port, a.baud, log_path)
    w.start()
    app = QtWidgets.QApplication(sys.argv)
    win = Plotter(w, a.window, a.upright, a.light)
    win.show()
    print(f"logging to {log_path}")
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
