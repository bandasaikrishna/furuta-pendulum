#!/usr/bin/env python3
"""
Furuta pendulum (SMC standalone) - live plotter + command console, over WiFi or USB   (v3)
Third I Robotics

v2: connect / disconnect from the window (WiFi address or USB port), a "Board WiFi..."
dialog that sets the board's network (SSID + password), and a live drawing of the rig:
arm seen from above, pendulum seen from the side.
v3: "Driver..." button to choose the motor driver module (TMC2209 / TMC5160 / A4988; needs firmware 1.2.2+).

WiFi (no cable on the arm):
    python furuta_plotter.py --host smc-furuta.local      (or the board's IP address)
  - commands go to the board's console (TCP port 23)
  - live data comes over UDP port 4210 (the plotter subscribes by itself;
    allow Python through the Windows firewall the first time it asks)

USB (for the first setup, or if WiFi is not available):
    python furuta_plotter.py --port COM5                   (--list shows the ports)
  - the plotter switches the board's text stream on ('r')
  - close the Arduino Serial Monitor first: only one program can own the port

Plots: pendulum angle, arm angle, motor command (arm acceleration), over a
scrolling window. Type any firmware command in the box at the bottom
(b, u, x, a 90, j -45, set k2 -320, params, save, p, w ...).
Every line and every data sample is logged to logs/furuta_<date>_<time>*.csv.

Start without arguments and pick the connection in the window, or as before:
    python furuta_plotter_v2.py --host smc-furuta.local   |   --port COM5

Install once:   pip install pyserial pyqtgraph PyQt5
Options:        --window 6 (seconds shown)  --upright 15 (pendulum zoom while balancing)
                --light (white background)
Keys: Enter = send, Up/Down = command history, F11 = full screen,
      Space (in the plot) = freeze / unfreeze.
"""
import argparse
import collections
import os
import queue
import socket
import sys
import threading
import time
import traceback

import re

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

MODES = ["IDLE", "ARMED", "BALANCE", "SWINGUP", "SIGNTEST", "CALIB", "MOVETEST", "STILLTEST"]
CONSOLE_PORT = 23
DATA_PORT = 4210
STREAM_HZ = 100

C_PEND = (255, 159, 67)     # orange
C_ARM = (84, 160, 255)      # blue
C_CMD = (180, 180, 180)     # grey


def parse_text_stream(line):
    """USB text stream 'theta,alpha,u,w,step_diff,mode' -> tuple or None."""
    p = line.split(",")
    if len(p) != 6:
        return None
    try:
        th, al, u, w, sd = (float(x) for x in p[:5])
        mode = int(p[5])
    except ValueError:
        return None
    return th, al, u, w, sd, mode


def parse_udp_line(line):
    """'D,ms,theta,alpha,u,w,theta_rate,arm_steps,mode' -> (ms, th, al, u, w, sd, mode)."""
    p = line.split(",")
    if len(p) != 9 or p[0] != "D":
        return None
    try:
        ms = int(p[1])
        th, al, u, w, _thd, steps = (float(x) for x in p[2:8])
        mode = int(p[8])
    except ValueError:
        return None
    return ms, th, al, u, w, steps - al, mode


class WorkerBase(threading.Thread):
    def __init__(self, log_path):
        super().__init__(daemon=True)
        self.log = open(log_path, "w", buffering=1, encoding="utf-8")
        self.log.write("pc_time_s,line\n")
        self.t0 = time.perf_counter()
        self.data = queue.Queue()     # (t, th, al, u, w, step_diff, mode)
        self.text = queue.Queue()
        self.running = True
        self.bytes_in = 0
        self.lock = threading.Lock()
        self.uses_text_stream = False

    def now(self):
        return time.perf_counter() - self.t0

    def note(self, s):
        self.text.put(s)
        self.log.write(f"{self.now():.4f},{s}\n")

    def text_line(self, line):
        self.log.write(f"{self.now():.4f},{line}\n")
        if line.startswith("#") or line.startswith(">>") or line.startswith("[") or not line[:1].isdigit():
            self.text.put(line)       # RECORD rows (digits first) go to the log only

    def close(self):
        self.running = False
        self.join(timeout=0.6)
        self.log.close()


class SerialWorker(WorkerBase):
    """USB: text console + the 'r' text stream."""

    def __init__(self, port, log_path):
        super().__init__(log_path)
        import serial
        self._serial = serial
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self.uses_text_stream = True
        self.last_t = None
        self.label = port

    def send(self, cmd):
        with self.lock:
            self.ser.write((cmd.strip() + "\n").encode())
        self.log.write(f"{self.now():.4f},>>> {cmd.strip()}\n")

    def run(self):
        buf = b""
        while self.running:
            try:
                chunk = self.ser.read(4096)
            except (self._serial.SerialException, OSError, TypeError) as e:
                if self.running:
                    self.note(f"# !! serial error: {e}  (USB unplugged? restart the plotter)")
                break
            if not chunk:
                continue
            self.bytes_in += len(chunk)
            try:
                *lines, buf = (buf + chunk).split(b"\n")
                now = self.now()
                decoded = [r.decode(errors="replace").strip() for r in lines]
                nd = sum(1 for l in decoded if parse_text_stream(l))
                start = self.last_t if (self.last_t is not None and now - self.last_t < 0.2) else now - nd / STREAM_HZ
                k = 0
                for line in decoded:
                    if not line:
                        continue
                    s = parse_text_stream(line)
                    if s:
                        k += 1
                        t = start + (now - start) * k / nd
                        self.log.write(f"{t:.4f},{line}\n")
                        self.data.put((t,) + s)
                        self.last_t = t
                    else:
                        self.text_line(line)
            except Exception:
                tb = traceback.format_exc()
                print(tb, file=sys.stderr)
                self.note("# !! plotter error: " + tb.strip().splitlines()[-1])
                buf = b""

    def close(self):
        super().close()
        try:
            self.ser.close()
        except Exception:
            pass


class WifiWorker(WorkerBase):
    """WiFi: TCP console (port 23) + UDP data (port 4210)."""

    def __init__(self, host, log_path):
        super().__init__(log_path)
        self.host = host
        self.label = host
        self.ip = socket.gethostbyname(host)
        self.tcp = None
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind(("", 0))
        self.udp.settimeout(0.05)
        self.data_log = open(log_path.replace(".csv", "_data.csv"), "w", buffering=1, encoding="utf-8")
        self.data_log.write("board_ms,theta_deg,alpha_deg,u_rad_s2,w_rad_s,theta_rate_dps,arm_steps_deg,mode\n")
        self.ms0 = None
        self.t_off = None

    def send(self, cmd):
        with self.lock:
            if self.tcp is None:
                raise OSError("console not connected")
            self.tcp.sendall((cmd.strip() + "\n").encode())
        self.log.write(f"{self.now():.4f},>>> {cmd.strip()}\n")

    def _connect(self):
        s = socket.create_connection((self.ip, CONSOLE_PORT), timeout=3)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(0.05)
        with self.lock:
            self.tcp = s
        self.note(f"# connected to the board console {self.ip}:{CONSOLE_PORT}")

    def _udp_loop(self):
        last_sub = 0
        while self.running:
            if time.time() - last_sub > 2.0:
                try:
                    self.udp.sendto(b"sub", (self.ip, DATA_PORT))
                except OSError:
                    pass
                last_sub = time.time()
            try:
                pkt, _ = self.udp.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                time.sleep(0.1)
                continue
            self.bytes_in += len(pkt)
            for line in pkt.decode(errors="replace").splitlines():
                s = parse_udp_line(line)
                if not s:
                    continue
                ms = s[0]
                if self.ms0 is None or ms < self.ms0 - 1000 or (ms - self.ms0) / 1000.0 + self.t_off < self.now() - 5:
                    self.ms0, self.t_off = ms, self.now()       # first sample / board rebooted / long gap
                t = self.t_off + (ms - self.ms0) / 1000.0
                self.data.put((t,) + s[1:])
                self.data_log.write(line[2:] + "\n")
        try:
            self.udp.sendto(b"unsub", (self.ip, DATA_PORT))
        except OSError:
            pass

    def run(self):
        threading.Thread(target=self._udp_loop, daemon=True).start()
        buf = b""
        while self.running:
            if self.tcp is None:
                try:
                    self._connect()
                except OSError as e:
                    self.note(f"# !! cannot reach {self.host}:{CONSOLE_PORT} ({e}) - retrying ...")
                    for _ in range(20):
                        if not self.running:
                            return
                        time.sleep(0.1)
                    continue
            try:
                chunk = self.tcp.recv(4096)
                if not chunk:
                    raise OSError("closed by the board")
            except socket.timeout:
                continue
            except OSError as e:
                if self.running:
                    self.note(f"# !! console connection lost ({e}) - reconnecting ...")
                with self.lock:
                    try:
                        self.tcp.close()
                    except Exception:
                        pass
                    self.tcp = None
                continue
            self.bytes_in += len(chunk)
            *lines, buf = (buf + chunk).split(b"\n")
            for raw in lines:
                line = raw.decode(errors="replace").strip()
                if line:
                    self.text_line(line)

    def close(self):
        super().close()
        try:
            if self.tcp:
                self.tcp.close()
            self.udp.close()
        except Exception:
            pass
        self.data_log.close()


class RigView(pg.GraphicsLayoutWidget):
    """Arm from above (left) and pendulum from the side (right), live."""

    def __init__(self, light):
        super().__init__()
        fg = (40, 40, 40) if light else (200, 200, 200)
        dim = (170, 170, 170) if light else (90, 90, 90)
        self.top = self.addPlot(title="Arm (from above)")
        self.side = self.addPlot(title="Pendulum (from the side)")
        for p in (self.top, self.side):
            p.setAspectLocked(True)
            p.hideAxis("left"); p.hideAxis("bottom")
            p.setMouseEnabled(x=False, y=False)
            p.hideButtons()
            p.setRange(xRange=(-1.25, 1.25), yRange=(-1.25, 1.25), padding=0)
        # arm: circle of travel, centre mark, cable-limit marks at +/-150
        t = np.linspace(0, 2 * np.pi, 200)
        self.top.plot(np.cos(t), np.sin(t), pen=pg.mkPen(dim, width=1, style=QtCore.Qt.DashLine))
        for lim in (150, -150):
            a = np.radians(90 + lim)
            self.top.plot([0.85 * np.cos(a), 1.12 * np.cos(a)], [0.85 * np.sin(a), 1.12 * np.sin(a)],
                          pen=pg.mkPen((220, 80, 80), width=2))
        self.top.plot([0, 0], [1.05, 1.18], pen=pg.mkPen(fg, width=2))          # 0 deg mark
        self.arm = self.top.plot([0, 0], [0, 1], pen=pg.mkPen(C_ARM, width=7), antialias=True)
        self.armTip = self.top.plot([0], [1], pen=None, symbol="o", symbolSize=14, symbolBrush=C_PEND)
        self.top.plot([0], [0], pen=None, symbol="o", symbolSize=16, symbolBrush=fg)
        self.armTxt = pg.TextItem("", color=C_ARM, anchor=(0.5, 0))
        self.armTxt.setPos(0, -1.05); self.top.addItem(self.armTxt)
        # pendulum: upright line, swing circle, rod
        self.side.plot(np.cos(t) * 1.0, np.sin(t) * 1.0, pen=pg.mkPen(dim, width=1, style=QtCore.Qt.DashLine))
        self.side.plot([0, 0], [-1.15, 1.15], pen=pg.mkPen(dim, width=1, style=QtCore.Qt.DotLine))
        self.side.plot([-0.5, 0.5], [0, 0], pen=pg.mkPen(fg, width=6))         # the arm end, edge-on
        self.rod = self.side.plot([0, 0], [0, 1], pen=pg.mkPen(C_PEND, width=6), antialias=True)
        self.bob = self.side.plot([0], [1], pen=None, symbol="o", symbolSize=18, symbolBrush=C_PEND)
        self.side.plot([0], [0], pen=None, symbol="o", symbolSize=12, symbolBrush=fg)
        self.pendTxt = pg.TextItem("", color=C_PEND, anchor=(0.5, 0))
        self.pendTxt.setPos(0, -1.05); self.side.addItem(self.pendTxt)

    def show_state(self, theta_deg, alpha_deg):
        a = np.radians(90 + alpha_deg)                 # 0 deg arm points "up" on screen
        self.arm.setData([0, np.cos(a)], [0, np.sin(a)])
        self.armTip.setData([np.cos(a)], [np.sin(a)])
        self.armTxt.setText(f"{alpha_deg:+.1f}°")
        th = np.radians(theta_deg)                     # 0 = upright, +/-180 = hanging
        x, y = np.sin(th), np.cos(th)
        self.rod.setData([0, x], [0, y])
        self.bob.setData([x], [y])
        self.pendTxt.setText(f"{theta_deg:+.1f}°  (0 = upright)")

    def set_trim_note(self, trim):
        self.side.setTitle(f"Pendulum (side) - trim {trim:+.1f}° removed at top")


class WifiDialog(QtWidgets.QDialog):
    def __init__(self, parent):
        super().__init__(parent)
        self.setWindowTitle("Board WiFi")
        lay = QtWidgets.QFormLayout(self)
        self.ssid = QtWidgets.QLineEdit()
        self.pw = QtWidgets.QLineEdit()
        self.pw.setEchoMode(QtWidgets.QLineEdit.Password)
        show = QtWidgets.QCheckBox("show password")
        show.toggled.connect(lambda on: self.pw.setEchoMode(QtWidgets.QLineEdit.Normal if on else QtWidgets.QLineEdit.Password))
        lay.addRow("Network (SSID)", self.ssid)
        lay.addRow("Password", self.pw)
        lay.addRow("", show)
        note = QtWidgets.QLabel("The board saves it and joins that network (the stock SMC firmware uses the same setting).\n"
                                "If you are connected over WiFi, the connection drops while it switches - reconnect\n"
                                "to the new address it prints on USB (or smc-furuta.local).")
        note.setWordWrap(True)
        lay.addRow(note)
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
        bb.button(QtWidgets.QDialogButtonBox.Ok).setText("Send to board")
        bb.accepted.connect(self.accept); bb.rejected.connect(self.reject)
        lay.addRow(bb)


class DriverDialog(QtWidgets.QDialog):
    def __init__(self, parent):
        super().__init__(parent)
        self.setWindowTitle("Motor driver")
        lay = QtWidgets.QFormLayout(self)
        self.drv = QtWidgets.QComboBox()
        self.drv.addItems(["TMC2209", "TMC5160", "A4988"])
        lay.addRow("Driver module on the SMC", self.drv)
        note = QtWidgets.QLabel("The board saves it (the stock SMC firmware uses the same setting) and reboots to load it.\n"
                                "The current driver is shown in the messages.\n"
                                "A4988: set the motor current with the potentiometer on the driver; current_ma is ignored.\n"
                                "The tuned defaults were made with a TMC2209 - other drivers may need retuning.")
        note.setWordWrap(True)
        lay.addRow(note)
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
        bb.button(QtWidgets.QDialogButtonBox.Ok).setText("Set driver and reboot")
        bb.accepted.connect(self.accept); bb.rejected.connect(self.reject)
        lay.addRow(bb)


class Plotter(QtWidgets.QMainWindow):
    def __init__(self, window_s, upright_deg, light, logdir, host=None, port=None):
        super().__init__()
        self.w = None
        self.window_s = window_s
        self.upright = upright_deg
        self.light = light
        self.logdir = logdir
        self.frozen = False
        self.stream_seen = -10.0
        self.history, self.hist_i = [], 0
        n = int(window_s * STREAM_HZ * 1.6)
        self.t, self.th, self.al, self.u = (collections.deque(maxlen=n) for _ in range(4))
        self.mode = 0
        self.warned = False
        self.trim = 0.0              # board's learned upright offset (deg), removed from the display
        self.trim_asks = 0           # replies to our own silent 'o' queries are kept out of the messages
        self.trim_t = -100.0

        self.setWindowTitle("Furuta pendulum - SMC standalone")
        central = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(central)
        lay.setContentsMargins(8, 8, 8, 8)

        # ---- connection bar ----
        bar = QtWidgets.QHBoxLayout()
        self.via = QtWidgets.QComboBox(); self.via.addItems(["WiFi", "USB"])
        self.addr = QtWidgets.QComboBox(); self.addr.setEditable(True); self.addr.setMinimumWidth(230)
        self.via.currentTextChanged.connect(self.fill_addresses)
        self.connBtn = QtWidgets.QPushButton("Connect"); self.connBtn.setFixedWidth(110)
        self.connBtn.clicked.connect(self.toggle_connection)
        self.wifiBtn = QtWidgets.QPushButton("Board WiFi..."); self.wifiBtn.clicked.connect(self.wifi_dialog)
        self.drvBtn = QtWidgets.QPushButton("Driver..."); self.drvBtn.clicked.connect(self.driver_dialog)
        self.mirror = QtWidgets.QCheckBox("Mirror pendulum"); self.mirror.setChecked(True)
        self.mirror.setToolTip("Flip the pendulum angle's sign in the display (graph, drawing, header). Display only: the board is not changed.")
        self.status = QtWidgets.QLabel("not connected")
        for wdg in (QtWidgets.QLabel("Connect via"), self.via, self.addr, self.connBtn, self.wifiBtn, self.drvBtn, self.mirror):
            bar.addWidget(wdg)
        bar.addWidget(self.status, stretch=1)
        lay.addLayout(bar)

        self.header = QtWidgets.QLabel()
        f = self.header.font(); f.setPointSize(16); f.setBold(True); self.header.setFont(f)
        lay.addWidget(self.header)

        # ---- plots (left) + rig drawing (right) ----
        pg.setConfigOptions(antialias=False, background="w" if light else "k", foreground="k" if light else "w")
        mid = QtWidgets.QHBoxLayout()
        self.gl = pg.GraphicsLayoutWidget()
        mid.addWidget(self.gl, stretch=3)
        rightCol = QtWidgets.QVBoxLayout()
        self.rig = RigView(light)
        self.rig.setMinimumWidth(380)
        rightCol.addWidget(self.rig, stretch=1)
        mid.addLayout(rightCol, stretch=2)
        lay.addLayout(mid, stretch=1)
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
        # thin, non-antialiased curves: thick antialiased lines over noisy balance data
        # took >100 ms per frame and froze the window
        self.c_th = self.p_th.plot(pen=pg.mkPen(C_PEND, width=2))
        self.c_al = self.p_al.plot(pen=pg.mkPen(C_ARM, width=2))
        self.c_u = self.p_u.plot(pen=pg.mkPen(C_CMD, width=1))
        for cv in (self.c_th, self.c_al, self.c_u):
            cv.setClipToView(True)

        self.msgs = QtWidgets.QPlainTextEdit()
        self.msgs.setReadOnly(True)
        self.msgs.setMaximumBlockCount(500)
        self.msgs.setFixedHeight(150)
        mono = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont)
        mono.setPointSize(10)
        self.msgs.setFont(mono)
        lay.addWidget(self.msgs)

        row = QtWidgets.QHBoxLayout()
        self.cmd = QtWidgets.QLineEdit()
        self.cmd.setPlaceholderText("command:  b  u  x  pos 0  a 90  set k2 -320  params  save  p  help   (Enter to send)")
        cf = self.cmd.font(); cf.setPointSize(13); self.cmd.setFont(cf)
        self.cmd.returnPressed.connect(self.send_cmd)
        self.cmd.installEventFilter(self)
        row.addWidget(self.cmd, stretch=1)
        for label in ("b", "u", "x", "pos 0"):
            btn = QtWidgets.QPushButton(label)
            btn.setFixedWidth(64)
            btn.clicked.connect(lambda _=False, c=label: self.send(c))
            row.addWidget(btn)
        lay.addLayout(row)
        self.setCentralWidget(central)
        self.resize(1500, 920)

        QtWidgets.QShortcut(QtGui.QKeySequence("F11"), self, self.toggle_full)
        self.gl.keyPressEvent = self.plot_key
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)

        # start-up connection from the command line, else let the user pick
        if port:
            self.via.setCurrentText("USB"); self.fill_addresses(); self.addr.setCurrentText(port); self.connect_board()
        else:
            self.fill_addresses()
            if host:
                self.addr.setCurrentText(host); self.connect_board()
        self.update_buttons()

    # ---- connection ---------------------------------------------------------------------
    def fill_addresses(self, *_):
        cur = self.addr.currentText()
        self.addr.clear()
        if self.via.currentText() == "USB":
            try:
                import serial.tools.list_ports
                for p in serial.tools.list_ports.comports():
                    self.addr.addItem(p.device)
            except ImportError:
                self.msgs.appendPlainText("# pyserial not installed: pip install pyserial")
        else:
            self.addr.addItems(["smc-furuta.local", "192.168.4.1"])
            if cur and cur not in ("smc-furuta.local", "192.168.4.1") and not cur.upper().startswith("COM"):
                self.addr.insertItem(0, cur)
            self.addr.setCurrentIndex(0)

    def update_buttons(self):
        on = self.w is not None
        self.connBtn.setText("Disconnect" if on else "Connect")
        self.via.setEnabled(not on); self.addr.setEnabled(not on)
        self.wifiBtn.setEnabled(on)
        self.drvBtn.setEnabled(on)
        self.status.setText(f"connected: {self.w.label}" if on else "not connected")

    def toggle_connection(self):
        if self.w is None:
            self.connect_board()
        else:
            self.disconnect_board()

    def connect_board(self):
        target = self.addr.currentText().strip()
        if not target:
            return
        os.makedirs(self.logdir, exist_ok=True)
        log_path = os.path.join(self.logdir, time.strftime("furuta_%Y%m%d_%H%M%S.csv"))
        try:
            if self.via.currentText() == "USB":
                w = SerialWorker(target, log_path)
            else:
                w = WifiWorker(target, log_path)
        except Exception as e:                       # name not found, port busy ...
            self.msgs.appendPlainText(f"# !! cannot connect to {target}: {e}")
            return
        w.start()
        self.w = w
        self.stream_seen = -10.0
        self.warned = False
        for dq in (self.t, self.th, self.al, self.u):
            dq.clear()
        self.msgs.appendPlainText(f"# connected via {self.via.currentText()} to {target} - logging to {log_path}")
        if w.uses_text_stream:
            QtCore.QTimer.singleShot(2500, self.ensure_stream)
        QtCore.QTimer.singleShot(1500, self.ask_trim)
        self.update_buttons()

    def disconnect_board(self, stop_motor=True):
        if self.w is None:
            return
        try:
            if stop_motor:
                self.w.send("x")                      # never leave the motor running unattended
            if self.w.uses_text_stream:
                self.w.send("r")                      # leave the text stream off
        except Exception:
            pass
        self.w.close()
        self.msgs.appendPlainText(f"# disconnected from {self.w.label} (motor stopped)")
        self.w = None
        self.update_buttons()

    def wifi_dialog(self):
        if self.w is None:
            return
        dlg = WifiDialog(self)
        if dlg.exec_() != QtWidgets.QDialog.Accepted:
            return
        ssid, pw = dlg.ssid.text().strip(), dlg.pw.text()
        if not ssid:
            return
        if '"' in ssid:
            self.msgs.appendPlainText("# !! SSID with a quote character is not supported")
            return
        self.w.send(f'wifi "{ssid}" {pw}')
        self.msgs.appendPlainText(f'>>> wifi "{ssid}" ********')

    def driver_dialog(self):
        if self.w is None:
            return
        self.send("driver")                           # the board answers with the driver in use
        dlg = DriverDialog(self)
        if dlg.exec_() != QtWidgets.QDialog.Accepted:
            return
        name = dlg.drv.currentText().lower()
        self.send(f"driver {name}")
        if self.w.uses_text_stream:
            self.msgs.appendPlainText("# the board reboots: over USB, press Disconnect and Connect again after a few seconds")
        else:
            self.msgs.appendPlainText("# the board reboots: the WiFi console reconnects by itself in a few seconds")

    # ---- upright trim ---------------------------------------------------------------------
    TRIM_RE = re.compile(r"(?:upright trim(?: learned:)?|trim=)\s*([+-]?\d+(?:\.\d+)?)\s*deg")

    def ask_trim(self):
        """'o' with no value only prints the board's upright trim: safe any time, also while balancing"""
        if self.w is None:
            return
        try:
            self.w.send("o")
            self.trim_asks += 1
            self.trim_t = self.w.now()
        except Exception:
            pass

    def take_trim(self, line):
        """returns True when the line was a reply to our own silent query (then it is not shown)"""
        m = self.TRIM_RE.search(line)
        if not m:
            return False
        new = float(m.group(1))
        if abs(new - self.trim) > 0.05:
            self.trim = new
            self.rig.set_trim_note(new)
        if line.startswith("# upright trim") and self.trim_asks > 0:
            self.trim_asks -= 1
            return True
        return False

    def disp(self, th):
        """pendulum angle with the learned upright trim removed near the top only: full correction
        at upright, fading to none at horizontal, so hanging still reads +/-180 as calibrated"""
        d = th - self.trim * np.clip(np.cos(np.radians(th)), 0.0, 1.0)
        return -d if self.mirror.isChecked() else d

    # ---- commands -----------------------------------------------------------------------
    def ensure_stream(self):
        if self.w is not None and self.w.uses_text_stream and self.w.now() - self.stream_seen > 0.5:
            self.send("r", echo=False)

    def send(self, c, echo=True):
        if self.w is None:
            self.msgs.appendPlainText("# not connected")
            return
        try:
            self.w.send(c)
        except Exception as e:
            self.msgs.appendPlainText(f"# !! could not send: {e}")
            return
        if echo:
            self.msgs.appendPlainText(f">>> {c}")

    def send_cmd(self):
        c = self.cmd.text().strip()
        if not c:
            return
        if c == "r":
            self.msgs.appendPlainText("# the plotter handles the data stream by itself ('r' not sent)")
        elif c.lower().startswith("wifi ") and len(c.split()) > 2:
            self.send(c, echo=False)
            self.msgs.appendPlainText(">>> wifi ... ********")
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

    # ---- refresh ------------------------------------------------------------------------
    def tick(self):
        if self.w is None:
            self.header.setStyleSheet("")
            self.header.setText("not connected - pick WiFi (board address) or USB (port) above and press Connect")
            return
        shown = []
        for _ in range(200):
            try:
                line = self.w.text.get_nowait()
            except queue.Empty:
                break
            if self.take_trim(line):
                continue
            shown.append(line)
            if self.w.uses_text_stream:
                if "text stream OFF" in line:
                    self.send("r", echo=False)
                if "SMC Furuta standalone firmware" in line:
                    QtCore.QTimer.singleShot(2000, self.ensure_stream)
        if shown:
            self.msgs.appendPlainText("\n".join(shown))      # one append per frame, not one per line
        got = False
        while True:
            try:
                t, th, al, u, _w, _sd, mode = self.w.data.get_nowait()
            except queue.Empty:
                break
            got = True
            self.t.append(t); self.th.append(th); self.al.append(al); self.u.append(u)
            self.mode = mode
            self.stream_seen = t
        if not self.w.is_alive():
            self.header.setText("READER STOPPED - see the messages; Disconnect and Connect again")
            self.header.setStyleSheet("color: red")
            return
        if not self.t:
            self.header.setText("waiting for data ...  (" + ("Python allowed through the firewall? same network?"
                                if not self.w.uses_text_stream else "Serial Monitor closed? right COM port?") + ")")
            return
        name = MODES[self.mode] if 0 <= self.mode < len(MODES) else str(self.mode)
        if name == "BALANCE" and self.w.now() - self.trim_t > 5.0:
            self.ask_trim()
        silent = self.w.now() - self.t[-1]
        if silent > 1.0:
            self.header.setText(f"NO DATA from the board for {silent:.0f} s   (bytes received: {self.w.bytes_in})")
            self.header.setStyleSheet("color: red")
            if not self.warned:
                self.warned = True
                self.msgs.appendPlainText(f"# !! data stopped (last mode {name}) - log: {self.w.log.name}")
            return
        self.warned = False
        self.header.setStyleSheet("")
        thd = float(self.disp(self.th[-1]))
        self.header.setText(f"{name}     pendulum {thd:+7.1f}°     arm {self.al[-1]:+7.1f}°")
        if self.frozen or not got:
            return
        self.rig.show_state(thd, self.al[-1])
        tn = self.t[-1]
        t = np.fromiter(self.t, float, len(self.t)) - tn
        k = int(np.searchsorted(t, -self.window_s - 0.2))       # only what is on screen
        t = t[k:]
        th = self.disp(np.fromiter(self.th, float, len(self.th))[k:])
        al = np.fromiter(self.al, float, len(self.al))[k:]
        u = np.fromiter(self.u, float, len(self.u))[k:]
        self.c_th.setData(t, th)
        self.c_al.setData(t, al)
        self.c_u.setData(t, u)
        self.p_th.setXRange(-self.window_s, 0, padding=0)
        if name in ("BALANCE", "ARMED") and abs(thd) < self.upright:
            self.p_th.setYRange(-self.upright, self.upright, padding=0)
        else:
            self.p_th.setYRange(-180, 180, padding=0)
        lo, hi = min(float(al.min()), -10.0), max(float(al.max()), 10.0)
        self.p_al.setYRange(lo - 5, hi + 5, padding=0)
        self.p_u.setYRange(-80, 80, padding=0)

    def closeEvent(self, ev):
        self.disconnect_board()
        super().closeEvent(ev)


def main():
    ap = argparse.ArgumentParser(description="Furuta pendulum (SMC standalone) live plotter")
    ap.add_argument("--host", help="connect over WiFi at start: smc-furuta.local or the board's IP address")
    ap.add_argument("--port", help="connect over USB at start: e.g. COM5 or /dev/ttyACM0")
    ap.add_argument("--window", type=float, default=6.0, help="seconds shown (default 6)")
    ap.add_argument("--upright", type=float, default=15.0, help="pendulum zoom while balancing, +/- deg")
    ap.add_argument("--light", action="store_true", help="white background")
    ap.add_argument("--logdir", default="logs")
    a = ap.parse_args()
    app = QtWidgets.QApplication(sys.argv)
    win = Plotter(a.window, a.upright, a.light, a.logdir, host=a.host, port=a.port)
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
