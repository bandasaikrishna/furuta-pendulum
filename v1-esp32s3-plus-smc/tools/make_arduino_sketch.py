"""Refresh the Arduino IDE sketches in arduino/ from firmware/src (the PlatformIO
sources are the master copy). Run after changing anything in firmware/src:

    python tools/make_arduino_sketch.py

arduino/as5600_can_test is a standalone sketch and is not touched.
"""
import os, shutil
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
SRC = os.path.join(ROOT, "firmware", "src")
COMMON = ("common.h", "common.cpp", "smc_protocol.h")

SKETCHES = {
    # folder: (main source in firmware/src, name in the sketch, also copy config.h?, extra files)
    "furuta":   ("main_furuta.cpp",   "furuta_main.cpp", True, ()),
    "can_arm_test": ("main_can_arm_test.cpp", "can_arm_test_main.cpp", True, ()),
}
INO = """// {name}: Arduino IDE wrapper. The code is in {main} (copied from firmware/src).
// Board: ESP32S3 Dev Module, USB CDC On Boot: Enabled. Serial Monitor at 921600 baud.
// Pins, CAN node id, gains: config.h in this folder.{extra}
"""
for folder, (main, dst_main, cfg, extra) in SKETCHES.items():
    d = os.path.join(ROOT, "arduino", folder)
    os.makedirs(d, exist_ok=True)
    for f in COMMON + extra + (("config.h",) if cfg else ()):
        shutil.copy(os.path.join(SRC, f), os.path.join(d, f))
    shutil.copy(os.path.join(SRC, main), os.path.join(d, dst_main))
    ino = os.path.join(d, folder + ".ino")
    open(ino, "w").write(INO.format(name=folder, main=dst_main, extra=""))
    print("arduino/%s refreshed" % folder)
