"""
Patch the SparkFun BNO08x library (in .pio/libdeps) before it is compiled.

Two changes, both needed now that lib/imu/imu.cpp calls the library's begin()
again while the board is running (IMU recovery), not only once at boot:

1. sh2.c: sh2_getProdIds() waits for the sensor's answer with no timeout
   (every sh2_Op_t leaves timeout_us at 0, which opProcess() reads as "wait
   forever"). begin() calls it. A sensor that accepts the request and never
   answers would hang Core 0, the motor control core, for good. Give that one
   operation a 500 ms timeout; begin() then returns false and imu.cpp retries.

2. SparkFun_BNO08x_Arduino_Library.cpp: begin() prints "I2C address found" on
   Serial, which on this board is the micro-ROS transport.

The build stops if the library text no longer matches (lib_deps does not pin a
version), so an update cannot drop the patch unnoticed.
"""

import os

Import("env")

LIB_SRC = os.path.join(
    env.subst("$PROJECT_LIBDEPS_DIR"),
    env.subst("$PIOENV"),
    "SparkFun BNO08x Cortex Based IMU",
    "src",
)

# (file, original text, replacement). The replacement contains the marker
# "alfie:" so an already patched file is recognised.
PATCHES = [
    (
        "sh2.c",
        "const sh2_Op_t getProdIdOp = {\n"
        "    .start = getProdIdStart,\n"
        "    .rx = getProdIdRx,\n"
        "};",
        "const sh2_Op_t getProdIdOp = {\n"
        "    .start = getProdIdStart,\n"
        "    .rx = getProdIdRx,\n"
        "    .timeout_us = 500000,  // alfie: fix_bno08x.py, was unbounded\n"
        "};",
    ),
    (
        "SparkFun_BNO08x_Arduino_Library.cpp",
        '\tSerial.println(F("I2C address found"));',
        "\t// alfie: fix_bno08x.py removed a Serial print (micro-ROS transport)",
    ),
]


def patch_bno08x():
    for name, old, new in PATCHES:
        path = os.path.join(LIB_SRC, name)
        if not os.path.exists(path):
            # First run of a fresh checkout: PlatformIO installs lib_deps
            # before it loads this script, so a missing file is an error.
            print(f"fix_bno08x: {path} not found")
            env.Exit(1)
        with open(path, newline="") as f:
            text = f.read()
        eol = "\r\n" if "\r\n" in text else "\n"
        old_e, new_e = old.replace("\n", eol), new.replace("\n", eol)
        if new_e in text:
            continue
        if old_e not in text:
            print(f"fix_bno08x: expected text not found in {name}; "
                  "the library changed, update fix_bno08x.py")
            env.Exit(1)
        with open(path, "w", newline="") as f:
            f.write(text.replace(old_e, new_e))
        print(f"fix_bno08x: patched {name}")


patch_bno08x()
