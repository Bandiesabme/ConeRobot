#!/usr/bin/env python3
"""
I2C1 Bus Lockup Recovery Tool for Raspberry Pi 5 (NXP UM10204 §3.1.16)
----------------------------------------------------------------------
Default ConeRobot Pi 5 I2C1 pinout (`dtoverlay=i2c1-pi5,pins_10_11,baudrate=100000`):
  - SDA1: GPIO 10 (Physical Pin 19)
  - SCL1: GPIO 11 (Physical Pin 23)
  - RP1 Alternate Function: a3

IMPORTANT (Raspberry Pi 5 RP1):
  Never use `lgpio` or `gpiod` on active hardware I2C pins — claiming them as
  plain GPIOs disconnects the RP1 hardware I2C1 pinmux (`a3`) until reboot.
  This tool uses `pinctrl` exclusively, pulses SCL open-drain (`op dl` / `ip pu`),
  generates an I2C STOP condition, and ALWAYS restores `a3 pu` on both pins.

Usage:
  python3 tools/clear_i2c_bus.py
  python3 tools/clear_i2c_bus.py --sda 10 --scl 11
  python3 tools/clear_i2c_bus.py --sda 10 --scl 11 --reset-pin 17
"""

import argparse
import os
import shutil
import subprocess
import sys

# Reuse the ROS 2 package's i2c_bus_guard helper directly
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PKG_DIR = os.path.join(REPO_ROOT, "src", "cone_robot_control", "cone_robot_control")
if PKG_DIR not in sys.path:
    sys.path.insert(0, PKG_DIR)

from i2c_bus_guard import (  # noqa: E402
    DEFAULT_I2C1_ALT_FUNC,
    DEFAULT_I2C1_SCL_GPIO,
    DEFAULT_I2C1_SDA_GPIO,
    clear_i2c1_bus_pinctrl,
    i2c_bus_lock,
    pulse_reset_pin,
    read_i2c1_sda_level,
)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Safe open-drain I2C1 bus clear for Raspberry Pi 5 (restores RP1 a3 pinmux)."
    )
    parser.add_argument("--sda", type=int, default=DEFAULT_I2C1_SDA_GPIO, help="SDA BCM GPIO (default: 10 / Pin 19)")
    parser.add_argument("--scl", type=int, default=DEFAULT_I2C1_SCL_GPIO, help="SCL BCM GPIO (default: 11 / Pin 23)")
    parser.add_argument("--alt", type=str, default=DEFAULT_I2C1_ALT_FUNC, help="RP1 I2C alt function (default: a3)")
    parser.add_argument("--reset-pin", type=int, default=-1, help="Optional BNO08x active-low RST BCM GPIO (-1 = none)")
    parser.add_argument("--force", action="store_true", help="Send 16 open-drain clocks even if SDA already reads HIGH")
    args = parser.parse_args()

    print("=" * 64)
    print(f"  🛠️ CONE ROBOT — Pi 5 I2C1 BUS RECOVERY (GPIO {args.sda} SDA / GPIO {args.scl} SCL)")
    print("=" * 64)

    pinctrl_bin = shutil.which("pinctrl")
    if not pinctrl_bin:
        print("❌ `pinctrl` is not installed.")
        print("   Do NOT use lgpio/gpiod on Pi 5 hardware I2C pins (it breaks I2C1 pinmux until reboot).")
        print("   Install pinctrl or power-cycle the robot (unplug LiPo for 10s).")
        return 1

    status = subprocess.run([pinctrl_bin, "get", f"{args.sda},{args.scl}"], capture_output=True, text=True)
    print("Initial pinmux:")
    for line in (status.stdout or "").strip().splitlines():
        print(f"  {line}")

    with i2c_bus_lock(1):
        if args.reset_pin >= 0:
            ok_rst = pulse_reset_pin(args.reset_pin)
            print(f"  RST GPIO {args.reset_pin} pulse: {'OK' if ok_rst else 'FAILED'}")

        sda_level = read_i2c1_sda_level(sda_gpio=args.sda)
        if sda_level == 1 and not args.force:
            # Make sure both pins are in hardware I2C1 alt function (`a3 pu`)
            subprocess.run([pinctrl_bin, "set", str(args.sda), args.alt, "pu"], check=False)
            subprocess.run([pinctrl_bin, "set", str(args.scl), args.alt, "pu"], check=False)
            print(f"  ✓ SDA (GPIO {args.sda}) is already HIGH and hardware I2C1 ({args.alt} pu) is ensured.")
            print("  (Pass --force to pulse SCL clocks anyway.)")
            ok = True
        else:
            ok, detail = clear_i2c1_bus_pinctrl(
                sda_gpio=args.sda,
                scl_gpio=args.scl,
                alt_func=args.alt,
                max_clocks=16,
            )
            print(f"  Result: {detail}")

    after = subprocess.run([pinctrl_bin, "get", f"{args.sda},{args.scl}"], capture_output=True, text=True)
    print("Final pinmux:")
    for line in (after.stdout or "").strip().splitlines():
        print(f"  {line}")

    print("=" * 64)
    if ok:
        print("Run: i2cdetect -y 1  (expect 0x40 INA219 and 0x4A BNO08x)")
        return 0
    print("⚠️ SDA is still LOW. Power-cycle the robot (unplug LiPo for 10s) or check wiring.")
    return 1


if __name__ == "__main__":
    sys.exit(main())
