# ConeRobot — I2C Bus & BNO08x IMU Troubleshooting Report

**Last Updated:** 2026-12-22  
**Hardware:** Raspberry Pi 5 (1 GB RAM, Ubuntu 24.04 LTS, ROS 2 Jazzy), MikroE BNO08x Click IMU (`0x4A`), CJMCU-219 / INA219 Voltage Monitor (`0x40`), Waveshare LC29H(DA) GPS/RTK HAT (`0x50` I2C + UART0), Cytron MDD10 Rev 2.0 Motor Driver.

---

## 1. Executive Summary

This document records the full investigation, root causes, hardware/software fixes, and remaining diagnostic steps for ConeRobot's I2C sensor failures affecting the **BNO08x IMU (`0x4A`)** and **INA219 battery monitor (`0x40`)**.

| Phase | Symptom | Root Cause(s) Found | Status |
| :--- | :--- | :--- | :--- |
| **Phase 1: Full Bus Freeze** | Both BNO08x and INA219 froze mid-run (`SDA=0, SCL=1`, `i2c_designware: controller timed out`). | 1. Hidden collision with Waveshare LC29H GPS HAT (`0x50`) on Pins 3 & 5.<br>2. Overloaded parallel pull-ups (`~755 Ω`, `4.4 mA` > `3 mA` spec).<br>3. `400 kHz` I2C clock near MDD10 motor PWM.<br>4. Un-locked cross-process I2C reads.<br>5. `lgpio.gpio_read()` breaking Pi 5 RP1 hardware I2C1 pinmux. | **Resolved** |
| **Phase 2: Pinout Migration** | Moved hardware `/dev/i2c-1` from Pins 3 & 5 (`GPIO 2/3`) to Pins 19 & 23 (`GPIO 10/11`). | Missing `dtoverlay=i2c1-pi5,pins_10_11,baudrate=100000` and active `dtparam=spi=on` initially left `/dev/i2c-1` on `GPIO 2/3`. After fixing `config.txt`, `i2cdetect -y 1` cleanly detected `0x40` and `0x4A` (with `0x50` gone). | **Resolved** |
| **Phase 3: BNO08x Silent While INA219 Works** | INA219 (`11.80 V`) streams cleanly on `/dev/i2c-1`, but BNO08x published no IMU data (`No game quaternion report found` / `Sensor did not start streaming`). | 1. Cold power cut cleared the wedged Watchdog (`0x03`) BNO08x state (SH-2 internal error log returned `0xFF` = **zero hardware errors**).<br>2. Custom `ReliableBNO08X_I2C` subclass in `bno08x_node.py` & `test_bno08x_hardware.py` broke feature enablement by overriding a non-existent `_handle_sensor_report()` method (so `self._enabled_features` stayed empty even while Channel 3 streamed!) and omitting `_send_packet()`'s return value.<br>3. Stock `BNO08X_I2C` verified live on Pi 5: immediately returned `GET_FEATURE_RESPONSE (0xFC)` and streamed 40 live Accel + Game Rotation packets in 0.8 s. Switched both files to stock `BNO08X_I2C` + `self._readings` verification. | **Resolved** (push & restart `conerobot.service` to verify) |

---

## 2. How I2C Works on ConeRobot (Electrical & Protocol Background)

I2C uses two shared **open-drain** wires (`SDA` data, `SCL` clock) plus common `GND`:

```text
                3.3 V
               ┌──┴──┐
             [R]    [R]   (Pull-up resistors: target ~1.8 kΩ to 4.7 kΩ)
               │      │
  Pi 5 ────────┼──────┼────────── SDA (Pin 19 / GPIO 10) ──┬── BNO08x (0x4A)
  (Master)     │      │                                    │
               └──────┼────────── SCL (Pin 23 / GPIO 11) ──┴── INA219 (0x40)
```

- **Open-drain ("pull LOW or let go"):** Devices never drive a line HIGH; they only pull it LOW to `GND` or release it so the pull-up resistors bring it back to `3.3 V`.
- **Pull-up resistor limits:**
  - Too **low** resistance (too many parallel pull-ups) forces ICs to sink > `3 mA` to pull a line LOW, degrading logic-LOW levels and causing bit errors.
  - Too **high** resistance (or missing pull-ups) slows rising edges, causing timeouts/corruption at higher clock speeds (`400 kHz`).
- **Clock stretching:** The BNO08x runs an internal ARM Cortex-M0 (SH-2 firmware) and frequently holds `SCL` LOW mid-transaction while preparing SHTP packets. Pi 5's RP1 hardware `i2c1` controller supports clock stretching natively.
- **Stuck `SDA=0` lockup:** If EMI or an interrupted read cuts off `SCL` while a slave is outputting a `0` bit, the slave holds `SDA` LOW indefinitely waiting for the remaining clock pulses. Because the master cannot emit a `START` condition while `SDA=0`, every bus transaction times out until cleared by pulsing `SCL` up to 9–16 times + `STOP` (NXP UM10204 §3.1.16) or resetting/power-cycling the slave.

---

## 3. Phase 1 — Full Bus Lockup on Default Pins 3 & 5 (`GPIO 2/3`)

### Observed Symptoms
- Both IMU and INA219 worked temporarily after power-on, then froze repeatedly during operation.
- `sudo dmesg | grep -iE 'i2c|designware'` flooded with:
  ```text
  i2c_designware 1f00074000.i2c: controller timed out
  ```
- Line levels showed **`GPIO2(SDA)=0, GPIO3(SCL)=1`** (a slave holding `SDA` LOW).

### Root Causes Identified

1. **Hidden Hardware Collision with Waveshare LC29H(DA) GPS HAT (`0x50`):**
   - Although ConeRobot communicates with the Waveshare LC29H(DA) HAT via **UART0** (`GPIO 14/15`, `/dev/ttyAMA0`), Waveshare permanently wires the Quectel LC29H's secondary I2C slave (`0x50`/`0x54`) onto Pi **Pins 3 & 5 (`GPIO 2/3`)** through an onboard `NDC7002N` `2.8 V ↔ 3.3 V` MOSFET level-shifter with `4.7 kΩ` pull-ups and no disconnect jumper.
   - Confirmed directly on the robot when `i2cdetect -y 1` (while still on `GPIO 2/3`) detected **`50: 50`**.

2. **Overloaded Parallel Pull-Up Resistance (`~755 Ω`):**
   Four separate pull-up pairs were stacked in parallel on Pins 3 & 5:
   - Raspberry Pi 5 PCB: `1.8 kΩ`
   - Waveshare LC29H(DA) GPS HAT: `4.7 kΩ`
   - MikroE BNO08x Click: `2.2 kΩ`
   - CJMCU-219 (INA219): `10 kΩ`

   $$\frac{1}{R_{\text{old}}} = \frac{1}{1.8} + \frac{1}{4.7} + \frac{1}{2.2} + \frac{1}{10} \implies R_{\text{old}} \approx 755\ \Omega \implies I_{\text{sink}} \approx 4.4\text{ mA} > 3.0\text{ mA I2C spec}$$

   *(Waveshare's HAT alone on Pi Pins 3 & 5 is `1.8 kΩ || 4.7 kΩ = 1.3 kΩ` → `2.5 mA`, which passes Waveshare's standalone tests; adding two more breakouts pushed it past the spec limit.)*

3. **`400 kHz` I2C Clock Near Brushed Motor PWM:**
   - Running jumper wires at `400 kHz` next to the Cytron MDD10 motor cables left minimal rise-time and noise margin.

4. **Cross-Process I2C Interleaving:**
   - `bno08x_node` (50 Hz multi-transaction SHTP reads: header then payload) and `system_info_node` (1 Hz INA219 `Reg 0x02` reads) are separate ROS 2 processes sharing `/dev/i2c-1`. Without a cross-process lock, INA219 reads could interleave mid-SHTP transaction and desync the BNO08x.

5. **Raspberry Pi 5 RP1 `lgpio` / `gpiod` Pinmux Pitfall:**
   - On Raspberry Pi 5, calling `lgpio.gpio_read()` or `gpiod` on active hardware I2C pins implicitly claims them as plain GPIO inputs and **disconnects hardware `I2C1` (`a3`) until reboot** (causing `i2cdetect -y 1` to time out for minutes even when `SDA=1, SCL=1`).
   - Only `pinctrl get` (read-only) or `/proc/device-tree` inspection is safe on Pi 5 hardware I2C pins.
   - A colleague's commit (`8010f04`) briefly re-introduced `lgpio.gpio_read()` + `GPIO 23/24` software `i2c-gpio` defaults in `i2c_bus_guard.py` and added a `GPIO 2/3` `lgpio`/`gpiod` script in `tools/clear_i2c_bus.py`; both were fixed and aligned to `pinctrl` + `GPIO 10/11`.

---

## 4. Phase 2 — Hardware & Software Fixes Applied

### A. Remapped Hardware `I2C1` to Pins 19 & 23 (`GPIO 10/11`) at `100 kHz`

Why **Pins 19 & 23 (`GPIO 10 SDA1` / `GPIO 11 SCL1`)** were chosen over other free Pi 5 options:

| Option | Pins (GPIO) | Linux Bus | Type | Evaluation |
| :--- | :--- | :--- | :--- | :--- |
| **Pins 19 & 23 *(Selected)*** | `GPIO 10 / 11` | `/dev/i2c-1` | Hardware `i2c1-pi5` | Keeps `/dev/i2c-1` (no library changes for `busio.I2C` / `SMBus(1)`), isolated from GPS HAT, ideal `~1.8 kΩ` pull-ups, away from MDD10 motor block (Pins 29–34), leaves hardware `SPI1` (Pins 35, 36, 38, 40) free. |
| Pins 15 & 16 | `GPIO 22 / 23` | `/dev/i2c-3` | Hardware `i2c3-pi5` | Clean hardware alternative keeping `SPI0` free, but requires `adafruit-extended-bus` (`ExtendedI2C(3)`). |
| Pins 27 & 28 | `GPIO 0 / 1` | `/dev/i2c-0` | Hardware `i2c0-pi5` | Bootloader probes `0x50` (HAT EEPROM) unless `force_eeprom_read=0`, sits right next to MDD10 motor Pins 29–34, requires moving off bus `1`. |
| Pins 16 & 18 | `GPIO 23 / 24` | `/dev/i2c-3` (or `1`) | Software `i2c-gpio` | CPU bit-banging at 50 Hz IMU rate adds jitter/CPU overhead on 1 GB Pi 5. |

**Resulting electrical pull-up on Pins 19 & 23:**
- Pi 5 PCB `1.8 kΩ` and GPS HAT `4.7 kΩ` are removed from the bus.
- Remaining pull-ups: MikroE BNO08x Click (`2.2 kΩ`) `||` CJMCU-219 (`10 kΩ`) $\approx \mathbf{1.8\text{ k}\Omega}$ ($\approx 1.8\text{ mA}$ sink current — right inside the I2C spec).

**Required `/boot/firmware/config.txt` settings (under `[all]`):**
```text
dtparam=i2c_arm=on,i2c_arm_baudrate=100000
dtoverlay=i2c1-pi5,pins_10_11,baudrate=100000
# dtparam=spi=on       <-- MUST stay disabled (SPI0 conflicts with GPIO 10/11)
# dtoverlay=i2c-gpio   <-- MUST stay disabled
```

**Verification Result (2026-12-08):**
After disabling `dtparam=spi=on`, adding `dtoverlay=i2c1-pi5,pins_10_11,baudrate=100000`, and rebooting, `i2cdetect -y 1` returned cleanly with zero timeouts:
```text
40: 40 -- -- -- -- -- -- -- -- -- 4a -- -- -- -- --
50: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
```
(`0x40` INA219 detected, `0x4A` BNO08x detected, `0x50` GPS HAT completely isolated.)

### B. Software & Repository Updates Made
- **`src/cone_robot_control/cone_robot_control/i2c_bus_guard.py`**:
  - Cross-process `fcntl.flock` mutex (`/tmp/conerobot_i2c1.lock`) used by both `bno08x_node` and `system_info_node`.
  - Safe read-only `pinctrl get` SDA check (zero `lgpio` calls on SDA/SCL) and open-drain 16-clock + STOP clear on `GPIO 10/11` that always restores RP1 `a3 pu` in `finally:`.
  - Optional hardware `RST` GPIO pulsing (`pulse_reset_pin`).
- **`tools/clear_i2c_bus.py`**: Rewritten to wrap `i2c_bus_guard.py` using `pinctrl` on `GPIO 10/11` (removing the unsafe `lgpio`/`gpiod` `GPIO 2/3` logic).
- **`src/cone_robot_control/cone_robot_control/bno08x_node.py`** & **`config/robot_config.yaml`**: Parameterized `i2c_sda_gpio: 10`, `i2c_scl_gpio: 11`, `reset_pin: -1`, and wired `i2c_bus_guard` around all I2C reads/init.
- **`scripts/setup_robot_rpi5.sh`**, **`scripts/check_rpi5_setup.sh`**, **`tools/test_bno08x_hardware.py`**, **`documentation/RPI5_SETUP.md`**, **`documentation/GPS_RTK_SETUP.md`**, **`README.md`**: Updated for `i2c1-pi5,pins_10_11,baudrate=100000`, `SPI0` conflict checking, and Pins 19 & 23 wiring.
- **Autostart Service (`/etc/systemd/system/conerobot.service`)**: Configured `robot_type:=both` autostart on boot with `KillSignal=SIGINT` clean shutdown.

---

## 5. Phase 3 — Current BNO08x SHTP Issue (INA219 Working, BNO08x Silent)

### Observed Symptoms (2026-12-22)
- Fleet Dashboard received live **INA219 voltage data (`11.80 V`)** over `/dev/i2c-1` — proving the I2C1 bus, Pins 19/23 overlay, `system_info_node`, and Foxglove Bridge are all healthy.
- `/imu/heading` published nothing; `bno08x_node` logged **25,701+** consecutive warnings:
  ```text
  Transient BNO08x I2C read error (suppressed, count=25701): No game quaternion report found, is it enabled?
  ```

### Software Bug Found & Fixed in `bno08x_node.py`
Two bugs in `bno08x_node.py` masked initialization failures and prevented self-recovery:
1. `ReliableBNO08X_I2C.enable_feature()` added `feature_id` to `self._enabled_features` immediately upon sending `SET_FEATURE_COMMAND (0xFD)` **without verifying that a real Channel 3 sensor report arrived** (so `bno08x_node` falsely reported `"initialized successfully"` even when the sensor ignored the command).
2. The error handler only re-sent `enable_feature()` on the same `self.sensor` object (with an out-of-sync TX sequence number) and never escalated to a full soft-reset + fresh `ReliableBNO08X_I2C` re-init.

**Fix applied to `bno08x_node.py`:**
- Ported the verified `drain_queue()` + `enable_feature()` Channel 3 polling loop from `tools/test_bno08x_hardware.py`.
- Added automatic escalation: after 60 consecutive `"report found, is it enabled"` ticks (~1.2 s), `bno08x_node` now triggers a full soft-reset + fresh `ReliableBNO08X_I2C` re-initialization (rate-limited to once every 10 s).

### Raw SHTP `--debug` Packet Trace Findings (2026-12-22)
Running `python3 tools/test_bno08x_hardware.py --debug` (with `conerobot.service` stopped) revealed the underlying BNO08x chip state:

1. **Both I2C devices ACK cleanly:**
   - `Detected I2C devices: 0x40, 0x4A`
   - INA219 read `11.80 V` steadily for the full 10-second run.
2. **BNO08x returned valid Product IDs (`0xF8`):**
   - `10004148` — SH-2 Sensor Hub SW `3.2.13` (Build 6)
   - `10003171` — MotionEngine SW `4.2.10` (Build 548)
   - `10003254` — IMU Driver SW `4.4.3` (Build 485)
   - `10003606` — Magnetometer Driver SW `1.2.4` (Build 230)
3. **Smoking-Gun Protocol Anomalies in the Trace:**
   - **Watchdog Reset Cause (`0x03`):** Byte `[0x05]` of the first `PRODUCT_ID_RESPONSE` (`0xF8 0x03 0x03 0x02`) reports **Reset Cause = `3` (Watchdog Timer Reset)**.
   - **Software Reset (`0x01` on Channel 1) did NOT reset the chip:** After sending `0x01` on Channel 1 twice (`Host TX Seq 0` and `1`), the BNO08x's sequence numbers **did not reset to `0`** — Channel 0 remained at **Seq `25`** and Channel 2 remained at **Seq `66 → 72`** (with no `Reset Complete` or boot advertisement packet).
   - **SHTP Error List on Channel 0:** Immediately after reset attempts, Channel 0 returned:
     ```text
     Channel: SHTP_COMMAND (0), Sequence number: 25
     [0x04] 0x01 0x02 0x02 0x02 0x02 0x02 0x02 0x02 0x02 0x02 0x0C
     ```
     (`0x01` = SHTP Error List, followed by repeated transport error `0x02` and `0x0C`).
   - **Complete Silence on Sensor Reports:** Every `SET_FEATURE_COMMAND (0xFD)` sent on Channel 2 — Game Rotation Vector (`0x08`), Rotation Vector (`0x05`), Gyroscope (`0x02`), and Accelerometer (`0x01`) — received `data_length = 0` (zero response packets across 48 attempts).

### Root Cause Confirmed via Direct Stock `BNO08X_I2C` + SH-2 Error Log Probe (2026-12-22)
After the cold power cut, querying the BNO08x directly with stock `BNO08X_I2C` proved the hardware is **100% healthy**:
- **SH-2 Internal Error Log (`0xF2 cmd 0x01`):** returned `f1 00 01 00 00 00 00 ff ...` (`0xFF` = **zero internal firmware/hardware errors**).
- **Stock `enable_feature(0x01)` & `enable_feature(0x08)`:** succeeded on the very first attempt, returned valid `GET_FEATURE_RESPONSE (0xFC)` packets (`32 ms` Accel, `50 ms` Game Rotation), and immediately streamed **40 live Channel 3 sensor reports in 0.8 s**.
- **Why `ReliableBNO08X_I2C` failed even after the cold reset:**
  1. `ReliableBNO08X_I2C` overrode `_handle_sensor_report()`, which **does not exist** in `adafruit-circuitpython-bno08x` (incoming reports populate `self._readings[feature_id]` instead), so `self._enabled_features` stayed permanently empty and `enable_feature()` threw `Sensor did not start streaming` even when reports were arriving!
  2. `ReliableBNO08X_I2C._send_packet()` returned `None` instead of the sequence number.

**Final Fix Applied to `bno08x_node.py` and `tools/test_bno08x_hardware.py`:**
- Removed the broken `ReliableBNO08X_I2C` subclass completely and switched both files to **stock `BNO08X_I2C`**.
- Verified real streaming in `_enable_feature_safe()` / `enable_and_verify()` by checking `adafruit_bno08x`'s real **`feature_id in sensor._readings`** dictionary.
- Kept `i2c_bus_guard` (`flock`), optional `reset_pin` hardware reset, `pinctrl` stuck-SDA recovery, and 60-tick full re-init escalation.

---

## 6. Action Plan & Next Steps

### Step 1 — True 15-Second Cold Power Cut (Immediate Test)
```bash
sudo shutdown -h now
```
1. Wait for the Pi's green activity LED to stop blinking.
2. **Physically unplug the LiPo battery / power supply for 15 seconds** (confirm the MikroE BNO08x Click 3.3 V LED turns completely off).
3. Power back on and check:
   ```bash
   journalctl -u conerobot.service -n 30 --no-pager | grep -i bno08
   source /opt/ros/jazzy/setup.bash
   timeout 3 ros2 topic echo /imu/heading --once
   ```

### Step 2 — Permanent Hardware Mitigation: Wire BNO08x `RST` Pin (Recommended)
To prevent any future BNO08x watchdog wedge from requiring a physical battery unplug:
1. Run **1 jumper wire** from **`RST` (Left Pin 2)** on the MikroE BNO08x Click to **Pin 11 (`GPIO 17`)** on the Raspberry Pi 5.
2. Set `reset_pin: 17` under `bno08x_node:` in `src/cone_robot_control/config/robot_config.yaml`.
3. `bno08x_node` + `i2c_bus_guard.py` already automatically pulse `reset_pin` LOW for 25 ms whenever the BNO08x fails init or stops responding.

### Step 3 — If BNO08x Still Fails Immediately After Cold Power Cut
1. Stop `conerobot.service` and capture the first ~60 lines of:
   ```bash
   sudo systemctl stop conerobot.service
   python3 ~/github/ConeRobot/tools/test_bno08x_hardware.py --debug | head -n 80
   ```
   Check whether Channel 0/2 sequence numbers start at **`0`** right after power-on (confirms clean POR) and whether `0x02`/`0x0C` errors still appear.
2. Measure `3V3` to `GND` directly on the MikroE BNO08x Click with a multimeter (should be `3.25–3.35 V`).
3. Test with the INA219 temporarily unplugged (isolates whether INA219 wiring/load affects signal edges) and/or try `baudrate=50000` in `/boot/firmware/config.txt`.
4. Verify the MikroE Click board's `PS0`/`PS1` jumpers are still firmly set for **I2C mode (`PS0=0, PS1=0`)** and `RST`/`BOOTN` are not shorted or loose.

---

## 7. Quick Diagnostic Commands Reference

> **CRITICAL RULE ON PI 5:** Never run `lgpio.gpio_read()` or `gpiod` on active hardware I2C pins (`GPIO 10/11` or `GPIO 2/3`) — it disconnects hardware `I2C1` (`a3`) until reboot.

```bash
# 1. Verify active /boot/firmware/config.txt I2C & SPI lines
grep -nE '^\[|i2c|spi' /boot/firmware/config.txt

# 2. Verify live kernel Device Tree pinmux for i2c1 (100% read-only, safe without pinctrl)
python3 -c "
import glob, struct, os
i2c = glob.glob('/proc/device-tree/**/i2c@74000/pinctrl-0', recursive=True)
ph = struct.unpack('>I', open(i2c[0], 'rb').read()[:4])[0] if i2c else None
for p in glob.glob('/proc/device-tree/**/phandle', recursive=True):
    if struct.unpack('>I', open(p, 'rb').read()[:4])[0] == ph:
        d = os.path.dirname(p)
        print('Active i2c1 node:', d)
        print('Active i2c1 pins:', open(os.path.join(d, 'pins'), 'rb').read())
"

# 3. Safe bus scan (stop conerobot.service first so bno08x_node doesn't collide)
sudo systemctl stop conerobot.service
timeout 5 i2cdetect -y 1 || echo "I2C1 TIMED OUT"
sudo systemctl start conerobot.service

# 4. Safe manual bus clear (requires pinctrl; restores RP1 a3 pu)
python3 ~/github/ConeRobot/tools/clear_i2c_bus.py

# 5. Live BNO08x SHTP debug trace
sudo systemctl stop conerobot.service
python3 ~/github/ConeRobot/tools/test_bno08x_hardware.py --debug
sudo systemctl start conerobot.service

# 6. Check kernel I2C errors & ROS 2 service logs
sudo dmesg | grep -iE 'i2c|designware' | tail -n 20
journalctl -u conerobot.service -n 50 --no-pager | grep -iE 'bno08|ina219|battery|i2c'
```
