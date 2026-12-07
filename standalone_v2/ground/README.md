# Laptop radio, operator controls and calibration

The reference USB radio is an **Adafruit Feather M0 RFM95 LoRa 900 MHz**, product 3178. It connects directly to the laptop over USB. The onboard radio is a soldered HopeRF RFM95W-915S2. Both use the SX1276 packet format at 915 MHz. The user's existing radio part numbers are unknown. A matching carrier frequency alone does not establish compatibility. A USB modem with transparent serial, AT commands, LoRaWAN, Meshtastic or SX1262 needs ground firmware or a bridge for that hardware. The supplied Feather sketch uses CS 8, reset 4 and polled IRQ flags. Fit the antenna specified for each 915 MHz device before enabling RF. The fixed 915 MHz profile assumes a US laboratory installation. Confirm the permitted test setup for the installation. [Feather radio hardware](https://www.adafruit.com/product/3178) · [Adafruit radio pinout](https://learn.adafruit.com/adafruit-feather-m0-radio-with-lora-radio-module/pinouts) · [Semtech SX1276](https://www.semtech.com/products/wireless-rf/lora-connect/sx1276)

## Build and pair

With Adafruit SAMD 1.7.17 installed in Arduino IDE, choose **Adafruit Feather M0** and upload `usb_radio/usb_radio.ino` over USB. The binary was cross-compiled with Arduino CLI, the Adafruit SAMD core and Arm GNU 14.3.1. A known-compatible USB bootloader is required to install a raw binary. The Arduino IDE Upload action uses the board's matching bootloader protocol. [Ground-radio binary](../results/firmware/usb_radio_feather_m0.bin)

A private pairing for aircraft 01 and a prebuilt matching STM32 image are supplied in the owner workspace beside this shareable package. With that image flashed and those credentials in place, launch with `python3 ground/main.py station` to autodetect exactly one Feather M0. The following commands create a different pairing from scratch and start in the version root, the folder containing this guide's `ground/` directory. Use Python with Tkinter and pyserial 3.5. On macOS the radio normally appears as a `/dev/cu.usbmodem…` device after the sketch starts. On Windows use the actual `COM` port. Close the Arduino serial monitor first.

```sh
python3 -m pip install pyserial==3.5
python3 ground/main.py pair private/aircraft-01
make -C firmware BUILD=../tmp/paired PAIR_HEADER=../private/aircraft-01/pair_config.h
python3 -m serial.tools.list_ports -v
python3 ground/main.py station --port /dev/cu.usbmodemEXAMPLE --pair private/aircraft-01/pair.json
```

Flash the newly built `tmp/paired/omni2.bin` into the flight STM32 via SWD at 0x08000000. Keep the generated header, pair JSON and paired binaries private. A fresh pair directory prevents accidental overwrites. The USB radio acts as a packet bridge and has no stored command key. The packaged diagnostic STM32 firmware boots unpaired, allowing the IMU, ADC and UART to be checked before creating private credentials. [Flight flashing and commissioning](../firmware/README.md)

## Controls

Each command contains desired acceleration in a world frame with x forward at startup, y left, z up, plus independent roll, pitch and yaw. One milli-g is 0.00980665 m/s². Zero acceleration during drive asks the controller to balance gravity. The manual station has no absolute position feedback. A fixed camera, printable body and datum markers, and the optional vision station support holding one point in a captive near-hover rig. [Camera setup and stationary position hold](vision_guide.md)

1. Start on the captive rig with the physical permit open and confirm healthy telemetry. Complete sensor and propulsion calibration before engaging the motors.
2. Close the local permit, then choose **Arm at neutral**. Wait for the Apply button to become available after 2.7 s of observed armed status. A Space key already down at that time must be released and pressed again.
3. **Hold Space** and adjust any of the six sliders with the mouse. Releasing Space disarms. You can also preset the sliders and hold the on-screen **Hold to apply commands** button. Releasing that button or moving the pointer off it disarms. The input that began drive owns the hold. Clicking or releasing a slider while holding Space keeps the hold active. The status line shows the constrained acceleration and attitude reference available to the radio.
4. Changing to another application disarms. Escape or **Stop** latches a stop request. Use **Disarm / zero** to clear it, open the local permit to clear any aircraft fault, and repeat the explicit arming sequence. USB loss, a stalled GUI or beacon timeout ends drive. The aircraft gates PWM after a 400 ms command timeout. The ESC has a nominal 83 ms missing-PWM timeout and the shaft coasts. Keep the captive rig supported and its protected-power disconnect accessible.

### Manual command limits

The default sliders allow ±150 mg per acceleration axis, ±15° of roll or pitch and ±90° of startup-relative yaw. The station limits the combined acceleration to 150 mg and checks actual and requested body tilt. Simultaneous ±15° roll and pitch would tilt the body by about 21° and will disarm. Move the sliders back inside the envelope and arm again. A tighter flashed calibration can also reject a command.

For a physically qualified rig, use the completed JSON that generated its flash record. Pack it, check it with the flight code, and pass the same file to the station. Run from the version root.

```sh
python3 firmware/configure.py pack tmp/fitted.json tmp/calibration.bin
make -C firmware check-cal BUILD=../tmp/verify CAL=../tmp/calibration.bin
python3 ground/main.py station --envelope tmp/fitted.json --pair private/aircraft-01/pair.json
```

The loader requires all eight motor tables and all finite calibration fields. It checks the command limits against the firmware's accepted ranges. The station cannot identify the flashed record over this protocol. Confirm its SWD readback matches the record produced from that JSON before operating with wider limits. The native `check-cal` command checks the other calibration bounds, CRC and mixer rank. Fixture measurements establish the usable physical limits.

| Setting | Manual station behavior |
|---|---|
| `max_accel_g` | The whole-vector cap is the largest integer mg strictly below the calibrated limit to leave float comparison margin. Diagonal inputs scale together. |
| `max_tilt_deg` | Limits the angle between body up and world up. Roll spans the calibrated range. The pitch slider spans at most ±90° using the ZYX Euler convention. |
| `max_rotation_error_deg` | Bounds the quaternion separation from the latest measured attitude. The station also admits slider targets no farther than 30° from that attitude and slews the outgoing reference from measured pose at up to 15°/s. An outside target disarms and displays the reason. Approach wide attitudes gradually with continuous hold and measured tracking. |
| Optional `laptop_yaw_limit_deg` | Sets an explicit startup-relative yaw slider cap from 1° to 180° in the same JSON. The default is the smaller of 90° and the calibrated tracking-error limit. This extra field is station-only. The onboard controller checks total angular error. |

A camera-based hold has its own near-hover limits. The extended manual envelope applies only to this station. [Vision limits](vision_guide.md)

## Air and USB formats

The air link is point-to-point with a 32 MHz radio crystal, 915 MHz, SF7, 500 kHz bandwidth, coding rate 4/5, eight preamble symbols, explicit length header, radio CRC, sync 0x12 and PA_BOOST at nominal +5 dBm. A 48-byte frame uses 83 payload symbols plus 12.25 preamble symbols, approximately **24.4 ms airtime**. The aircraft sends a status beacon every 150 ms. The ground bridge relays a matching response at most once within 95 ms of reception. The aircraft accepts only one reply to its current beacon within 135 ms of issuance. A changing command is thus sampled at approximately 6.7 Hz while stabilization runs on the aircraft at 250 Hz. Measure actual USB/OS latency, delivery ratio and coverage in the cage. [LoRa modem design documentation](https://www.semtech.com/products/wireless-rf/lora-connect/sx1276) · [SipHash reference](https://github.com/veorq/SipHash)

| Byte offsets | Type and meaning |
|---|---|
| 0–3 | ASCII O2, protocol version 1, message type 1 beacon or 2 reply |
| 4–7 | Non-zero 32-bit pair address |
| 8–15 | 64-bit boot nonce from the aircraft hardware RNG |
| 16–23 | 32-bit beacon sequence, then aircraft issue time in milliseconds. Echo both in a reply. |
| 24–39, beacon | State, flags, u16 battery mV, i16 current centiamps, i16 roll/pitch/yaw centidegrees, i16 relative barometric altitude cm, zero i16 |
| 24–39, reply | Action 0 disarm, 1 arm, 2 drive, 3 kill; zero reserved byte; three i16 world accelerations (mg), three i16 attitude angles (centidegrees), zero i16 |
| 40–47 | SipHash-2-4-64 of bytes 0 through 39 under the 16-byte pair key, little endian |

All multibyte fields are little endian. USB uses the same 48-byte payload in COBS with a zero terminator. The MAC provides integrity and origin authentication. Telemetry is readable over the air. Raw USB passthrough cannot arm an unpaired aircraft. Reproduce the embedded-C/host-Python message, timeout, timer wrap and operator latch checks with `python3 ground/check_link.py --work tmp/link-test` from this version's root. An additional bench simulation exercised the compiled aircraft radio driver and the actual Feather sketch against two simulated SX1276 chips with USB frames reaching the Python decoder. Radios have not been exercised over the air.

## Acquire and fit calibration

**First signed thrust measurements.** The flight application inhibits propulsion while its calibration is blank. For the initial characterization, have the motor test shop use a guarded dynamometer with a 3.3 V centred-PWM generator and one V2 ESC loaded with the supplied first-article image. The assembler can perform this before fitting the signal jumper for that ESC, or use an isolated matching ESC cell as a fixture. Only the test motor and instrumented supply connect to that fixture. A fixture-rated power disconnect, independent branch limit and RPM, torque, thrust and pack-voltage measurements are required. Keep the flight computer signal disconnected from the test source, and have the assembler restore and continuity-test all flight jumpers for delivery. Verify the same measured curves on the corresponding final channels under restraint after fitting the calibration. The first-article 8 A software setting is a commissioning limit, including on the external stand.


Use a **separate 3.3 V USB-UART adapter** for the STM32 diagnostic serial output. Connect target TX (PA9) to adapter RX and common ground. Keep its supply wire open. Diagnostic output is 115200, 8N1 and is distinct from the Feather radio's USB port. Connect the battery through the instrumented bench fixture. For six-face calibration keep the motor phases unplugged and the local permit open.

Generate a fresh schema with `python3 firmware/configure.py template tmp/measurements.json`. For each body axis put the indicated face upward and allow the IMU to settle. Collect faces +X, -X, +Y, -Y, +Z and -Z into the same file. The logger rejects movement, stale IMU samples and a closed local enable. A repeated face requires a fresh output file.

```sh
python3 ground/calibrate.py capture --port /dev/cu.usbserialEXAMPLE --face=+X --output tmp/imu.csv
```

| Input CSV | Required fields and method |
|---|---|
| Six-face fixture | `face,ax_g,ay_g,az_g` in the raw IMU chip frame. The capture command fills this. Each face needs at least five samples. The fit recovers the signed right-handed axis permutation plus sensor-frame offsets and gains and reports invalid alignment. |
| Power reference | `v_counts,v_meter,i_counts,i_meter`. Log raw counts against a calibrated meter/load at three or more points including no current, a ≥2 V battery range and ≥1 A load range. Use volts and amps. Check slope and residuals, then validate over the intended operating range. |
| Motor stand | `motor,knot,pwm_us,force_n,reaction_nm,bus_v`. Include M1–M8, knots −2,−1,0,1,2 from maximum qualified reverse to maximum qualified forward, at least two observations per motor/knot. Express force and reaction torque along the positive shaft axis of that motor. Tare the fixture first; torque is its reaction on the airframe. Use a single qualified low-voltage bin. Verify across the entire operating envelope separately. |

```sh
python3 ground/calibrate.py tmp/measurements.json tmp/fitted.json --imu tmp/imu.csv --power tmp/power.csv --motors tmp/motors.csv
python3 firmware/configure.py pack tmp/fitted.json tmp/calibration.bin
```

For an automatic first estimate of reversal dynamics, add `--dynamics tmp/steps.csv` to the fitting command. Columns are `motor,sign,force_step_n,t10_s,t90_s,coast_ms`. For each motor and both signs, provide at least two protected fixture tests: the absolute size of a qualified force step, times at 10% and 90%, and time from neutral command until measured rotation stops in that sign. The fitter uses 75% of the slowest observed 10–90% average rate and 125% of the longest measured coast time. Confirm the fitted values across load, temperature and pack voltage on the rig.

Before the pack step, complete the remaining measurement fields in the fitted JSON. Weigh the assembled aircraft, locate its CG, identify control gains on the rig, and enter qualified slew and neutral dwell per rotor. Measure those dynamics from a timestamped thrust/torque trace during both signs of a commanded step/reversal. Use the slower observed qualified change and the longer required neutral interval, including uncertainty. The fit preserves these entries. No file with missing measurements arms the system. Follow the firmware instructions to write the 552-byte record to the calibration flash sector and verify its readback. Remove the diagnostic probe before powered movement.
