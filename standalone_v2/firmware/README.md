# Omni8 V2 onboard software

The STM32F405RG boots from its internal flash when the battery is connected. It reads an ICM-42688-P, BMP390 and two pack-monitor ADC channels, talks directly to its RFM95W, and drives eight centered PWM inputs. The processor runs the local attitude loop at a nominal 250 Hz. The air radio sends telemetry and accepts laptop commands at a separate 150 ms cadence. All eight ESC processors need their own firmware, settings and bench-proven pulse interpretation. The STM32 binary is for the central flight controller.

This revision is designed for restrained operation. It contains a **cut-to-inhibit** loss response, which removes thrust in the air. The position and velocity of an untethered aircraft are unobserved. The local estimator can level from gravity and integrate body rotation. Its yaw reference starts at boot and drifts with gyro bias. The operator requests attitude and **acceleration**, so accumulated translation needs external observation. The BMP390 supplies diagnostic relative height. It has no feedback path into the thrust control loop.

## Load the diagnostic image first

Connect an ST-LINK in SWD mode to the central programming header with VTref (3.3 V sense), GND, SWDIO, SWCLK and NRST. Power the PCB with its own current-limited input for first bring-up. Leave the physical authorization switch open and disconnect all three-phase motor leads. The keyed orientation must be confirmed from the board drawing. J903 pins 1–5 are VTref, SWDIO, GND, SWCLK and NRST. J904 pins 1–3 are ground, TX and RX. J902 pins 1–2 are 3.3 V and the pulled-down local enable input. The central SWD target is separate from the eight individual NXP ESC SWD headers.

The included [diagnostic binary](images/omni2_diagnostic.bin) contains an unpaired flight-controller application. Its radio command path stays offline; its hardware motor permit stays low. The [matching ELF](images/omni2_diagnostic.elf) provides debug symbols, including `omni_debug`. Flash the binary at **0x08000000** with verify enabled, or load the ELF at its embedded addresses. For STM32CubeProgrammer CLI:

```sh
STM32_Programmer_CLI -c port=SWD -d images/omni2_diagnostic.bin 0x08000000 -v -rst
```

The examples below assume this `firmware/` directory. Install Arm GNU Toolchain for Cortex-M, GNU Make, Python 3 and a C11 host compiler. Put `arm-none-eabi-gcc` and its companion tools on PATH, or pass `CROSS=/path/to/bin/arm-none-eabi-` to Make. Build artifacts default to a temporary directory. These commands reproduce the unpaired build and test the exact allocator and arming state machine on the laptop.

```sh
make BUILD=../../tmp/v2_factory
make hostcheck BUILD=../../tmp/v2_factory
python3 configure.py template ../../tmp/v2_factory/measurements.json
```

For a personalised unit, generate private pairing material with the [ground tools](../ground/README.md), then run `make BUILD=../../tmp/v2_private_build PAIR_HEADER=/absolute/private/path/pair_config.h`. That resulting binary and ELF contain the per-unit key. After programming, power cycling starts a new aircraft hardware-RNG session. The laptop's credentials have to match. The public binary contains no per-unit secret.

## Bench serial and sensor checks

Connect a 3.3 V USB-UART receiver to PA9 (aircraft TX) and common ground. Open the laptop serial terminal at **115200 8N1**. A line arrives at 10 Hz and the column header repeats every 20 lines. This output is continuous from reset, including on the unpaired image. UART input has no command handler.

```text
ms,accel_x_g,accel_y_g,accel_z_g,gyro_x_rad_s,gyro_y_rad_s,gyro_z_rad_s,v_adc,i_adc,pressure_pa,state,flags
```

Accelerometer and gyro columns are in the **package axes**, ahead of calibration and bias subtraction. The ADC values are native 12-bit counts. Unavailable IMU or pressure data are reported as `nan`. The MCU checks the IMU identity, configured range readback, fresh-data status and nonsaturated samples. A stationary 500-sample window (~2 s) aligns roll/pitch to gravity and estimates the three gyro biases. Nonstationary startup resets that window. Compare six static gravity orientations and known positive rotations with the case labels. In TDK Figure 16, the pin-1 dot is at sensor −X/+Y with Z out of the lid. A top-left installed dot, with body +X right and +Y up on the PCB, implies the candidate map [1,2,3]. Actual readings and assembled orientation decide the stored map. The IMU runs at ±8 g and ±1000°/s. BMP390 factory coefficients compensate the raw pressure and temperature. Relative height uses the first valid pressure and a local linearization. [TDK ICM-42688-P datasheet, §§10.1 and 14](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000347-icm-42688-p-v1.6.pdf) · [Bosch BMP390](https://www.bosch-sensortec.com/en/products/environmental-sensors/pressure-sensors/bmp390)

## STM32 pin and timing assignments

| Function | Assignment and behavior |
|---|---|
| Motor 1–4 | PC6/7/8/9 on TIM3 channels 1–4 |
| Motor 5–8 | PB6/7/8/9 on TIM4 channels 1–4 |
| Local authorization / MCU permit | PC4 active high external permit, PC5 active high MCU output. Both have hardware pulldowns. The board buffers require both high; disabled ESC-side signals have pulldowns. |
| ICM SPI1 | PA4 CS, PA5 SCK, PA6 MISO, PA7 MOSI. PC13 INT1 available. Firmware polls data-ready at each control sample. |
| BMP390 | PB10 SCL, PB11 SDA, address 0x76. A bounded open-drain software transaction on the I2C2 pins handles missing or stuck devices. |
| RFM95W SPI2 | PB12 CS, PB13 SCK, PB14 MISO, PB15 MOSI, PC2 active-low reset, PC3 DIO0 available. Driver polls the radio IRQ register. |
| Pack and debug | PC0 ADC10 pack voltage, PC1 ADC11 discharge current. PA9 TX provides the console. PA13 SWDIO, PA14 SWCLK and NRST connect to the probe. |

A KiCad hierarchical netlist audit verified 275 package pins, logic and passive endpoints against these bindings. A separate comparison then matched all 1,841 named circuit pad endpoints examined in the actual board file, after normalizing KiCad slash notation. The integrated ESC sections use factory-soldered signal jumpers J911–J918 to J107–J807 respectively and a common power-return assembly. Confirm continuity to pin 31 (P1_2) on each MCXA133 after manual assembly. The unloaded flight-controller header signals alone cannot verify the installed motor channels.

The internal HSI/PLL supplies 84 MHz SYSCLK and 48 MHz to the hardware RNG. The timers have 1 µs ticks and 5 ms output frames. Startup explicitly inhibits the motor gate first. Immediately before enabling, the software loads all eight *measured* neutral pulses. The independent watchdog has a nominal 100 ms timeout under a stalled main loop. Its actual time depends on the LSI oscillator. Scope PC5 and every gated output under reset and artificially halted flight code, and check the actual ESC response with phases disconnected. [STM32F405/415 reference manual RM0090](https://www.st.com/en/microcontrollers-microprocessors/stm32f405-415/documentation.html)

## Provisioning measured limits

The 552-byte little-endian `cal_t` record occupies the start of flash sector 11 at **0x080E0000**. The image link region ends before this sector. A checksum, schema version, range and direction checks, eight measured pulse curves and a full-rank mixer are required before the gate can rise. Blank flash boots in calibration-needed state. Flash the measured file separately with sector-selective erase. Mass erase removes it. Restore and verify both program and calibration when using a mass-erase procedure.

- Enter mass in kg, CG offset in body FLU metres from the drawing origin, and a signed three-index sensor-to-body map. Sensor biases and scale corrections apply to package channels **before** the map. Each gain is dimensionless and each static accelerometer offset is in g.
- `attitude_gain` maps quaternion error to target rate (s⁻¹). `rate_gain` maps rate error to torque (N·m per rad/s). Record the per-axis permitted torque, permitted total acceleration in g, maximum body tilt and maximum angle from the present to the requested attitude. Choose gains and load limits from fixture tests.
- Record calibrated V/count, A/count and zero-current count across the intended pack range. Nominal divider ratio is 11 and nominal discharge-current slope is 0.012 V/A. The drive requires in-range voltage and current readings. Battery limits are software supervision at 250 Hz. Protection against hard shorts and regenerative overvoltage needs the hardware design.
- For each M1–M8, measure five signed force knots in N and their pulses in µs on both sides of neutral. Knots represent reverse limit, reverse mid, true neutral, forward mid and forward limit. Pulse order may increase or decrease to match wiring. Keep force bounds conservative across pack sag and temperature. Measure signed drag torque/force for each hand and direction. The model accepts one absolute `drag_m` per motor. Significant forward/reverse asymmetry in that ratio requires a revised directional model.
- Measure `slew_n_s` in N/s and `reverse_neutral_ms` in ms. The force demand ramps to zero and waits at neutral before restarting in the opposite direction. Scoped signed PWM and measured signed RPM, torque and thrust are needed to verify that neutral actually produces the intended behavior on the AM32 configuration. The assumed rotor inertia is significant. Eight static force limits alone cannot establish dynamic authority.

Use `../ground/calibrate.py` to fit supported fields from the measured data. Fill the remaining measured parameters and gains. The builder only serializes a complete numeric record. The checker runs the same range and geometry checks as the flight firmware.

```sh
python3 configure.py pack ../../tmp/v2_factory/measurements.json ../../tmp/v2_factory/calibration.bin
make check-cal BUILD=../../tmp/v2_factory CAL=../../tmp/v2_factory/calibration.bin
STM32_Programmer_CLI -c port=SWD -d ../../tmp/v2_factory/calibration.bin 0x080E0000 -v -rst
```

## Authority, arming and first article

The mixer is generated from [the mechanical rotor table](../mechanical/geometry.json). It uses the measured CG and per-motor drag arm. Its six rows are body FLU force [N] and moment [N·m]. The solver intersects all eight signed motor limits with the two-dimensional nullspace to find an exact wrench and minimize total squared thrust. An infeasible static command latches a fault. The per-motor slew and reversal dwell act after allocation. Saturation or delayed force during a reversal can produce large **actual** wrench errors even when a static request is feasible. The live SWD diagnostic `omni_debug.rate_limited_mask` identifies the affected channels. ESC-side RPM feedback and a dynamic reallocator are outside this first article.

1. Start stationary with local authorization open. After pairing and calibration, obtain a healthy IMU, estimator and voltage/current data. Establish the authenticated radio link in DISARM. Close local authorization. ARM must follow a recent DISARM response. Holding the switch high from power-on prevents arm until an open state is observed.
2. Send neutral ARM replies for **at least 2.5 s after the accepted ARM**. The baseline AM32 target waits more than one second of neutral plus at least 31 neutral captures before arming and then plays its startup indication. The 2.5 s engineering dwell needs confirmation on the programmed ESC. An early DRIVE faults. With ARM established, explicitly holding DRIVE enables gravity-compensated body thrust even at zero requested acceleration. The laptop time limit, current limit, and test rig must accommodate that force.
3. The 250 Hz attitude loop targets the commanded orientation and uses body rate feedback. Body force uses the measured attitude to rotate the desired world acceleration plus gravity. During drive, gyro integration carries attitude and suppresses gravity corrections from translational acceleration. Long drives accumulate gyro error. Repeat known poses and inspect drift and axes on the fixture.
4. An authenticated KILL, open switch, unhealthy sensor or supply, control-loop gap greater than 8 ms, out-of-range pose, infeasible wrench, or 400 ms without an accepted keep-alive while armed latches the outputs off. The 400 ms is measured from onboard reception. A response to an outstanding challenge can already be up to the radio deadline old when accepted. For a cut under scheduler failure, hardware watchdog reset eventually releases the permit. For software-requested inhibit the MCU waits up to about 2.15 ms for both timers to pass their pulse-high window. Opening the physical switch still drives the gated lines low asynchronously. An arbitrary-time cut can shorten the last pulse into the valid reverse-width range. The V2 AM32 fork delays pulse commitment until the next valid capture within 13 ms and primes a new train with neutral. At 200 Hz this adds one 5 ms input frame. Its nominal no-input cutoff is about 83 ms, followed by shaft coast. With motors disconnected, vary the switching instant across the frame to verify the final pulse is discarded on the installed firmware, then measure actual electrical cutoff and shaft coast under restraint. A separately rated fixture power disconnect removes power during an emergency. Recover by opening the physical permit and explicitly sending DISARM, then beginning a fresh arm sequence. Keep the rig mechanically supported during these tests.
5. Telemetry state 0 means disarmed, 1 armed, 2 latched fault, 3 calibration required. Flag masks 1/2/4/8/16/32/64/128 indicate respectively fresh IMU, recent barometer, power within the stored bounds, physical permit high, initialized paired radio, drive active, accepted calibration, and attitude initialized. Radio initialized means the radio passed startup checks; the command lease independently monitors packet freshness.

`make hostcheck` tests 400 deterministic randomly composed feasible wrenches, all 12 single-axis signs, over-limit demands, orientation and rotation, timing rollover, calibration validity, and neutral dwell and slew. An illustrative 20 s rigid-body example starts already in hover, commands a 12 s roll to inverted, then two opposite one-second horizontal acceleration pulses. At 2.5 kg with hypothetical +13/−9 N motors, 10 N/s and 100 ms neutral dwell it finished at −180.000° roll and [+1.245, −0.599, −0.018] m displacement. The fixture spent 0.848 s limited by slew/dwell. The lateral displacement error is material. This is an example under synthetic inertia, lag and perfect body-state feedback. It supplies no measured thrust, pulse calibration, drift bound, impact rating or flight release. An independent HiGHS linear program agreed with the MCU allocator on 449 feasible and 251 infeasible simultaneous wrenches; the largest residual was 4.30e-6 across force and torque entries. Further checks included AddressSanitizer/UBSan host tests, calibration byte round-trip and paired and unpaired Cortex-M4F hard-float links. Timing, sensor frame signs and electrical behavior on a populated board still require physical qualification.
