# Cube flight authority and Pixhawk control

The primary aircraft has one rotor at each of eight cube vertices. Its axes and handedness come from `design.json`. Under the study bounds of +8.708 N forward and −6.096 N reverse per motor, the 2.8 kg cube can hover upright. Its worst-direction force is enough to support 2.465 kg. Hovering **at every attitude** with a 25% force reserve at 2.8 kg requires at least **+12.36/−8.65 N per motor** if reverse thrust is 70% of forward thrust, or **±10.51 N** with symmetric drives. Neither bound has been demonstrated by a reversible propeller/ESC on these motors.

The equations above assume the four-CW/four-CCW hand assignment in the design file. A currently identified commercial reversible candidate, the **APC 11×5.5R-RH**, comes in a verified single hand. Eight identical props require the uniform-hand model below, a compatible bidirectional shaft adapter and a new physical clearance check for the 279.4 mm swept diameter. [APC product and hub dimensions](https://www.apcprop.com/product/11x5-5r-rh/)

## Run the offline tools

Use Python 3 with NumPy and SciPy. To install them in your Python environment, run `python3 -m pip install -r control/requirements.txt`. The study ran with NumPy 2.1.3 and SciPy 1.15.3. Run the following from the project root. `--wrench` accepts any simultaneous FLU force in newtons and moment in newton-metres. `--motor-map` prints each Pixhawk FRD actuator definition. The `--px4-geometry` output is an airframe-default fragment for a clean PX4 SITL profile. Select the matching geometry and verify its rotor map. It omits arming, PWM transport, battery and failsafe configuration. A reversible mask in the fragment cannot implement an asymmetric physical drive or supply its calibration. Positive and reverse bounds in the numerical tools are independent of a particular ESC command range.

```sh
python3 control/authority.py --geometry cube --mass 2.8 --motor-map
python3 control/authority.py --geometry cube-upright --px4-geometry
python3 control/authority.py --geometry cube --mass 2.8 --forward 8.7083 --reverse-ratio 0.7 --wrench 1 0 27.45862 0 0 0
python3 control/authority.py --geometry cube --reverse-ratio 0
python3 control/authority.py --geometry cube-upright --mass 2.8
python3 control/authority.py --geometry cube --mass 2.6 --spin all-cw --reverse-ratio 0.7
python3 control/pose_demo.py --geometry cube --mass 2.6 --spin all-ccw
python3 control/pose_demo.py --geometry cube --position 0.25 0.10 0.15 --rpy 5 -3 8
python3 control/pose_demo.py --geometry cube-upright
```

`cube` uses the signed directions in the shared design, with a **hypothetical** 0.70 reverse ratio by default. `cube-upright` turns the four downward-facing pods over, retains the motor spin labels and defaults to one-way thrust. The `ring` option retains the earlier 35° layout for numerical comparison. For ring-only cant studies use, for example, `--geometry ring --cant 55 --reverse-ratio 1`. The programs print their predictions on the terminal.

## Geometry, sizing inputs and sign conventions

Disk centres are the eight signed combinations of ±145 mm in body forward, left, up (FLU). Motors share each corner of the plan view in upper/lower pairs. M1–2 occupy (+,+), M3–4 (−,+), M5–6 (−,−), M7–8 (+,−). The published cube directions are reordered to match this aircraft. The upper motors turn CW and the lower ones CCW for positive thrust when viewed from the positive axis tip toward the disk. This four-per-hand choice changes the reaction torque relative to the PX4 reference configuration. In the mixed-sign variant M1/2/5/6 have a positive upward component. M3/4/7/8 have a positive downward component. Confirm every label, airframe arrow, mounting side and rotation direction at the fixture. [Brescianini and D’Andrea, cube design equations 9–10](https://ethz.ch/content/dam/ethz/special-interest/mavt/dynamic-systems-n-control/idsc-dam/People/bdario/brescianini_dandrea_omnidirectional_aerial_vehicle.pdf) · [PX4 v1.16 omnicopter reference map](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/ROMFS/px4fmu_common/init.d-posix/airframes/10019_gazebo-classic_omnicopter)

The six-by-eight effectiveness matrix has one column per motor. Its first three entries are the positive unit thrust axis. The last three are the cross product of the disk position with that axis plus the signed reaction-torque arm times the axis. Measure the centre of mass with its flight battery and cage installed and use positions relative to that point. For sizing, we use 0.01493 m for the drag arm from the original motor table’s 0.13 N m divided by 8.708 N. The same ratio in reverse is an assumption.

At 16 V, the published T1045/AIR2216-KV880 75% point is 888 g-force, 9.5 A and 8,545 rpm. We use this illustrative 8.708 N bound for the comparisons below. The original prop specification gives an optimum 6,000–7,000 rpm and a 1.2 kg-force (11.77 N) thrust limit. The full-throttle table entry exceeds that limit. Obtain a verified maximum continuous speed and load rating for the exact prop/adapter. The original T1045 table provides forward data only. A symmetric/reversible propeller is a separate part with its own limits, thrust curve and retention requirement. All-eight electrical current, battery voltage under load, cage interference and temperature can reduce available thrust. [Original T-Motor datasheet, page 8](https://media.digikey.com/pdf/Data%20Sheets/Seeed%20Technology/108990080_Web.pdf)

## What the two cube configurations can hold

Each maximum below assumes zero moment, identical motors and sufficient electric power. The all-direction column is the maximum mass for static hover at every attitude with zero margin. The upright column is the maximum mass supported at the selected reference attitude. At either boundary some motors saturate.

| Cube geometry | Reverse / forward bound | Max force in **every** direction | All-attitude mass | Upright mass ceiling |
|---|---:|---:|---:|---:|
| Mixed signs, original one-way props | 0 | 14.22 N | 1.450 kg | 2.051 kg |
| Mixed signs, hypothetical signed drive | 0.70 | 24.18 N | 2.465 kg | 3.486 kg |
| Mixed signs, hypothetical symmetric drive | 1.00 | 28.44 N | 2.900 kg | 4.101 kg |
| All-up pods, original one-way props | 0 | 0 N | 0 kg | 4.101 kg |
| All-up pods, hypothetical signed drive | 0.70 | 19.91 N | 2.030 kg | 4.101 kg |

For a 2.8 kg aircraft and 25% gravity-force reserve the centred sphere must contain 34.32 N. The mixed-sign one-way case would require 21.02 N per motor. The mixed-sign ±10.51 N or +12.36/−8.65 N targets above apply to a reversible system. Mass scales the targets directly. The mixed-sign cube reaches the symmetric static ceiling at 2.900 kg with just 3.6% gravity-force reserve at 2.8 kg. Real control needs moment authority at the same time. A measured forward/reverse wrench map at the actual mass is essential for selecting this configuration.

The program intersects the eight thrust bounds with the three torque-balance equations, enumerates the vertices and takes the convex hull of their 3D force projections. The shortest distance from zero to a facet gives the radius above, covering oblique forces as well as the body axes. For these signed cube columns equal rotor thrust gives zero net wrench. Consequently asymmetric limits simply rescale the centred symmetric wrench set by (1 + reverse ratio)/2 for fixed forward capability. Changing any positive-axis signs changes the centre of that set under asymmetric bounds. A centred convex symmetric set contains at least as large an origin-centred force ball as any translation of itself, so the selected signs maximize this particular all-direction criterion over axis reversals at fixed drag-arm signs. For symmetric actuators the sign choice does not affect the static attainable wrench set. The model omits reversal transit, rotor-speed deadbands, direction-dependent torque and shared pack-current constraints.

## Eight identical reversible APC propellers

APC identifies LP11055R-RH as a 3D reversible propeller. Its 0.40 inch (10.16 mm) hub and 1/4 inch bore require a real adapter and positive retention in both directions. Verify the assembled blade-plane offset on the M6 shaft and verify rotor clearance with the **actual** diameter and axial sweep. No matched LH part or qualified AIR2216 clamp has been confirmed. `--spin all-cw` and `--spin all-ccw` model the two possible physical rotation conventions. Select the matching sign after measuring rotation viewed from the positive thrust tip and confirming force and torque on a fixture. Pass the same option to the numerical demo and `--px4-geometry` export. Each option changes the sign of all eight rotor reaction terms and PX4 KM values. [APC 11×5.5R-RH](https://www.apcprop.com/product/11x5-5r-rh/) · [APC propeller nomenclature](https://www.apcprop.com/wp-content/uploads/2023/05/APC-Propeller-Nomenclature.pdf)

All entries below use the primary mixed-axis mount, **2.6 kg** all-up mass and exactly zero moment. The required sustained force includes a 25% gravity-force reserve. The ceiling column uses a common 8.708 N positive bound to isolate geometry and handedness. This 16 V T1045 benchmark has never been measured on the 11-inch APC assembly. The torque-to-thrust assumption also comes from the T1045 point.

| Positive spin when viewed along the positive thrust axis toward the motor | Reverse / forward | Required forward / reverse magnitudes per motor | Worst-direction force at 8.708 N forward | All-attitude mass ceiling |
|---|---:|---:|---:|---:|
| Four CW + four CCW | 1.00 | 9.76 / 9.76 N | 28.44 N | 2.900 kg |
| Four CW + four CCW | 0.70 | 11.48 / 8.04 N | 24.18 N | 2.465 kg |
| All CW or all CCW | 1.00 | 10.06 / 10.06 N | 27.59 N | 2.813 kg |
| All CW or all CCW | 0.70 | 11.84 / 8.29 N | 23.45 N | 2.391 kg |

The two uniform-hand options have mirrored force polytopes and equal worst-direction radii. Their responses to a particular six-axis request can differ. At 2.6 kg, the numerical pose example retained 0.998 N minimum rotor headroom with all-CW and 0.706 N with all-CCW at the illustrative +8.708/−6.096 N bounds. This example is a small near-upright movement within the envelope. Testing a real propeller requires both signs of thrust and torque, loaded voltage, shaft retention, reversal dead time, restart, RPM, current and winding/ESC temperature. If measured reverse Q/T differs from forward, replace the shared signed coefficient with direction-specific effectiveness before using the result for flight.

## Control headroom at 2.8 kg

With the mixed-sign 70% reverse example, level trim is **+7.251 N** on M1/2/5/6 and **−4.639 N** on M3/4/7/8. The smallest common change before encountering a motor bound is 1.457 N. The same mass cannot hover upright in that mount configuration with forward thrust alone. With the four pods turned over, level trim is +5.945 N on every motor under forward-only operation.

| Change from upright trim, other five components held fixed | Mixed signs, 70% reverse | All-up, forward only |
|---|---:|---:|
| X or Y force | ±7.771 N | ±14.722 N |
| Z force | −61.647 … +6.730 N | −27.459 … +12.763 N |
| Roll or pitch moment | ±1.959 N m | ±3.547 N m |
| Yaw moment | ±1.791 N m | ±3.396 N m |

The negative Z values are changes from the initial +27.459 N hover force. The extrema use different motor allocations. The software solves a bounded linear program for any requested simultaneous wrench and maximizes common distance to the motor limits. For the 2.8 kg example, the near-hover bridge’s 6° tilt and 0.75 m/s² acceleration bounds leave only 0.736 N to the nearest possible force-polytope face in the mixed configuration, even at zero moment. The upright configuration leaves 5.002 N. At 3.4 kg the mixed configuration cannot support every command within those same bounds. Stock PX4 uses a different allocation algorithm. Compare logged actuator requests and residuals against the offline study before interpreting these maxima as attainable with PX4.

## Closed-loop model

`pose_demo.py` starts in level hover and accepts an independent body orientation and world-frame position change. It integrates rigid-body translation and rotation at 100 Hz with diagonal inertia (0.095, 0.095, 0.160) kg m², a first-order 80 ms thrust lag, gravity and a bounded allocator. Inertia and lag are placeholders. The example commands (+0.25,+0.10,+0.15) m and (5,−3,8)°. With either cube geometry the ideal matched model ended its 6 s run within 0.1 mm and 0.001° of the target. Smallest per-rotor command margin was 0.571 N on the mixed cube and 1.877 N on the all-up cube. Any infeasible step ends the simulation with its first time of occurrence. The operator bridge uses separate conservative pose limits for near-hover SITL/propeller-removed tests. The numerical example verifies geometry and control signs under ideal feedback. Rotor reversal, loss of synchronization, flexible structure, electrical current ceilings and measured estimator latency remain physical integration questions.

### Full inversion and inverted translation

Run a time-varying attitude test using eight equally handed propellers, an all-up mass of 2.9 kg and **hypothetical** sustained per-rotor limits of +13.5/−9.45 N. The commanded roll moves continuously from upright to inverted over 8.1 s with a quintic angle profile, zero initial/final angular rate and zero initial/final angular acceleration. Position remains commanded at the origin through 9.0 s. The vehicle then moves by (+0.25,+0.10,+0.15) m over 3.6 s while commanded inverted, and holds until 18 s. The simulation uses angular-rate/acceleration and translational-velocity/acceleration feedforward for this moving reference.

```sh
python3 control/pose_demo.py --trajectory invert --mass 2.9 --forward 13.5 --reverse-ratio 0.7 --spin all-cw
```

| Measured tilt checkpoint | First crossing | Distance from original hover point | Rotor command headroom |
|---|---:|---:|---:|
| 45° | 2.92 s | 0.090 m | 3.357 N |
| 90° | 4.05 s | 0.149 m | 2.925 N |
| 135° | 5.19 s | 0.169 m | 3.273 N |
| 175° | 6.87 s | 0.112 m | 4.616 N |

The maximum position drift while holding the origin was **0.1692 m** with the assumed 80 ms thrust lag. All eight motor thrusts crossed zero once. The minimum command-to-limit margin over the full manoeuvre was **2.915 N**. Final position and attitude errors were below 0.00001 m and 0.00001° in the matched model. Substituting the lower reference force (+8.708/−6.096 N) while retaining mass, motion and handedness caused the solver to reject the command at **1.62 s and 10.39° actual tilt**. The simulated actuator changes continuously through zero. Actual sensorless commutation, reversal time, blade bending, nut retention, voltage sag and heating require direct tests. This manoeuvre runs offline; the Pi bridge retains its separate near-hover integration limits.

## Pixhawk integration contract

1. Use the laptop for operator input and QGroundControl telemetry. The Pi 5 runs the position loop against an onboard local state estimate, on a wired telemetry UART to the Pixhawk. The laptop can command a local pose with six independent components. Use the RadioLink AT9S Pro with a confirmed compatible receiver, bound and mapped to the original Pixhawk 4 RC input, for pilot override independent of the Pi. Confirm the receiver model, output mode, switch assignments and loss behavior on the bench. For indoor position control, supply measured external odometry (e.g. calibrated motion capture), align frames, timestamps and covariance, and confirm estimator validity. The proposed local demo assumes that state is available. [PX4 external position estimation](https://docs.px4.io/v1.16/en/ros/external_position_estimation)
2. For the pinned PX4 v1.16.0 path, use a matching `px4_msgs` release, uXRCE-DDS serial client on the Pixhawk and Micro XRCE-DDS Agent on the Pi. Use `OffboardControlMode.attitude=true` with higher-priority fields false, and publish `VehicleAttitudeSetpoint.q_d` (Hamilton w,x,y,z, body FRD to world NED) and `thrust_body[3]` (normalized FRD). A proposed 50 Hz rate provides headroom above the documented 2 Hz Offboard health requirement. Transform an FLU body vector to FRD by keeping X and negating Y and Z. Also convert the world basis when forming an attitude quaternion. The Pi expresses the desired world force in the **measured current** body frame and converts newtons to normalized units using the measured propulsion model and the selected PX4 mixer scaling. New angular orientation comes from the operator’s attitude setpoint. [PX4 Offboard setpoint API](https://docs.px4.io/v1.16/en/flight_modes/offboard) · [DDS topic map for v1.16.0](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/uxrce_dds_client/dds_topics.yaml)
3. Keep PX4 attitude and rate controllers on the Pixhawk. Both accept the body-thrust vector along this path. Use the original Pixhawk 4 target `px4_fmu-v5_default`. Start the SITL geometry review with a generic multicopter base, `CA_AIRFRAME=7` (Motors 6DOF), `CA_ROTOR_COUNT=8`, and the FRD PX/PY/PZ, AX/AY/AZ and KM entries printed by `--motor-map`. Equal relative CT coefficients are an initial model. `CA_METHOD=0` selects pseudoinverse with clipping for comparison. Use `CA_R_REV=0` for the forward-only `cube-upright` propeller commissioning variant. A fully proven signed cube drive would use mask 255 to mark all eight reversible. In any future signed build, mapping each motor through zero, restart behavior and allocation saturation must be characterized. Mode 7 calls a zero-thrust motor-stop helper. Check it through deadband and reversal in the pinned output driver. [Allocation parameters](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/control_allocator/module.yaml) · [Mode 7 implementation](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessUUV.cpp) · [Rotor force/moment convention](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessRotors.cpp) · [Attitude loop](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/mc_att_control/mc_att_control_main.cpp) · [Rate loop](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/mc_rate_control/MulticopterRateControl.cpp)
4. Assign Motor 1–8 to the original **Pixhawk 4** FMU PWM OUT channels 1–8. On its 10-pin connector the eight 3.3 V signals occupy pins 2 through 9. Pin 10 provides signal ground. Leave pin 1 (VDD_SERVO) open for these externally powered stages. Feed the flight controller through POWER1. Confirm the connector face, wire order, repetition rate, endpoints and disarm state with all motor phases unplugged. Scope every input during boot, pilot disable and loss of the Pi. A conventional low pulse may command full reverse in a centred mode, so set the output-driver disarmed and failsafe values only after verifying what the exact ESC firmware does at no pulse, low, neutral and high. [Holybro Pixhawk 4 connector pinouts, pages 1–4](https://cdn.shopify.com/s/files/1/0604/5905/7341/files/Pixhawk4-Pinouts.pdf) · [PX4 Pixhawk 4 build target and power requirements](https://docs.px4.io/v1.16/en/flight_controller/pixhawk4) · [PX4 PWM outputs](https://docs.px4.io/v1.16/en/peripherals/pwm_escs_and_servo)
5. Enforce command and pose-estimate freshness on the Pi. Laptop loss can leave the Pi heartbeat running, so explicitly detect it and initiate the validated bounded fallback. Pixhawk independently detects loss of the Pi Offboard stream through `COM_OF_LOSS_T` and `COM_OBL_RC_ACT`. Validate a transition to upright stabilized flight/controlled landing for the permitted attitude and localization envelope. Indoors, the fallback cannot depend on GPS return. Link loss, localization loss, reboot, disagreement between measured and commanded thrust, and pilot override require closed-loop testing. Retain PX4 arming and failure detection. [PX4 Offboard loss parameters](https://docs.px4.io/v1.16/en/flight_modes/offboard) · [PX4 failsafe simulation](https://docs.px4.io/v1.16/en/config/safety_simulation)

Release to restrained testing requires the exact board pin map, programmable output limits, calibration against measured thrust versus PWM and battery voltage, timestamp/frame verification, and successful SITL and hardware-in-the-loop results with the final mass, inertia and motor lag. The included code exercises only the mathematical model. Flight firmware, a validated Pixhawk parameter set and measured control gains remain open.
