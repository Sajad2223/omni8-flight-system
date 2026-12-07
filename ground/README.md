# Laptop commands and Pi 5 companion

The laptop sends an absolute local position and an independent attitude target. The Pi computes a gravity-compensated body-force request from the current pose. The Pixhawk retains attitude stabilization, angular-rate control, allocation, arming and flight-mode management. The bench program works on a laptop with Python 3.9 or later. The ROS 2 bridge targets PX4 v1.16 and is at the integration stage.

## Try the laptop link

Run the receiver on the Pi from the project root.

```sh
python3 ground/pose_link.py bench
```

Open a local port forward in a laptop terminal. Substitute the Pi's SSH account and hostname.

```sh
ssh -N -o ExitOnForwardFailure=yes -L 45678:127.0.0.1:45678 user@pi-host
```

In another laptop terminal, send a three-second request. The numbers are north, east, down in metres, then roll, pitch and yaw in degrees. The example represents a point 0.15 m above the local origin. Coordinates are absolute in the PX4 estimator frame. Align the tracking lab axes and verify the origin before interpreting them. To exercise both ends on the same computer, run the receiver and sender in separate terminals and omit SSH.

```sh
python3 ground/pose_link.py send --seconds 3 0.20 0 -0.15 3 0 5
```

The receiver should show the six values, then “No fresh pose”. It issues a new challenge at 20 Hz and bounds each response by the Pi's monotonic clock. A response expires 250 ms after the challenge was issued. Disconnecting ends the session. Only a process on the same host or an authenticated SSH forward can reach the loopback listener. SSH authenticates the operator. Python's challenge checks freshness. To stop sending early, press Ctrl-C on the laptop. This ends the request stream. An emergency stop uses the separate pilot link.

## Connect to PX4 on the bench

Use the photographed full-size Pixhawk 4 and its documented connector orientation. For a three-wire TELEM2 link, connect Pixhawk pin 2 (TX) to Pi header pin 10 (GPIO15/RX), Pixhawk pin 3 (RX) to Pi pin 8 (GPIO14/TX), and Pixhawk pin 6 (GND) to Pi physical pin 14 (GND). Populate these three signal conductors in the same 2×20 Pi harness as the regulated supply. Pi pins 6 and 9 carry the two power returns. Leave TELEM2 pins 1, 4 and 5 open and disable hardware flow control. Both boards draw power from their assigned regulator. Enable the Pi 5 UART0 GPIO overlay, disable the Linux serial console on that device, and identify the resulting device node. The Pi 5 default debug header is a different UART. [Holybro Pixhawk 4 pinouts](https://cdn.shopify.com/s/files/1/0604/5905/7341/files/Pixhawk4-Pinouts.pdf) · [Pi UART0 overlay](https://github.com/raspberrypi/firmware/blob/master/boot/overlays/README) · [Raspberry Pi serial configuration](https://www.raspberrypi.com/documentation/computers/configuration.html)

Use the ROS 2, px4_msgs and Micro XRCE-DDS Agent versions compatible with the **same** PX4 release. Follow the PX4 v1.16 installation guide for the companion OS. Select TELEM2 for UXRCE_DDS_CFG, free that port from its existing MAVLink assignment, and set matching baud rates on the two ends. Keep time synchronization enabled. For example, after verifying the Linux device and setting both endpoints to 921600 baud, start the agent in the sourced companion environment. For USB bench setup, keep QGroundControl on the separate Pixhawk USB port. A separate TELEM1 MAVLink radio or routed serial port can provide QGroundControl telemetry during untethered work. The laptop pose link itself uses onboard Wi-Fi. Keep the photographed RadioLink AT9S Pro as the independent pilot link. With a matching R9DS receiver in SBUS mode, route the SBUS signal to DSM/SBUS RC pin 2, 5 V to pin 1 and GND to pin 5. Confirm the installed receiver model and cable before mating. [RadioLink AT9S Pro manual](https://www.radiolink.com/en/at9spro_manual) [PX4 serial DDS setup](https://docs.px4.io/v1.16/en/middleware/uxrce_dds) · [ROS 2 and PX4](https://docs.px4.io/v1.16/en/ros2/user_guide)

```sh
MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600
ros2 topic list -t
```

Stop the plain bench receiver before starting the bridge. Start in **shadow** mode. The example force scales and mass below are fictitious and intended only for inspecting topic values. Each scale is newtons per unit of the normalized **allocator input** on one FRD axis. Obtain actual scales from the selected PX4 allocator implementation and thrust calibration, then validate them on a force fixture. A per-axis maximum from the actuator envelope does not give this scale.

```sh
python3 ground/px4_pose.py --mass 2.8 --force-per-unit 40 40 60
ros2 topic echo /omni/study/fmu/in/vehicle_attitude_setpoint
```

With a fresh pose, healthy estimator and synchronized status, the default output is under `/omni/study/`. The node uses the measured attitude to rotate world force into body FRD. The desired attitude uses Hamilton quaternions in WXYZ order. The integration build screens both requested and measured tilt against a 6° bench envelope. It checks estimator sample age and skew. A loss while active requires a confirmed exit from Offboard and a new operator session. The node requires valid position, velocity and heading even though PX4 attitude-mode Offboard itself can accept less information. The finite-duration operator tool is a bench client. It does not implement continuous piloting, trajectory generation, or an external-pose estimator. [PX4 attitude setpoint definition](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/msg/versioned/VehicleAttitudeSetpoint.msg) · [PX4 attitude control](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/mc_att_control/mc_att_control_main.cpp)

For SITL or propeller-off integration, adding `--fmu` publishes the Offboard heartbeat to PX4 while the request is healthy. The pilot selects Offboard separately. Attitude setpoints begin after Offboard confirmation. The node has no arming command. Exercise expiry, loss of Wi-Fi, Pi reset, stopped DDS, estimator dropout, estimator frame resets, and the independent RC override. Check both logged actuator demands and actual mode transitions. PX4 acts after its configured Offboard-loss timeout and action. Stopping the stream or pressing Ctrl-C on the laptop does not stop the motors. Choose and test the response for the enclosed test rig; a conventional PX4 landing strategy needs separate validation with this airframe. [PX4 Offboard operation](https://docs.px4.io/v1.16/en/flight_modes/offboard)

For indoor pose hold, the design assumes a rigid marker cluster tracked by an external optical system, such as an existing OptiTrack or Vicon lab. Mount markers on the rigid hub or a short mast, measure their transform to the flight controller and centre of mass, and verify visibility across the requested attitudes. Send timestamped pose/velocity/covariance using the PX4 external-vision interface, then verify EKF fusion and resets in logs. Commissioning this link requires the actual tracking system, room calibration and vehicle transform. [PX4 external pose integration](https://docs.px4.io/v1.16/en/ros/external_position_estimation)
