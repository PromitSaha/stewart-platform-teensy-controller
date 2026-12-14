# WT901 standalone Teensy 4.1 test

This test reads a **TTL-UART WT901** on Teensy `Serial5` and sends validated
orientation data to a desktop GUI. It does not include, initialize, or command
any Stewart-platform actuators.

The same non-blocking reader is also integrated into the main actuator
firmware under `teensy_motion_controller/src/IMU/`. When using one Teensy for
both functions, upload:

```text
teensy_motion_controller/teensy_motion_controller.ino
```

Do not upload this standalone test sketch for combined operation.

USB Serial is still one device. The WT901 GUI and the inverse-kinematics
program must not independently open `/dev/teensy-motion` at the same time.
For complete combined operation, the desktop process that owns this port must
route actuator commands and consume/forward the `WT901,...` telemetry. The
firmware-side merge does not make one serial device safe for two readers.

## Confirm the sensor interface first

The direct wiring below is only for a WT901 labeled **TTL**, **UART TTL**, or
**TTL/IIC**. Do not connect an RS-232 or RS-485 model directly:

- RS-232 requires a MAX3232-compatible level converter.
- RS-485 requires an RS-485 transceiver.

The WT901 TTL documentation specifies a 3.3-5V supply. Powering the TTL module
from Teensy 3.3V keeps the interface compatible with Teensy's 3.3V-only inputs.
If the exact sensor model has different power requirements, follow its label
and use a proper 3.3V UART level shifter.

## Wiring

The existing firmware uses pins 1-12 for motor PWM and pins 14-19 for actuator
potentiometers. Teensy `Serial5` leaves those pins untouched.

| WT901 TTL pin | Teensy 4.1 | Notes |
|---|---:|---|
| VCC | 3.3V | Use only for the TTL module rated for 3.3V supply |
| GND | GND | Common ground is mandatory |
| TX | Pin 21 (`RX5`) | Sensor output to Teensy input |
| RX | Pin 20 (`TX5`) | Teensy output to sensor input |

Teensy 4.1 GPIO is not 5V tolerant. Verify the voltage on WT901 TX does not
exceed 3.3V before connecting it to pin 21.

## Protocol and output

The parser follows the WIT standard protocol:

- Binary frame header: `0x55`
- Frame size: 11 bytes
- Angle frame type: `0x53`
- Checksum: low 8 bits of the sum of bytes 0 through 9
- Signed little-endian angle values
- Degrees: `raw / 32768 * 180`

The parser is non-blocking. It discards noise, validates every checksum, and
searches for the next `0x55` after a damaged frame. It probes common sensor
baud rates until valid angle frames arrive.

Valid orientation output is capped at 50 Hz:

```text
WT901,12345,1.250,-2.500,90.000,LIVE,115200,4321,0
```

Fields are:

```text
type,teensy_ms,roll_deg,pitch_deg,yaw_deg,status,sensor_baud,valid_frames,checksum_errors
```

Health output is sent four times per second:

```text
WT901_STATUS,12345,LIVE,12,115200,4321,0
WT901_STATUS,12345,SEARCHING,-1,9600,0,0
WT901_STATUS,12345,STALE,450,115200,4321,2
```

## Upload

Open `wt901_test.ino` in Arduino IDE, select **Teensy 4.1**, and upload it.
This standalone sketch is separate from `teensy_motion_controller`.

Close Arduino Serial Monitor before opening the GUI. Only one desktop program
should read the Teensy USB serial port at a time.

## GUI setup and run

On Ubuntu, install Tk if it is not already available:

```bash
sudo apt install python3-tk
```

Install the Python dependency:

```bash
/usr/bin/python3 -m pip install -r tools/wt901_requirements.txt
```

Run the GUI:

```bash
source /opt/ros/humble/setup.bash
# Source the workspace containing the inverse-kinematics node if required:
# source /path/to/ik_ws/install/setup.bash
/usr/bin/python3 tools/wt901_gui.py
```

Use Ubuntu's `/usr/bin/python3` for ROS 2 Humble. In particular, do not launch
this feature with the current Conda Python 3.13 environment: the installed
Humble `rclpy` extension is built for Ubuntu's Python 3.10.

Select `/dev/teensy-motion` or the current `/dev/ttyACM*` port and press
**Connect**.

## Rotation convention and mounting

The GUI uses a right-handed platform coordinate system:

- `+X`: platform forward
- `+Y`: platform left
- `+Z`: platform up
- Roll: rotation about X
- Pitch: rotation about Y
- Yaw: rotation about Z
- Euler composition: Z-Y-X (yaw, pitch, roll)

The yellow point marks platform forward. If the sensor axes do not align with
the platform, enter the fixed sensor-to-platform roll, pitch, and yaw mounting
rotation and click **Apply Mount**. Common square mounting changes are usually
multiples of 90 degrees.

**Set Reference** makes the current orientation the GUI's relative zero using
quaternion composition. It does not recalibrate or write settings to the
WT901. **Reset Reference** returns to the absolute sensor orientation after
the mounting transform.

## IMU pose-control test

The GUI can publish compensation poses directly to `/desired_pose` as
`geometry_msgs/msg/Pose`. ROS imports are lazy, so ordinary IMU monitoring
still works when ROS has not been sourced. Pose control is deliberately
disabled at startup.

The commanded orientation is the quaternion inverse of the reference-relative
IMU orientation. For example, a measured `+8°` pitch requests approximately
`-8°` pitch. The command keeps X and Y translation at zero and uses the height
shown in the GUI (default `0.10 m`). Roll and pitch are limited to `±10°` by
default, yaw compensation is disabled by default, updates are limited to 5 Hz,
and changes smaller than 5° are not published. All of these test values are
visible in the GUI.

Safe test sequence:

1. Stop `ball_yaw_gesture_control.py` and every other `/desired_pose` publisher.
2. Start the existing inverse-kinematics and actuator-control applications.
3. Connect the GUI and verify that sensor status remains `LIVE`.
4. Put the loose IMU in its neutral orientation and click **Set Reference**.
5. Keep an actuator `STOP` command immediately available.
6. Click **Enable Control** and confirm the safety prompt.
7. Tilt the IMU only a few degrees and confirm that the requested platform
   roll/pitch shown in the GUI has the opposite sign.
8. Click **Disable** before stopping any downstream application.

If IMU telemetry becomes stale or the serial connection closes, publishing is
disabled immediately. The GUI intentionally does not publish a neutral pose on
disable, because an automatic return could itself be unsafe. This is an
open-loop orientation compensation experiment: the loose IMU is not yet
measuring the platform response, and it is not PID stabilization.

## Short test procedure

1. Place the WT901 stationary and connect the GUI.
2. Confirm `LIVE`, increasing valid-frame count, and a stable checksum-error
   count.
3. Leave it stationary for one minute and note roll, pitch, and yaw stability.
4. Press **Set Reference**.
5. Manually roll the sensor/platform and confirm rotation about displayed X.
6. Manually pitch it and confirm rotation about displayed Y.
7. Rotate it about vertical Z and confirm the yellow forward marker shows yaw.
8. Return it to the starting orientation and verify values return near zero.
9. Disconnect and reconnect in the GUI; verify `DISCONNECTED`, `SENSOR SEARCH`,
   then `LIVE` are clearly shown.
10. Optionally record the test with **Start CSV**.

## Interpreting problems

- Changing valid-frame count with stable checksum errors means communication
  is healthy.
- Rising checksum errors indicate baud mismatch, electrical noise, incorrect
  voltage levels, loose wiring, or missing common ground.
- `STALE` with no new frames is a communication/configuration problem, not
  magnetic interference.
- Stable roll/pitch but slowly changing yaw can be gyro drift.
- Yaw changes when a magnet, steel tool, motor, or high-current cable moves
  nearby indicate magnetic interference. Communication remains `LIVE` and
  checksum counts remain healthy in this case.
- If axes are exchanged or reversed but packets remain healthy, correct the
  mounting transform rather than changing UART parsing.

## References

- WIT standard protocol:
  https://wit-motion.gitbook.io/witmotion-sdk/wit-standard-protocol/wit-standard-communication-protocol
- WT901 product specifications:
  https://wit-motion.com/index.php/Module/84.html
- Teensy hardware UART documentation:
  https://www.pjrc.com/teensy/td_uart.html
- Teensy 4.1 pinout and 3.3V-only GPIO warning:
  https://www.pjrc.com/teensy/card11b_rev4_web.pdf
