# Five-Bar SCARA Robot with Joystick Control

A two-axis, five-bar parallel robot controller. A PC reads a Cosmic Byte Ares
game controller with Python and sends Cartesian joystick commands to an Arduino
over USB serial. The Arduino runs the five-bar inverse kinematics and generates
step pulses for the two motors.

> **Project status:** This repository contains the controller implementation
> and a project report. Compile the Arduino sketch and verify the mechanism,
> directions, and limits on your hardware before relying on motion. The code
> has not been physically validated as part of this README update.

## Repository contents

| Path | Purpose |
| --- | --- |
| `controller.py` | Reads the gamepad and sends joystick commands over serial. |
| `robot_controller/robot_controller.ino` | Arduino firmware for IK, workspace checking, and coordinated step generation. |
| `requirements.txt` | Python package requirements (`pygame-ce` and `pyserial`). |
| `Five-Bar_SCARA_Robotic_Arm_Report.docx` | Project report. |

## Hardware configuration

The firmware is configured for the existing five-bar linkage:

- Link lengths: `l1`–`l4` = 100 mm; base spacing `l5` = 50 mm.
- Software reference: X = 50 mm, Y = 100 mm.
- Step conversion: 8.888888889 steps per degree.
- CNC Shield V3: enable D8 (active LOW), left direction/step D5/D2, right direction/step D6/D3. Z pins D7/D4 are configured but unused for XY motion.
- Motor inversion flags default to `false`.

There are no homing switches in this setup. The coordinates are software
referenced, not measured. Before enabling motor power, manually align the real
mechanism with the stated software reference. Power cycling or resetting the
Arduino does not home the robot.

## Install and run

### 1. Upload the Arduino sketch

Open `robot_controller/robot_controller.ino` in Arduino IDE, select the correct
board and port, and upload. The firmware uses 115200 baud. Close Arduino IDE's
Serial Monitor and Serial Plotter before starting the Python program; only one
application can use the Arduino serial port at a time.

### 2. Install the Python dependencies

From the repository folder, run:

```powershell
py -3.14 -m pip install -r requirements.txt
```

`pygame-ce` provides the `pygame` module used by the script and has prebuilt
Windows wheels for recent Python versions. You can use another Python version
if compatible wheels are available for your system.

### 3. Start the controller

The current script default is COM9 at 115200 baud. Change `DEFAULT_PORT` near
the top of `controller.py` if Windows assigned a different port, or pass it on
the command line:

```powershell
py -3.14 controller.py --port COM9 --baud 115200
```

The script waits two seconds after opening serial because many Arduino boards
reset when the port opens. It then enables the driver and starts sending input.
Press Ctrl+C to send `STOP` and exit. If opening the port fails, close other
serial tools, check the port name in Device Manager, and reconnect the USB cable.

## Controls and configuration

- Move the **left stick** to command Cartesian XY velocity.
- Left/right changes X; up/down changes Y. Axis inversion can be changed in
  `controller.py` if the physical mapping is reversed.
- The **Y** button raises the host speed setting by 5 mm/s per press; **A**
  lowers it by 5 mm/s per press. The setting starts at 20 mm/s and is limited by
  the host to 2–63 mm/s. Arduino `MAX_SPEED` is 60 mm/s, so the effective
  maximum remains 60 mm/s.
- Releasing the stick requests zero velocity; firmware applies acceleration
  limiting as it slows down.

Configuration is near the top of `controller.py`: serial port and baud rate,
axis indices, inversion, button numbers, dead zone, response curve, speed range,
and update rate. Firmware motion settings, including maximum Cartesian speed,
acceleration, joint step rate, software workspace bounds, and communication
timeout, are near the top of `robot_controller/robot_controller.ino`.

Controller mappings vary by mode and operating system. To inspect raw axes and
button indices without opening serial or sending motion commands, run:

```powershell
py -3.14 controller.py --diagnostic
```

Move each stick axis and press buttons, then update the configuration values
to match the reported indices.

## Serial commands

The protocol is newline-terminated ASCII at 115200 baud:

| Command | Meaning |
| --- | --- |
| `JOY,x,y` | Set normalized X/Y joystick input; each value must be finite and in [-1, 1]. |
| `STOP` | Request a controlled slowdown. |
| `DISABLE` | Clear the current step target and disable the motor drivers. |
| `ENABLE` | Enable the drivers; new joystick input is required to move. |
| `STATUS` | Report software position, velocity, and enable state. |

The Arduino parser rejects malformed or out-of-range joystick values and uses
a bounded input buffer. If valid joystick updates stop for 250 ms, firmware
ramps the requested velocity to zero. Python sends updates at 60 Hz and does
not wait for a serial response on every update.

## Motion and safety notes

The firmware preserves the five-bar inverse-kinematics equations and the
original assembly branch. It replaces the old blocking whole-move stepping
loop with incremental trajectory updates and coordinated step pulses, allowing
the serial parser to keep running during motion. Proposed Cartesian positions
are bounded by software limits and checked against inverse kinematics before
the position state is accepted.

The configured workspace rectangle is only a software guard. It does not
account for the frame, tools, wiring, or obstacles. The firmware also assumes
the motors start exactly at the software reference; without encoders or homing
switches it cannot detect missed steps or physical displacement.

For first tests, keep the mechanism clear of people and obstacles, use a low
driver current and conservative limits, verify each axis direction with a
small stick deflection, and keep the motor power disconnect within reach. Stop
and correct the inversion settings if movement is opposite to the intended
direction. Increase limits only after checking the actual machine's travel and
mechanical clearances.

## Troubleshooting

- **No controller detected:** Connect the Ares, check its operating mode, and
  confirm it appears in Windows game controller settings. Run diagnostic mode.
- **Serial port access denied or cannot be configured:** Close Arduino Serial
  Monitor/Plotter and other serial programs, then reconnect the Arduino. Confirm
  the port shown in Device Manager matches `DEFAULT_PORT` or `--port`.
- **Controller connects but motion is wrong:** Check diagnostic axis values,
  `AXIS_X`/`AXIS_Y`, inversion flags, face-button indices, and manual alignment.
- **No motion:** Confirm the firmware uploaded, the driver is powered and
  enabled, the correct COM port is selected, and the mechanism is at the
  software reference. `STATUS` can be sent from a serial terminal at 115200 baud.

## License

This project’s original code and documentation are licensed under the MIT
License. See [LICENSE](LICENSE) for the full text. Third-party dependencies
remain under their own licenses; see their respective project pages for details.
