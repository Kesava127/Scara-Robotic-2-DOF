# Five-Bar SCARA Robot with Joystick Control

A two-axis, five-bar parallel robot controller. A PC reads a Cosmic Byte Ares
game controller with Python and sends Cartesian joystick commands to an Arduino
over USB serial. The Arduino runs the five-bar inverse kinematics and generates
step pulses for the two motors.

> **Project status:** This repository contains the controller implementation
> and a desktop simulator. Compile the Arduino sketch and verify the mechanism,
> directions, and limits on your hardware before relying on motion. The code
> has not been physically validated as part of this README update.

## Hardware configuration

The firmware targets an **MKS Gen_L V1.0** (RAMPS 1.4-compatible) with an
Arduino Mega 2560 and plug-in DRV8825 modules in the board's X and Y driver
sockets. It is configured for the existing five-bar linkage:

- Link lengths: `l1`–`l4` = 100 mm; base spacing `l5` = 50 mm.
- Software reference: X = 50 mm, Y = 100 mm.
- Step conversion: 17.777777778 steps per degree for 1.8 degree motors at 1/32 microstepping.
- MKS Gen_L X driver: STEP D54, DIR D55, ENABLE D38 (active LOW).
- MKS Gen_L Y driver: STEP D60, DIR D61, ENABLE D56 (active LOW).
- Motor inversion flags default to `false`.

### Set DRV8825 microstepping to 1/32

The firmware's steps-per-degree value assumes 1/32 microstepping. Set the
hardware jumpers beneath **both** the X and Y driver sockets to:

| Jumper | State | DRV8825 mode pin |
| --- | --- | --- |
| M1 | Fitted / High | MODE0 |
| M2 | Removed / Low | MODE1 |
| M3 | Fitted / High | MODE2 |

This is the DRV8825 1/32 row in the MKS Gen_L documentation. Jumper names
and orientation are board-specific; use the M1/M2/M3 labels and manual when
placing the caps. **Switch off and disconnect board power before installing
or removing driver modules or microstep jumpers. Never insert or remove a
driver while the board is powered.** Check the DRV8825 module orientation,
motor coil wiring, and current limit before connecting the motors.

There are no homing switches in this setup. The coordinates are software
referenced, not measured. Before enabling motor power, manually align the real
mechanism with the stated software reference. Power cycling or resetting the
Arduino does not home the robot.

## Install and run

### 1. Upload the Arduino sketch

Open `firmware/robot_controller/robot_controller.ino` in Arduino IDE, select **Arduino
Mega or Mega 2560** and the correct port, and upload. The firmware uses 115200 baud. Close Arduino IDE's
Serial Monitor and Serial Plotter before starting the Python program; only one
application can use the Arduino serial port at a time.

### 2. Install the Python dependencies

From the repository folder, run:

```powershell
py -3 -m pip install -r host/requirements.txt
```

`pygame-ce` provides the `pygame` module used by the script and has prebuilt
Windows wheels for recent Python versions. You can use another Python version
if compatible wheels are available for your system.

### 3. Start the controller

The current script default is COM9 at 115200 baud. Change `DEFAULT_PORT` near
the top of `host/controller.py` if Windows assigned a different port, or pass it on
the command line:

```powershell
py -3 host/controller.py --port COM9 --baud 115200
```

The script waits two seconds after opening serial because many Arduino boards
reset when the port opens. It then enables the driver and starts sending input.
Press Ctrl+C to send `STOP` and exit. If opening the port fails, close other
serial tools, check the port name in Device Manager, and reconnect the USB cable.

## Controls and configuration

- Move the **left stick** to command Cartesian XY velocity.
- Left/right changes X; up/down changes Y. Axis inversion can be changed in
  `host/controller.py` if the physical mapping is reversed.
- The **Y** button raises the host speed setting by 5 mm/s per press; **A**
  lowers it by 5 mm/s per press. The setting starts at 20 mm/s and is limited by
  the host to 2–60 mm/s, matching the Arduino `MAX_SPEED` ceiling.
- Releasing the stick requests zero velocity; firmware applies acceleration
  limiting as it slows down.

Configuration is near the top of `host/controller.py`: serial port and baud rate,
axis indices, inversion, button numbers, dead zone, response curve, speed range,
and update rate. Firmware motion settings, including maximum Cartesian speed,
acceleration, joint step rate, software workspace bounds, and communication
timeout, are near the top of `firmware/robot_controller/robot_controller.ino`.

Controller mappings vary by mode and operating system. To inspect raw axes and
button indices without opening serial or sending motion commands, run:

```powershell
py -3 host/controller.py --diagnostic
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

The firmware uses the five-bar inverse-kinematics equations and the
configured assembly branch. Incremental trajectory updates and coordinated
step pulses allow the serial parser to keep running during motion. Proposed Cartesian positions
are bounded by software limits and checked against inverse kinematics before
the position state is accepted.

When changing from 1/16 to 1/32 microstepping, firmware step counts per degree
double. The microstep jumper setting and `STEPS_PER_DEGREE` must agree for the
reported software position and motor commands to correspond. Microstepping
changes commanded resolution; it does not guarantee the same increase in
mechanical accuracy.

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

See [MIT License](../LICENSE) for the project license. Third-party dependencies
retain their respective licenses.
