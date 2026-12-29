# Five-Bar SCARA Robot

A two-axis parallel robot project with Arduino Mega firmware, a Python
gamepad controller and a native C++ desktop simulator.

## Project layout

| Folder | Contents |
| --- | --- |
| [firmware](firmware/robot_controller/robot_controller.ino) | Arduino sketch for inverse kinematics and coordinated step generation |
| [host](host/controller.py) | Python gamepad-to-serial controller and dependencies |
| [simulator](simulator/README.md) | C++17 Windows simulator, build script and tests |
| [docs](docs/controller-guide.md) | Hardware setup, controls, serial protocol and troubleshooting |
| [docs/assets](docs/assets/markers_1-9_A4_35mm.pdf) | Printable marker sheet |

## Get started

### Simulate on Windows

Install a MinGW-w64 toolchain with `g++` on PATH, then run from the repository
root.

```powershell
.\simulator\build.ps1 -Test
.\simulator\build\scara_simulator.exe
```

See the [simulator guide](simulator/README.md) for controls and guided demos.
The simulator runs without a connected robot.

### Run host tests

The host tests use mocked gamepad and serial interfaces.

```powershell
py -3 -m unittest discover -s host/tests -v
```

### Run the physical controller

1. Read the [controller guide](docs/controller-guide.md), including the hardware
   setup and motion safety notes.
2. Upload `firmware/robot_controller/robot_controller.ino` to the Arduino Mega.
3. Install the Python dependencies and select the correct serial port.

```powershell
py -3 -m pip install -r host/requirements.txt
py -3 host/controller.py --diagnostic
py -3 host/controller.py --port COM9 --baud 115200
```

Diagnostic mode checks the gamepad without opening the serial port. The final
command enables the physical drivers. Manually align the mechanism at the
software reference position (50, 100) mm before running it. There is no
automatic homing.

## License

Project code and documentation use the [MIT License](LICENSE).
