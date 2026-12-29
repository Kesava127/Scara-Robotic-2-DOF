# Five-Bar SCARA Simulator

Native Windows desktop simulator written in C++17 using Win32 and GDI. The
three-dimensional view uses projected solid links, a ground grid and an
orbitable camera. No browser, Arduino, gamepad or graphics library is required.

## Run

Open `build/scara_simulator.exe` if it has already been built. To rebuild, use a
MinGW-w64 installation with `g++` on PATH and run from this folder:

```powershell
.\build.ps1 -Test
.\build\scara_simulator.exe
```

The build links the C++ runtime statically. The simulator requires Windows.
The test option also compiles and runs the kinematics checks.

The source is in `src/`, the kinematics header is in `include/`, and the
standalone checks are in `tests/`. Build outputs go in the ignored `build/`
directory.

## Controls

| Input | Action |
| --- | --- |
| Left click on the ground | Move to a reachable target |
| WASD or arrow keys | Move in robot X/Y coordinates |
| Right mouse drag | Orbit the view |
| Mouse wheel | Zoom |
| Space | Pause or resume |
| H | Reset to the firmware home position |
| 1 / 2 / 3 | Circle / line / rectangle demo |
| Escape | Stop the demo or target movement |

The side panel provides the same controls for demos, speed and pause, plus
grid and trail toggles. Select **30s IK explainer** for the guided animation.
Pause or click the bottom timeline to inspect any point in the sequence.
Select **Exit explainer** to return home.

## Model

Coordinates follow `firmware/robot_controller/robot_controller.ino`. The base motors
are at (0, 0) and (50, 0) mm, all four links are 100 mm, and home is (50, 100)
mm. The inverse-kinematics equations use the firmware assembly branch. The
simulation uses the firmware workspace bounds, 60 mm/s speed ceiling,
120 mm/s² acceleration, 1/32 microstep conversion and approximate step-rate
limiting. The displayed end effector is reconstructed from the simulated
joint steps. Guided playback uses direct IK poses for deterministic scrubbing.

The simulator is a software visualization. It does not model collisions,
torque, missed steps, motor electronics or physical homing, and it never
connects to or commands the real robot. The workspace rectangle is a software
bound; some points inside it are unreachable.
