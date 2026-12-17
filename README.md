# RoboCup Vision Simulator

A 3D simulator for RoboCup Junior Soccer (Vision/Open league), up to 2 v 2. It renders a field
and robots with a catadioptric (mirror) omnidirectional camera, steps physics with Bullet, and
exposes robot control + sensor data to external Python programs over gRPC.

See [`ROADMAP.md`](ROADMAP.md) for what's implemented vs. still a stub, and
[`AGENTS.md`](AGENTS.md) for conventions to follow when changing the code (human or AI).

## Requirements

- macOS with [Homebrew](https://brew.sh/) (Linux should work via the `find_package` calls in
  CMake, but is untested — see [`ROADMAP.md`](ROADMAP.md))
- CMake 3.20+, a C++17 compiler
- Dependencies: SDL2, OpenGL, Bullet Physics, gRPC, Protobuf (installed by `setup.sh`)

## Setup (first time, or after pulling on a new machine)

```bash
bash simulator/setup.sh
```

This installs missing Homebrew packages (`cmake sdl2 grpc protobuf bullet`), writes
`run_simulator.sh` in the repo root, and builds the project. Safe to re-run any time.

## Build only

```bash
bash simulator/build.sh
```

## Run

```bash
./run_simulator.sh
```

Builds automatically first if the binary is missing. Options:

```
--config-dir <path>   Path to configs directory (default: simulator/configs/)
--help, -h            Show help
```

### Viewer controls

- Right mouse drag — orbit
- Scroll — pan (hold Shift to orbit, Cmd to zoom)
- WASD — pan the look target
- Arrow keys — drive the robot directly (Up/Down = forward/back, Left/Right =
  turn), independent of gRPC `SendCommand` — handy for trying it out without a
  Python client
- Q / E — strafe the robot left / right
- Space (hold) — spin the dribbler at full capture speed; F — fire the kicker,
  both independent of gRPC the same way the drive keys are
- C — toggle the in-window mirror-camera preview overlay
- L — toggle the telemetry overlay (position/odometry, dribbler RPM, kicker
  capacitor charge, ball position relative to the robot)
- P — start / pause / resume the game; R — reset the game (robots to spawn, ball to centre, score 0:0)
- Esc — quit

## Python client

A minimal OpenCV client streams the robot's mirror-camera feed over gRPC:

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r python/requirements.txt
bash python/generate_proto.sh          # once, regenerates python/generated/
```

Then, while the simulator is running:

```bash
python python/viewer.py                # optional: pass a different port
```

Press `q` or close the window to quit. `python/generated/` is generated code and
is git-ignored (same as `simulator/build/`).

To write your own robot-control code against the simulator (drive commands, camera, lidar,
dribbler, kicker, pose/odometry), see [`python/README.md`](python/README.md) — one `import
robot_hal` gets you the whole gRPC sensor/command interface behind plain Python method calls, no
manual gRPC/protobuf code needed.

## Project layout

```
simulator/
  src/        C++ source (App, Renderer, Physics, Field, Robot, Camera, MirrorProfile,
              GrpcServer, SimulatorServiceImpl, Config)
  proto/      simulator.proto — gRPC service definition (SensorStream / SendCommand)
  configs/    project.json (field/physics/viewer/network), robot.json (robot/mirror/camera)
  shaders/    reserved for GLSL files if shader source is ever pulled out of renderer.cpp/camera.cpp
  lib/        reserved for vendored libraries, currently unused
  setup.sh    one-time dependency install + build
  build.sh    incremental CMake build
python/       Python/OpenCV demo client for the gRPC camera stream (see "Python client" above)
run_simulator.sh   generated launcher (created by setup.sh)
```

`simulator/build/` is the CMake build directory — it's git-ignored, machine-specific, and must
never be committed (it embeds absolute paths from whoever built it).

## Config units

JSON config files (`configs/*.json`) use **millimetres** for all lengths, matching how robot
specs are normally given. Every value is converted to metres once, at load time, by the class
that reads it (search for `/ MM` in `src/*.cpp`). Don't mix units elsewhere — always read
config through `Config::getFloat/getInt/getString` and convert immediately.

## Match mode (2 v 2) and example programs

`./run_simulator.sh` with no arguments opens an empty field in "waiting" and four slots
(`yellow_1`, `yellow_2`, `blue_1`, `blue_2`, from `simulator/configs/match.json`). Each robot is
controlled by its own Python program that joins a slot through `robot_hal` (see
[`python/README.md`](python/README.md)). The game starts with **P** in the window or with
`Simulator.start_game()`; **R** resets it. Goals are counted by the simulator (`[Score] ...` in its
console output and the `YELLOW n : m BLUE` line on screen).

Python clients need the one-time setup from "Python client" above (venv + `pip install -r
python/requirements.txt` + `bash python/generate_proto.sh`) and `PYTHONPATH=python` (or run them
from `examples/`, which sits next to `python/`):

```bash
# terminal 1 (ROBOCUP_AUTOSTART=1 starts the game when 4 robots joined; without it press P in the window)
ROBOCUP_AUTOSTART=1 ./run_simulator.sh
# terminal 2: four scripted robots, 30 s, prints statistics
source .venv/bin/activate
cd examples && PYTHONPATH=../python python demo_match.py 30
```

| Script | What it does |
|---|---|
| `examples/main.py` | minimal robot program: join a slot, drive forward |
| `examples/demo_match.py` | 4 scripted robots, match statistics |
| `examples/play_match.py` + `examples/run_matches.sh` | game algorithm (yellow) vs simple bot (blue), N matches |
| `examples/test_motion.py` | commanded vs measured speed (SC3) |
| `examples/test_kicker.py` | kick speed repeatability (SC4) |
| `examples/test_camera.py` | ball detection and distance error of the mirror camera (SC6) |
| `examples/test_collisions.py`, `run_collision_repeats.sh` | robot-robot collisions (SC2) |

### Test hooks (environment variables, no effect when unset)

`ROBOCUP_AUTOSTART=1` start the game once 4 robots joined; `ROBOCUP_PERF=1` print fps timing;
`ROBOCUP_SHOT_DIR=<dir>` + `ROBOCUP_SHOT_TIMES=1,6,15` save screenshots (PPM) at those seconds after
the start; `ROBOCUP_CAM_DIST` / `ROBOCUP_CAM_PITCH` initial viewer camera distance / pitch.

## Current status

The simulator runs a 2 v 2 match: four robots, each driven by its own Python program through
`SimRobotHAL`, with the 3-omni-wheel Bullet drivetrain (slip, delay, drifting odometry), the ball,
dribbler, kicker (capacitor + coil model), IMU, lidar, mirror camera, field with goals and score.
What has and has not been checked against the project success criteria is written down in
`docs/personal-project/SC_STATUS.md` (if present); full priorities are in [`ROADMAP.md`](ROADMAP.md).
Measured limits: about 25 fps with four robots with cameras on a laptop (the target of 30 was
lowered to 25); no sensor or motion value has been compared with a real robot.
