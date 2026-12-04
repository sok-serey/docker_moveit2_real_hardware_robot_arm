<div align="center">

# MoveIt 2 Robot Arm: Simulation to Real Hardware, in Docker

**Plan a motion in RViz with MoveIt 2, and the real 7-DOF arm with Damiao motors follows it. ROS 2, MoveIt 2 and Gazebo run in Docker, and a small Python bridge on the PC drives the motors over CAN.**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![MoveIt 2](https://img.shields.io/badge/MoveIt%202-2.12-0A66C2)](https://moveit.picknik.ai/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/)
[![Docker](https://img.shields.io/badge/Docker-ready-2496ED?logo=docker&logoColor=white)](https://www.docker.com/)
[![Damiao motors](https://img.shields.io/badge/Damiao-MIT%20mode%20over%20CAN-E05D10)](hardware/README.md)
[![Docker build](https://github.com/sok-serey/docker_moveit2_real_hardware_robot_arm/actions/workflows/docker-build.yml/badge.svg)](https://github.com/sok-serey/docker_moveit2_real_hardware_robot_arm/actions/workflows/docker-build.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

<img src="docs/media/sim_to_real.gif" alt="Left: MoveIt 2 moves the arm from home to ready and back in RViz. Right: the real 7-DOF arm with Damiao motors follows the same motion" width="540"/>

*MoveIt 2 plans and executes **home → ready → home** in RViz (left), and the real arm follows the same motion through the hardware bridge (right; footage sped up 2×).*

</div>

---

## Features

- **Simulation to real hardware**: Plan & Execute in RViz moves the simulated arm, and the real arm follows it in Damiao MIT mode (smooth position control with stiffness and damping).
- **Safe by default**: motors stay off until the first pose arrives. The bridge refuses to start if the real arm is far from MoveIt, keeps joints inside the URDF limits, caps the speed, holds the arm when ROS stops sending, and turns all motors off on a fault or Ctrl+C.
- **Motor tools**: scan the CAN bus, change motor IDs, read motor settings, record the home pose and go back to it, open and close the gripper with a force limit.
- **Zero install for ROS**: ROS 2 Jazzy, MoveIt 2, Gazebo Harmonic and RViz in one Docker image, with the GUI in your browser at `http://localhost:6080`.
- **Gazebo pick and place**: a `moveit_py` script picks a cube and places it on a block, with real physics.

## Table of contents

- [Hardware](#hardware)
- [Quick start](#quick-start)
- [Run the real arm from MoveIt](#run-the-real-arm-from-moveit)
- [Simulation only](#simulation-only)
- [How it works](#how-it-works)
- [Project structure](#project-structure)
- [Troubleshooting](#troubleshooting)
- [License](#license)

## Hardware

| Part | Used here |
|---|---|
| Arm joints 1–4 | Damiao DM4340 48 V (dual encoder, 40:1) |
| Arm joints 5–7, gripper | Damiao DM4310 48 V (dual encoder, 10:1) |
| CAN adapter | candleLight USB-to-CAN (`gs_usb`), 1 Mbps |
| Motor IDs | joint N = CAN ID `0x0N`, master ID `0x1N` (gripper = `0x08` / `0x18`) |
| PC | Windows with Docker Desktop (the bridge runs on the PC, next to the USB adapter) |

The motors have absolute output encoders, so the home pose is recorded once and stays valid after
power-off. Different motors or IDs: edit the `ARM` table in
[hardware/home_position.py](hardware/home_position.py).

## Quick start

**Requirements:** [Docker Desktop](https://www.docker.com/products/docker-desktop/), Python 3 on the
PC, about 10 GB of disk space and 8 GB of RAM.

```bash
git clone https://github.com/sok-serey/docker_moveit2_real_hardware_robot_arm.git
cd docker_moveit2_real_hardware_robot_arm
docker compose up -d --build                        # first build: 10–20 min
docker compose exec robotarm bash -lc "cd ~/ws && colcon build --symlink-install"

pip install -r hardware/requirements.txt            # on the PC, for the motor tools
```

Open **http://localhost:6080** in your browser and click **Connect**: a Linux desktop with RViz.
Open a terminal there (*Applications → Terminal Emulator*) for the `ros2` commands below.

## Run the real arm from MoveIt

The PC commands run in `hardware/`. Full guide: [hardware/README.md](hardware/README.md).

**1. First time only: set up the motors.**

```bash
python scan_motors.py                  # 8 motors, IDs 0x01-0x08, one reply each
python motor_info.py                   # models, limits and status stored in each motor
python home_position.py record         # arm hanging straight down, gripper open -> Enter
python gripper.py record-close         # gripper fully closed -> Enter
```

**2. First time only: check the joint directions** (motors stay off).

```bash
python moveit_bridge.py --mirror                        # PC
ros2 launch armstand_bringup mirror_real.launch.py      # container
```

Move the real arm by hand: RViz must move the same way. Otherwise flip that joint's `SIGN` in
[hardware/moveit_bridge.py](hardware/moveit_bridge.py). Stop mirror mode (Ctrl+C in both) when done.

**3. Every time: home, then follow MoveIt.**

```bash
python home_position.py go                              # PC: real arm to home
python moveit_bridge.py                                 # PC: add --dry-run to keep motors off
ros2 launch armstand_bringup real_arm.launch.py         # container
```

The bridge prints real vs MoveIt angles and asks before turning the motors on. In RViz choose
*Planning Group* `arm`, *Goal State* `ready`, then **Plan** and **Execute**. The real arm follows.
Gripper: *Planning Group* `gripper`, *Goal State* `open` / `close`.

> **Stop:** Ctrl+C in the bridge window turns every motor off. RViz's Stop button only stops the
> simulated arm (the real arm then holds its position).

**Speed:** raise *Velocity / Accel. Scaling* in RViz step by step (0.1 → 0.3 → 0.5). Above 0.5 also
raise the bridge's cap: `python moveit_bridge.py --max-speed 2.0`.

<p align="center">
<img src="docs/media/real_arm.gif" alt="The real 7-DOF arm with Damiao motors moving from home to the ready pose and back, driven by MoveIt 2" width="300"/>
</p>

<p align="center"><em>The real arm running home → ready → home from MoveIt 2 (sped up 2×). <a href="video/video_2026-12-04_12-04-21.mp4">Full-speed video</a>.</em></p>

## Simulation only

| Command (in the container) | What it does |
|---|---|
| `ros2 launch armstand_moveit_config demo.launch.py` | MoveIt + RViz with a simulated arm (no Gazebo) |
| `ros2 launch armstand_bringup sim.launch.py` | Gazebo + MoveIt + RViz (add `gui:=false` on slow PCs) |
| `ros2 launch armstand_bringup pick_place.launch.py` | With `sim.launch.py` running: pick the red cube, place it on the blue block |
| `ros2 launch armstand_bringup display.launch.py` | The robot model with a slider per joint |

<img src="docs/media/pick_place.gif" alt="Robot arm picking up a red cube and placing it on a blue block in Gazebo with MoveIt 2" width="380"/>

*Pick and place in Gazebo with MoveIt 2 (real physics, sped up).*

## How it works

```mermaid
flowchart LR
    subgraph Docker["Docker container (ROS 2 Jazzy)"]
        R["RViz<br/>Plan & Execute"] --> M["MoveIt 2<br/>move_group"]
        M -- "trajectory" --> C["ros2_control<br/>(mock hardware)"]
        C -- "/joint_states" --> B["real_arm_bridge.py"]
        B -- "/real_joint_states" --> R
    end
    subgraph PC["PC (Windows)"]
        H["moveit_bridge.py"] -- "MIT commands" --> U["USB-to-CAN"]
        U --> D["8 Damiao motors"]
        D -- "angles, status" --> H
    end
    B <-- "TCP 5566<br/>joint angles" --> H
```

- MoveIt plans with OMPL and executes on mock hardware, so the simulated arm moves exactly as planned.
- `real_arm_bridge.py` streams the simulated joint angles at 50 Hz to the PC through
  `host.docker.internal`. The bridge only listens on `127.0.0.1`.
- `moveit_bridge.py` converts joint angles to motor angles
  (`motor = home + SIGN × joint`; gripper `0..1` = open..closed) and sends MIT commands
  (kp = 25, kd = 1.2, with speed feed-forward) to every motor, rate-limited and clamped.

**Robot:** 7 revolute arm joints (`joint1`–`joint7`) plus a parallel gripper. `joint8` drives both
fingers through URDF `<mimic>` joints: `0` = open (4 cm), `1` = closed.

## Project structure

```text
docker_moveit2_real_hardware_robot_arm/
├── docker/                     # ROS 2 Jazzy + MoveIt 2 + Gazebo + browser desktop
├── docker-compose.yml          # mounts ./src into the container workspace
├── hardware/                   # runs on the PC: Damiao motors over CAN
│   ├── moveit_bridge.py        # MoveIt -> real arm (follow / --mirror / --dry-run)
│   ├── home_position.py        # ARM table (IDs, models, gains); record / go home
│   ├── gripper.py              # open / close with a force limit
│   ├── scan_motors.py  set_motor_id.py  motor_info.py
│   ├── home_position.json  gripper.json   # calibration of this arm
│   └── dm_motor/               # Damiao driver (from damiao-motor-python)
├── docs/                       # media, MoveIt Setup Assistant guide (PDF)
└── src/
    ├── armstand_description/   # URDF + STL meshes
    ├── armstand_moveit_config/ # MoveIt Setup Assistant package (demo.launch.py)
    └── armstand_bringup/       # Gazebo, pick and place, real arm
        ├── scripts/real_arm_bridge.py
        └── launch/real_arm.launch.py, mirror_real.launch.py, sim.launch.py, ...
```

## Troubleshooting

| Problem | Fix |
|---|---|
| `localhost:6080` doesn't load | Check `docker compose ps` and `docker compose logs`. |
| `container name "/robotarm" is already in use` | Another copy of the project runs the container: `docker compose down` in that folder (or `docker rm -f robotarm`). |
| Scan finds fewer motors | Motor power, CAN wiring, 120 Ω termination. Two motors on one ID: change one with `set_motor_id.py`, with only that motor connected. |
| A script hangs right after "Connected to candleLight" | No motor acknowledges CAN frames: motor power is off. Turn it on and re-plug the adapter. |
| RViz shows only the stand | No joint angles: the PC bridge isn't running, or exited. Start it with `python moveit_bridge.py ...`. |
| Plan fails right away | `mirror_real.launch.py` is still running next to `real_arm.launch.py`. Stop it. |
| Bridge refuses: "real arm is N deg away" | Run `python home_position.py go` first (MoveIt starts at home). |
| `[STOP] jointN cannot follow` | The joint lags more than 20° for 1 s: blocked, or too fast for kp = 25. Lower the speed or raise its `kp` in the `ARM` table. |
| A motor reports OVERVOLT | Usually a joint was moved by hand quickly (the motor acts as a generator). Move joints 1–4 slowly by hand; `python motor_info.py --clear`. |
| Running `.\moveit_bridge.py` opens an editor | Run it with Python: `python moveit_bridge.py`. |

## License

[MIT](LICENSE)

## Acknowledgements

Built with [ROS 2](https://www.ros.org/), [MoveIt 2](https://moveit.picknik.ai/), [Gazebo](https://gazebosim.org/),
[ros2_control](https://control.ros.org/), [python-can](https://python-can.readthedocs.io/) and
[noVNC](https://novnc.com/). Motor driver from
[damiao-motor-python](https://github.com/sok-serey/damiao-motor-python). The robot model was exported
from SolidWorks with the [sw_urdf_exporter](http://wiki.ros.org/sw_urdf_exporter).
