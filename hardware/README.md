# Real robot: Damiao motors

Python tools for the real arm. The arm uses Damiao (DM) motors on one CAN bus,
connected to the PC with a candleLight USB-to-CAN adapter. `dm_motor/` is copied from
[damiao-motor-python](https://github.com/sok-serey/damiao-motor-python).

<p align="center">
<img src="../docs/media/real_arm.gif" alt="The real 7-DOF arm with Damiao motors moving from home to the ready pose and back, driven by MoveIt 2" width="280"/>
</p>

```bash
cd hardware
pip install -r requirements.txt
```

## Home position

Home is the arm **hanging straight down** with the **gripper open**. This is the
`home` / `open` pose in MoveIt (every joint = 0).

**1. Find your motors' CAN IDs.** Nothing moves; it only asks each ID for its status.

```bash
python scan_motors.py              # IDs 1..15
python scan_motors.py --max-id 32  # look further
```

To give a motor a new ID (saved in the motor; connect only that motor if several share an ID):

```bash
python set_motor_id.py --old 0x02 --new 0x01          # master ID becomes 0x11
python set_motor_id.py --old 0x02 --new 0x01 --master 0x11
```

**Set up your motors.** Open [home_position.py](home_position.py) and edit the `ARM` table
(the scan prints rows you can paste): the CAN ID and motor model of each joint
(`joint1`–`joint7`, `joint8` = gripper).

**2. Check that every motor answers.** The motors stay off.

```bash
python home_position.py check
```

**3. Record home once.** The motors are turned off so you can move the arm by hand.
Put the arm down, open the gripper, then press Enter. The angles are saved to
`home_position.json`.

```bash
python home_position.py record             # remember the angles only
python home_position.py record --set-zero  # also make home the motors' zero
```

With `--set-zero`, motor angle 0 is the same as joint angle 0 in the URDF, which makes it
easier to send MoveIt joint angles to the motors later.

**4. Go home at any time.** Uses **MIT mode** with **absolute** target angles, the same smooth
S-curve as `damiao-motor-python` (`q = start + Δ·(3s² − 2s³)` with speed feed-forward, kp = 25,
kd = 1.2). All joints move together and arrive at the same time, then the motors turn off
(the arm hangs down, so it stays there safely).

```bash
python home_position.py go             # asks before moving
python home_position.py go --hold      # keep holding home until Enter
python home_position.py go --speed 0.3 # slower (rad/s, default 0.5)
```

## Gripper

The gripper is `joint8` (CAN ID 0x08) in the `ARM` table. Teach its two end positions once
(the motor is off, move the fingers by hand), saved to `gripper.json`:

```bash
python gripper.py record-open    # fully open (skip it: the open angle from home is used)
python gripper.py record-close   # fully closed, fingers touching
```

Then:

```bash
python gripper.py                # interactive: o = open, c = close, f 1.5 = force, q = quit
python gripper.py open           # open, then turn the motor off
python gripper.py close          # close and keep gripping until Enter
python gripper.py close --force 1.5
```

Closing is **force-limited** (default 1.0 Nm): the motor never pushes harder than `--force`, so it
stops on an object and holds it instead of crushing it. Raise it if objects slip.

## Plan in MoveIt, move the real arm

MoveIt runs in Docker with its simulated arm. `moveit_bridge.py` runs on the PC (where the
USB-to-CAN adapter is) and makes the motors follow the simulated arm in MIT mode.

```text
RViz: Plan & Execute -> MoveIt -> simulated arm -> /joint_states
  -> real_arm_bridge.py (Docker) --TCP 5566--> moveit_bridge.py (PC) -> Damiao motors
                                 <-- real angles (/real_joint_states) --
```

Joint angles are converted with the saved home (URDF joint 0 = home) and the `SIGN` table at the
top of [moveit_bridge.py](moveit_bridge.py); the gripper (0 = open, 1 = closed) with `gripper.json`.

**Once:** rebuild the workspace in the container so ROS finds the new node and launch files:
`cd ~/ws && colcon build --symlink-install`.

**1. Check the joint directions (motors stay off).**

```bash
python moveit_bridge.py --mirror                          # PC
ros2 launch armstand_bringup mirror_real.launch.py        # container
```

Move the real arm by hand. The arm in RViz must move the same way. If a joint turns the opposite
way, change its `SIGN` to `-1` in `moveit_bridge.py`.

**2. Put the real arm at home** (MoveIt starts with every joint at 0 = home):

```bash
python home_position.py go
```

**3. Dry run (motors stay off):** prints the motor targets while you plan and execute in RViz.

```bash
python moveit_bridge.py --dry-run                         # PC
ros2 launch armstand_bringup real_arm.launch.py           # container
```

**4. Real run.** Same, without `--dry-run`. The bridge shows real vs MoveIt angles, asks before
turning the motors on, then follows every Plan & Execute.

```bash
python moveit_bridge.py
ros2 launch armstand_bringup real_arm.launch.py
```

Safety in the bridge:

- Motors stay off until ROS sends the first pose, and the bridge refuses to start if the real arm
  is more than 15° from it (`--max-start-deg`).
- Joint targets are clamped to the URDF limits and rate-limited to 1 rad/s (`--max-speed`),
  whatever MoveIt sends. MoveIt's own default speed is 10 % (`joint_limits.yaml`).
- A joint that lags more than 20° for 1 s (`--max-error-deg`): the arm stops and holds.
- No message from ROS for 0.5 s: the arm holds its position.
- A motor fault or Ctrl+C turns every motor off.

### Only some motors connected

Add `--joints` (before the command) to use only some joints, by name or CAN ID. `record`
updates only those joints in `home_position.json` and keeps the others.

```bash
python home_position.py --joints 3-8 check
python home_position.py --joints 3-8 record
python home_position.py --joints 3-8 go
python home_position.py --joints joint1,joint2 record   # later, when they are wired
```

### Safety

- `go` refuses to move a joint more than 180° (`--max-move-deg`). A move that large usually means
  the motor's angle reading changed after a power cycle. Run `check`, then record home again.
- `go` stops and turns every motor off if one reports a fault, or when you press Ctrl+C.
- The motors are dual-encoder: the encoder on the output shaft is absolute, so you only need to
  record home once. To confirm, power-cycle with the arm at home and run `check`: the `diff deg`
  column should be close to 0.
- Test for the first time with a low current limit on the power supply.
