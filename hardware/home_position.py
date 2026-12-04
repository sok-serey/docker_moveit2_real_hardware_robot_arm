#!/usr/bin/env python3
"""
Home position tool for the armstand robot arm (Damiao motors, candleLight USB-to-CAN).

Home = arm hanging straight down + gripper open. In the robot model this is the
"home" pose of the arm and the "open" pose of the gripper (every joint = 0 rad).

Usage
-----
  python home_position.py check     # read every motor once (motors stay OFF)
  python home_position.py record    # move the arm to home by hand, then save it
  python home_position.py go        # move the arm back to the saved home

Run `python home_position.py <command> -h` for the options of each command.
"""

import argparse
import datetime
import json
import math
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from dm_motor import DamiaoController, DamiaoMotor, ModeOffset, ControlModeCode  # noqa: E402

HOME_FILE = os.path.join(HERE, "home_position.json")

# ---------------------------------------------------------------------------
# Arm configuration: EDIT THIS to match your robot.
#
#   name   : joint name used in the URDF / MoveIt (joint1..joint7, joint8 = gripper)
#   can_id : motor CAN ID (1..15, set with the Damiao debugging tool)
#   model  : motor model, picks PMAX/VMAX/TMAX used to decode feedback
#   kp, kd : MIT-mode stiffness (Nm/rad) and damping (Nm*s/rad) used while moving
# ---------------------------------------------------------------------------
ARM = [
    # name      can_id  model     kp    kd
    ("joint1",  0x01,  "DM4340_48V", 25.0, 1.2),
    ("joint2",  0x02,  "DM4340_48V", 25.0, 1.2),
    ("joint3",  0x03,  "DM4340_48V", 25.0, 1.2),
    ("joint4",  0x04,  "DM4340_48V", 25.0, 1.2),
    ("joint5",  0x05,  "DM4310_48V", 25.0, 1.2),
    ("joint6",  0x06,  "DM4310_48V", 25.0, 1.2),
    ("joint7",  0x07,  "DM4310_48V", 25.0, 1.2),
    ("joint8",  0x08,  "DM4310_48V", 25.0, 1.2),   # gripper
]
# Models read from the motors with motor_info.py (PMAX/VMAX/TMAX/gear ratio):
#   joint1-4: DM4340 48V (12.5 / 20 / 28, 40:1), joint5-8: DM4310 48V (12.5 / 50 / 10, 10:1)
# kp=25, kd=1.2 are the MIT gains tested in damiao-motor-python (main.py).
# Raise kp on joints that carry more weight if they lag behind; lower it for a softer joint.

# The motors are dual-encoder (DM-J4310-2EC style): the output-shaft encoder is
# absolute, so the saved home angles stay valid after the power is turned off.

# (PMAX rad, VMAX rad/s, TMAX Nm): must match the values configured inside each
# motor, otherwise the angles read back are scaled wrongly.
MODEL_LIMITS = {
    "DM4310":     (12.5, 30.0, 10.0),
    "DM4310_48V": (12.5, 50.0, 10.0),
    "DM4340":     (12.5, 10.0, 28.0),
    "DM4340_48V": (12.5, 20.0, 28.0),
    "DM6006":     (12.5, 45.0, 20.0),
    "DM8006":     (12.5, 45.0, 40.0),
    "DM8009":     (12.5, 45.0, 54.0),
}

MASTER_ID_OFFSET = 0x10  # each motor answers on master ID 0x10 + CAN ID (0x11 ... 0x18)

FAULT_MIN_CODE = 0x8  # status codes >= 8 are faults (overvolt, overcurrent, ...)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
class Joint:
    def __init__(self, name, can_id, model, kp, kd):
        if model not in MODEL_LIMITS:
            raise ValueError(f"{name}: unknown motor model '{model}'")
        p, v, t = MODEL_LIMITS[model]
        self.name, self.model, self.kp, self.kd = name, model, kp, kd
        # master ID convention: 0x10 + CAN ID (set with set_motor_id.py, check with motor_info.py)
        self.motor = DamiaoMotor(can_id=can_id, master_id=MASTER_ID_OFFSET + can_id,
                                 p_max=p, v_max=v, t_max=t, strict_master=True)

    @property
    def can_id(self):
        return self.motor.can_id


def build_joints(selection=None):
    """All joints in ARM, or only those named in `selection`.

    selection: comma-separated joint names or CAN IDs, e.g. "joint3,joint4" or "3-8" or "0x03,0x04".
    """
    joints = [Joint(*row) for row in ARM]
    if not selection:
        return joints
    wanted = set()
    for part in selection.replace(" ", "").split(","):
        if not part:
            continue
        if "-" in part and not part.startswith("joint"):
            a, b = (int(x, 0) for x in part.split("-", 1))
            wanted.update(range(a, b + 1))
        elif part.startswith("joint"):
            wanted.add(part)
        else:
            wanted.add(int(part, 0))
    chosen = [j for j in joints if j.name in wanted or j.can_id in wanted]
    known = {j.name for j in joints} | {j.can_id for j in joints}
    unknown = [w for w in wanted if w not in known]
    if unknown:
        raise ValueError(f"--joints: not in ARM table: {unknown}")
    return chosen


def read_positions(ctrl, joints, tries=5):
    """Query every motor and return {name: position_rad}. Raises if one is silent."""
    missing = []
    for j in joints:
        ok = False
        for _ in range(tries):
            ctrl.flush_rx()
            if ctrl.query_status(j.motor):
                ok = True
                break
            time.sleep(0.01)
        if not ok:
            missing.append(f"{j.name} (ID 0x{j.can_id:02X})")
    if missing:
        raise RuntimeError("No answer from: " + ", ".join(missing) +
                           ". Check power, CAN wiring, the IDs in ARM, and that each motor's "
                           "master ID is 0x10 + CAN ID (python motor_info.py).")
    return {j.name: j.motor.pos for j in joints}


def read_positions_avg(ctrl, joints, samples=10):
    """Average several readings to remove encoder noise."""
    acc = {j.name: 0.0 for j in joints}
    for _ in range(samples):
        for name, pos in read_positions(ctrl, joints).items():
            acc[name] += pos
        time.sleep(0.01)
    return {k: v / samples for k, v in acc.items()}


def check_faults(joints):
    bad = [f"{j.name}: {j.motor.status_str}" for j in joints
           if j.motor.error_code >= FAULT_MIN_CODE]
    if bad:
        raise RuntimeError("Motor fault -> " + "; ".join(bad))


def disable_all(ctrl, joints):
    for j in joints:
        try:
            ctrl.disable_all_modes(j.motor)
        except Exception:
            pass


def load_home():
    if not os.path.isfile(HOME_FILE):
        raise FileNotFoundError(
            f"No saved home at {HOME_FILE}. Run 'python home_position.py record' first.")
    with open(HOME_FILE, "r", encoding="utf-8") as f:
        return json.load(f)


def wait_enter_in_background():
    ev = threading.Event()

    def _wait():
        try:
            input()
        except Exception:
            pass
        ev.set()

    threading.Thread(target=_wait, daemon=True).start()
    return ev


def print_table(joints, positions, home=None):
    hdr = f"  {'joint':<8}{'ID':>5}{'position':>12}{'deg':>9}{'status':>14}"
    if home:
        hdr += f"{'home deg':>10}{'diff deg':>10}"
    print(hdr)
    for j in joints:
        p = positions[j.name]
        line = (f"  {j.name:<8}{'0x%02X' % j.can_id:>5}{p:>+10.3f} r"
                f"{math.degrees(p):>+9.1f}{j.motor.status_str:>14}")
        if home and j.name in home["joints"]:
            h = home["joints"][j.name]["position_rad"]
            line += f"{math.degrees(h):>+10.1f}{math.degrees(h - p):>+10.1f}"
        print(line)


# ---------------------------------------------------------------------------
# Commands
# ---------------------------------------------------------------------------
def cmd_check(ctrl, joints, args):
    pos = read_positions(ctrl, joints)
    home = load_home() if os.path.isfile(HOME_FILE) else None
    print()
    print_table(joints, pos, home)
    if home is None:
        print("\n(no home saved yet)")


def cmd_record(ctrl, joints, args):
    disable_all(ctrl, joints)  # make sure the arm is free to move by hand
    print("\nAll motors are OFF. Move the robot by hand to HOME:")
    print("  * arm hanging straight down")
    print("  * gripper fully OPEN")
    print("Watch the live angles below, then press Enter to save.\n")

    stop = wait_enter_in_background()
    while not stop.is_set():
        pos = read_positions(ctrl, joints)
        print("\r" + " ".join(f"{n}:{math.degrees(p):+7.1f}" for n, p in pos.items()),
              end="", flush=True)
        time.sleep(0.1)
    print()

    if args.set_zero:
        print("Setting the current position as ZERO on every motor (0xFE)...")
        for j in joints:
            ctrl.set_zero(j.motor)
        time.sleep(0.2)

    pos = read_positions_avg(ctrl, joints)
    # keep joints recorded earlier (e.g. motors that are not connected right now)
    data = load_home() if os.path.isfile(HOME_FILE) else {"joints": {}}
    data["description"] = "Home pose: arm hanging down, gripper open (URDF joints all 0)."
    data["recorded_at"] = datetime.datetime.now().isoformat(timespec="seconds")
    data.pop("zero_was_set", None)
    now = data["recorded_at"]
    for j in joints:
        data["joints"][j.name] = {"can_id": j.can_id, "model": j.model,
                                  "position_rad": round(pos[j.name], 5),
                                  "zero_was_set": bool(args.set_zero), "recorded_at": now}
    data["joints"] = dict(sorted(data["joints"].items()))
    with open(HOME_FILE, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)

    print()
    print_table(joints, pos)
    print(f"\n[OK] Home saved to {HOME_FILE}")
    missing = [n for n, *_ in ARM if n not in data["joints"]]
    if missing:
        print(f"[Info] Not recorded yet: {', '.join(missing)} "
              f"(record them later with --joints {','.join(missing)})")


def cmd_go(ctrl, joints, args):
    home = load_home()
    target = {}
    for j in joints:
        h = home["joints"].get(j.name)
        if h is None:
            raise RuntimeError(f"{j.name} is missing in {HOME_FILE}; record home again.")
        if h["can_id"] != j.can_id:
            raise RuntimeError(f"{j.name}: saved CAN ID 0x{h['can_id']:02X} differs from "
                               f"ARM table 0x{j.can_id:02X}; record home again.")
        target[j.name] = h["position_rad"]

    start = read_positions(ctrl, joints)
    check_faults(joints)
    delta = {n: target[n] - start[n] for n in target}
    max_delta = max(abs(d) for d in delta.values())

    print()
    print_table(joints, start, home)

    if max_delta > math.radians(args.max_move_deg) and not args.force:
        raise RuntimeError(
            f"Largest move is {math.degrees(max_delta):.0f} deg (limit {args.max_move_deg:.0f}). "
            "The encoder zero may have changed after power-off. Check with 'check', "
            "re-record home, or pass --force if you are sure.")

    duration = max(args.min_time, max_delta / args.speed * 1.5)
    print(f"\nMove takes {duration:.1f} s (max speed {args.speed:.2f} rad/s).")
    if not args.yes:
        input("Keep clear of the robot. Press Enter to START (Ctrl+C to cancel)... ")

    try:
        for j in joints:
            ctrl.switch_control_mode(j.motor, ControlModeCode.MIT)
            ctrl.clear_error(j.motor)
            ctrl.enable(j.motor, ModeOffset.MIT)
            # first command = where the joint already is, so nothing jumps
            ctrl.control_mit(j.motor, j.kp, j.kd, start[j.name], 0.0, 0.0)
        check_faults(joints)

        # smooth cubic trajectory, every joint starts and stops together
        t0 = last_print = time.time()
        while True:
            t = time.time() - t0
            s = min(t / duration, 1.0)
            poly = 3 * s ** 2 - 2 * s ** 3
            dpoly = 6 * s * (1 - s) / duration
            for j in joints:
                q = start[j.name] + delta[j.name] * poly
                dq = delta[j.name] * dpoly
                ctrl.control_mit(j.motor, j.kp, j.kd, q, dq, 0.0)
            check_faults(joints)
            if time.time() - last_print > 0.1 or s >= 1.0:
                print(f"\r[moving] {100 * s:5.1f} %", end="", flush=True)
                last_print = time.time()
            if s >= 1.0:
                break
            time.sleep(0.005)
        print()

        # settle for a moment at the target
        t_end = time.time() + 0.5
        while time.time() < t_end:
            for j in joints:
                ctrl.control_mit(j.motor, j.kp, j.kd, target[j.name], 0.0, 0.0)
            time.sleep(0.01)

        print("\nFinal error:")
        for j in joints:
            err = math.degrees(target[j.name] - j.motor.pos)
            print(f"  {j.name:<8}{err:+7.2f} deg")
        print("[OK] Robot is at HOME.")

        if args.hold:
            print("Holding home. Press Enter to release the motors...")
            stop = wait_enter_in_background()
            while not stop.is_set():
                for j in joints:
                    ctrl.control_mit(j.motor, j.kp, j.kd, target[j.name], 0.0, 0.0)
                check_faults(joints)
                time.sleep(0.01)
    finally:
        disable_all(ctrl, joints)
        print("Motors disabled.")


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bitrate", type=int, default=1_000_000, help="CAN bitrate (default 1 Mbps)")
    ap.add_argument("--channel", type=int, default=0, help="candleLight channel (default 0)")
    ap.add_argument("--joints", default=None,
                    help="use only these joints: names or CAN IDs, e.g. 'joint3,joint4' or '3-8' "
                         "(default: every joint in ARM)")
    sub = ap.add_subparsers(dest="command", required=True)

    sub.add_parser("check", help="read all motor angles and compare to saved home")

    p_rec = sub.add_parser("record", help="move the arm to home by hand and save it")
    p_rec.add_argument("--set-zero", action="store_true",
                       help="also make the home pose the motors' zero (0xFE), "
                            "so motor angle 0 = URDF joint 0")

    p_go = sub.add_parser("go", help="move the arm to the saved home")
    p_go.add_argument("--speed", type=float, default=0.5, help="max joint speed rad/s (default 0.5)")
    p_go.add_argument("--min-time", type=float, default=2.0, help="shortest move in s (default 2)")
    p_go.add_argument("--max-move-deg", type=float, default=180.0,
                      help="refuse to move a joint further than this (default 180)")
    p_go.add_argument("--hold", action="store_true",
                      help="keep the motors powered at home until Enter is pressed")
    p_go.add_argument("--force", action="store_true", help="ignore --max-move-deg")
    p_go.add_argument("-y", "--yes", action="store_true", help="do not ask before moving")

    args = ap.parse_args()
    try:
        joints = build_joints(args.joints)
    except ValueError as e:
        sys.exit(f"[Error] {e}")
    if not joints:
        sys.exit("[Error] --joints selected no joint")
    print("Joints: " + ", ".join(f"{j.name}(0x{j.can_id:02X})" for j in joints))
    ctrl = DamiaoController(channel=args.channel, bitrate=args.bitrate)
    try:
        {"check": cmd_check, "record": cmd_record, "go": cmd_go}[args.command](ctrl, joints, args)
    except KeyboardInterrupt:
        print("\n[Interrupted]")
    except (RuntimeError, FileNotFoundError) as e:
        print(f"\n[Error] {e}")
        sys.exit(1)
    finally:
        disable_all(ctrl, joints)
        ctrl.close()


if __name__ == "__main__":
    main()
