#!/usr/bin/env python3
"""
Open / close the gripper (Damiao motor, MIT mode).

First teach the two end positions once (motor is OFF, move the gripper by hand):
  python gripper.py record-open      # gripper fully open
  python gripper.py record-close     # gripper fully closed (fingers touching)

Then:
  python gripper.py                  # interactive: o = open, c = close, q = quit
  python gripper.py open             # open, then release the motor
  python gripper.py close            # close and keep gripping until Enter
  python gripper.py close --force 1.5

Closing is force-limited: the motor never pushes harder than --force (Nm), so it can
hold an object without crushing it or overheating.
"""

import argparse
import json
import math
import os
import queue
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import home_position as hp  # noqa: E402  (ARM table, helpers)
from dm_motor import DamiaoController, ModeOffset, ControlModeCode  # noqa: E402

GRIPPER_FILE = os.path.join(HERE, "gripper.json")
GRIPPER_JOINT = "joint8"


# ---------------------------------------------------------------------------
def load_positions():
    data = {}
    if os.path.isfile(GRIPPER_FILE):
        with open(GRIPPER_FILE, "r", encoding="utf-8") as f:
            data = json.load(f)
    # the home pose has the gripper open, so use it if "open" was never recorded
    if "open_rad" not in data and os.path.isfile(hp.HOME_FILE):
        j = hp.load_home()["joints"].get(GRIPPER_JOINT)
        if j:
            data["open_rad"] = j["position_rad"]
            data["open_from_home"] = True
    return data


def save_position(key, value):
    data = {}
    if os.path.isfile(GRIPPER_FILE):
        with open(GRIPPER_FILE, "r", encoding="utf-8") as f:
            data = json.load(f)
    data[key] = round(value, 5)
    with open(GRIPPER_FILE, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)


def need(pos, key, cmd):
    if key not in pos:
        raise RuntimeError(f"Gripper '{key}' position unknown. Run 'python gripper.py {cmd}' first.")
    return pos[key]


class Gripper:
    """MIT-mode gripper with a torque limit."""

    def __init__(self, ctrl, joint, force):
        self.ctrl, self.j, self.m = ctrl, joint, joint.motor
        self.force = force          # max torque (Nm)
        self.goal = None            # position the gripper is pushing towards
        self.enabled = False

    def enable(self):
        hp.read_positions(self.ctrl, [self.j])
        hp.check_faults([self.j])
        self.ctrl.switch_control_mode(self.m, ControlModeCode.MIT)
        self.ctrl.clear_error(self.m)
        self.ctrl.enable(self.m, ModeOffset.MIT)
        self.goal = self.m.pos
        self._send(self.m.pos, 0.0)
        self.enabled = True

    def disable(self):
        self.ctrl.disable_all_modes(self.m)
        self.enabled = False

    def _send(self, q, dq):
        # Limit the spring torque kp*(q - pos) to self.force by keeping q close to pos.
        span = self.force / self.j.kp
        q = min(max(q, self.m.pos - span), self.m.pos + span)
        self.ctrl.control_mit(self.m, self.j.kp, self.j.kd, q, dq, 0.0)
        hp.check_faults([self.j])

    def move(self, target, speed):
        """Smooth S-curve move to target; stops early if blocked by an object."""
        start = self.m.pos
        delta = target - start
        self.goal = target
        if abs(delta) < 1e-3:
            return True
        duration = max(0.3, abs(delta) / speed * 1.5)
        t0 = time.time()
        stalled_since = None
        while True:
            s = min((time.time() - t0) / duration, 1.0)
            q = start + delta * (3 * s ** 2 - 2 * s ** 3)
            dq = delta * 6 * s * (1 - s) / duration
            self._send(q, dq)
            # blocked: pushing at the force limit and not moving
            if abs(self.m.tau) > 0.8 * self.force and abs(self.m.vel) < 0.2:
                stalled_since = stalled_since or time.time()
                if time.time() - stalled_since > 0.3:
                    return False
            else:
                stalled_since = None
            if s >= 1.0:
                break
            time.sleep(0.005)
        t_end = time.time() + 0.3   # settle
        while time.time() < t_end:
            self.hold()
            time.sleep(0.01)
        # reached the end position, or stopped early by an object?
        return abs(target - self.m.pos) < math.radians(3)

    def hold(self):
        self._send(self.goal, 0.0)


# ---------------------------------------------------------------------------
def cmd_record(ctrl, joint, key, label):
    hp.disable_all(ctrl, [joint])
    print(f"Gripper motor is OFF. Move the gripper by hand to fully {label.upper()}, then press Enter.")
    stop = hp.wait_enter_in_background()
    while not stop.is_set():
        pos = hp.read_positions(ctrl, [joint])[joint.name]
        print(f"\r  gripper angle: {math.degrees(pos):+8.2f} deg", end="", flush=True)
        time.sleep(0.1)
    print()
    pos = hp.read_positions_avg(ctrl, [joint])[joint.name]
    save_position(key, pos)
    print(f"[OK] {label} = {math.degrees(pos):+.2f} deg saved to {GRIPPER_FILE}")


def report(g, ok, label):
    pos = math.degrees(g.m.pos)
    if ok:
        print(f"[OK] {label}  (angle {pos:+.1f} deg, torque {g.m.tau:+.2f} Nm)")
    else:
        print(f"[OK] {label}: blocked by an object, gripping with {g.force:.1f} Nm  "
              f"(angle {pos:+.1f} deg)")


def cmd_single(ctrl, joint, args, action):
    pos = load_positions()
    target = need(pos, "open_rad", "record-open") if action == "open" else \
        need(pos, "closed_rad", "record-close")
    g = Gripper(ctrl, joint, args.force)
    try:
        g.enable()
        ok = g.move(target, args.speed)
        report(g, ok, "opened" if action == "open" else "closed")
        hold = args.hold or (action == "close" and not args.release)
        if hold:
            print("Holding. Press Enter to release the motor...")
            stop = hp.wait_enter_in_background()
            while not stop.is_set():
                g.hold()
                time.sleep(0.01)
    finally:
        g.disable()
        print("Gripper motor disabled.")


def cmd_interactive(ctrl, joint, args):
    pos = load_positions()
    open_q = need(pos, "open_rad", "record-open")
    closed_q = need(pos, "closed_rad", "record-close")

    cmds = queue.Queue()

    def reader():
        while True:
            try:
                cmds.put(input().strip().lower())
            except Exception:
                cmds.put("q")
                return

    g = Gripper(ctrl, joint, args.force)
    try:
        g.enable()
        print("Gripper ON (holding current position).")
        print("Type  o = open,  c = close,  f <Nm> = set force,  q = quit  (then Enter)\n")
        threading.Thread(target=reader, daemon=True).start()
        while True:
            try:
                c = cmds.get_nowait()
            except queue.Empty:
                g.hold()
                time.sleep(0.01)
                continue
            if c in ("o", "open"):
                report(g, g.move(open_q, args.speed), "opened")
            elif c in ("c", "close"):
                report(g, g.move(closed_q, args.speed), "closed")
            elif c.startswith("f"):
                try:
                    g.force = max(0.1, min(float(c.split()[1]), joint.motor.t_max))
                    print(f"force limit = {g.force:.2f} Nm")
                except (IndexError, ValueError):
                    print("usage: f 1.5")
            elif c in ("q", "quit", "exit"):
                break
            elif c:
                print("o = open, c = close, f <Nm> = force, q = quit")
    finally:
        g.disable()
        print("Gripper motor disabled.")


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", nargs="?", default="interactive",
                    choices=["interactive", "open", "close", "record-open", "record-close"])
    ap.add_argument("--force", type=float, default=1.0,
                    help="max gripping torque in Nm (default 1.0)")
    ap.add_argument("--speed", type=float, default=2.0, help="max speed rad/s (default 2.0)")
    ap.add_argument("--hold", action="store_true", help="after 'open', keep holding until Enter")
    ap.add_argument("--release", action="store_true",
                    help="after 'close', turn the motor off at once (object may drop)")
    ap.add_argument("--bitrate", type=int, default=1_000_000, help="CAN bitrate (default 1 Mbps)")
    ap.add_argument("--channel", type=int, default=0, help="candleLight channel (default 0)")
    args = ap.parse_args()

    joint = hp.build_joints(GRIPPER_JOINT)[0]
    print(f"Gripper: {joint.name} (CAN ID 0x{joint.can_id:02X}, {joint.model})")
    ctrl = DamiaoController(channel=args.channel, bitrate=args.bitrate)
    try:
        if args.command == "record-open":
            cmd_record(ctrl, joint, "open_rad", "open")
        elif args.command == "record-close":
            cmd_record(ctrl, joint, "closed_rad", "closed")
        elif args.command in ("open", "close"):
            cmd_single(ctrl, joint, args, args.command)
        else:
            cmd_interactive(ctrl, joint, args)
    except KeyboardInterrupt:
        print("\n[Interrupted]")
    except RuntimeError as e:
        print(f"\n[Error] {e}")
        sys.exit(1)
    finally:
        hp.disable_all(ctrl, [joint])
        ctrl.close()


if __name__ == "__main__":
    main()
