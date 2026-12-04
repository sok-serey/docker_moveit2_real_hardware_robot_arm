#!/usr/bin/env python3
"""
Bridge between MoveIt (ROS 2 in Docker) and the real arm (Damiao motors on Windows).

The ROS node `real_arm_bridge.py` (in src/armstand_bringup) connects to this program over
TCP and streams the simulated joint angles; this program drives the motors to follow them
in MIT mode and sends the real joint angles back.

  python moveit_bridge.py --mirror   # motors OFF: RViz shows the real arm (check directions)
  python moveit_bridge.py            # motors follow MoveIt

Joint angles are converted with the saved home (home_position.json, where every URDF
joint = 0) and the SIGN table below:
    motor angle = home motor angle + SIGN * joint angle         (joint1 ... joint7)
    motor angle = open + joint8 * (closed - open)               (gripper, gripper.json)
"""

import argparse
import json
import math
import os
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import home_position as hp  # noqa: E402
import gripper as gr  # noqa: E402
from dm_motor import DamiaoController, ModeOffset, ControlModeCode  # noqa: E402

# +1 if the motor turns the same way as the URDF joint axis, -1 if it is mounted the other
# way. CHECK with --mirror before letting MoveIt move the arm.
SIGN = {      # checked with --mirror on 2026-12-04: every arm motor turns opposite to the URDF
    "joint1": -1,
    "joint2": -1,
    "joint3": -1,
    "joint4": -1,
    "joint5": -1,
    "joint6": -1,
    "joint7": -1,
}

# URDF joint limits (rad), from armstand_moveit_config.urdf.xacro
LIMITS = {
    "joint1": (-1.5708, 1.5708),
    "joint2": (-1.5708, 1.5708),
    "joint3": (-1.5708, 1.5708),
    "joint4": (-1.5708, 1.5708),
    "joint5": (-1.5708, 1.5708),
    "joint6": (-0.34, 0.34),
    "joint7": (-1.5708, 1.5708),
    "joint8": (0.0, 1.0),
}

GRIPPER = "joint8"
PORT = 5566


# ---------------------------------------------------------------------------
class JointMap:
    """Converts between URDF joint angles and motor angles."""

    def __init__(self, joints):
        home = hp.load_home()["joints"]
        missing = [j.name for j in joints if j.name not in home]
        if missing:
            raise RuntimeError(f"Home not recorded for {missing}. Run home_position.py record.")
        self.home = {j.name: home[j.name]["position_rad"] for j in joints}
        self.grip = None
        if any(j.name == GRIPPER for j in joints):
            g = gr.load_positions()
            if "open_rad" not in g or "closed_rad" not in g:
                raise RuntimeError("Gripper open/closed not recorded. Run gripper.py record-open / record-close.")
            self.grip = (g["open_rad"], g["closed_rad"])

    def to_motor(self, name, q, dq=0.0):
        if name == GRIPPER:
            o, c = self.grip
            return o + q * (c - o), dq * (c - o)
        s = SIGN[name]
        return self.home[name] + s * q, s * dq

    def to_joint(self, name, m):
        if name == GRIPPER:
            o, c = self.grip
            return (m - o) / (c - o)
        return SIGN[name] * (m - self.home[name])


class Link:
    """One TCP client at a time, newline-delimited JSON, non-blocking."""

    def __init__(self, port):
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        # localhost only: Docker Desktop forwards the container's connection to 127.0.0.1,
        # and nothing else on the network can reach the robot.
        self.srv.bind(("127.0.0.1", port))
        self.srv.listen(1)
        self.srv.setblocking(False)
        self.cli, self.buf = None, b""

    def poll(self):
        """Return the list of messages received since the last call."""
        if self.cli is None:
            try:
                self.cli, addr = self.srv.accept()
                self.cli.setblocking(False)
                self.cli.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.buf = b""
                print(f"\n[link] ROS connected ({addr[0]}:{addr[1]})")
            except BlockingIOError:
                return []
        msgs = []
        try:
            while True:
                data = self.cli.recv(65536)
                if not data:
                    self.drop("ROS disconnected")
                    break
                self.buf += data
        except BlockingIOError:
            pass
        except OSError:
            self.drop("connection lost")
        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            try:
                msgs.append(json.loads(line))
            except ValueError:
                pass
        return msgs

    def send(self, obj):
        if self.cli is None:
            return
        try:
            self.cli.sendall((json.dumps(obj) + "\n").encode())
        except OSError:
            self.drop("connection lost")

    def drop(self, why):
        if self.cli is not None:
            print(f"\n[link] {why}")
            try:
                self.cli.close()
            except OSError:
                pass
        self.cli = None

    @property
    def connected(self):
        return self.cli is not None


# ---------------------------------------------------------------------------
def run_mirror(ctrl, joints, jmap, link, args):
    hp.disable_all(ctrl, joints)
    print("MIRROR mode: motors are OFF. Move the arm by hand and compare with RViz.")
    print("If a joint turns the opposite way in RViz, flip its SIGN in moveit_bridge.py.\n")
    while True:
        link.poll()
        pos = hp.read_positions(ctrl, joints)
        q = {n: jmap.to_joint(n, m) for n, m in pos.items()}
        link.send({"t": "state", "q": q})
        print("\r" + " ".join(f"{n[-1] if n != GRIPPER else 'g'}:{math.degrees(v) if n != GRIPPER else v:+6.1f}"
                              for n, v in q.items()) + ("   [ROS connected]" if link.connected else "   [waiting for ROS]"),
              end="", flush=True)
        time.sleep(0.04)


def run_follow(ctrl, joints, jmap, link, args):
    names = [j.name for j in joints]
    by_name = {j.name: j for j in joints}
    print(f"FOLLOW mode. Max speed {args.max_speed:.2f} rad/s, gripper force {args.grip_force:.1f} Nm.")
    print("Waiting for ROS (ros2 launch armstand_bringup real_arm.launch.py) ...")

    cmd, last_cmd_time = None, 0.0
    while cmd is None:                       # motors stay OFF until the first command
        for m in link.poll():
            if m.get("t") == "cmd":
                cmd, last_cmd_time = m, time.time()
        time.sleep(0.01)

    # ---- check the start: the real arm must be close to MoveIt's start pose -------------
    start = hp.read_positions(ctrl, joints)
    hp.check_faults(joints)
    goal = {n: jmap.to_motor(n, clamp(n, cmd["q"].get(n, 0.0)))[0] for n in names}
    print("\n  joint    real deg   MoveIt deg   diff")
    for n in names:
        rj, mj = jmap.to_joint(n, start[n]), clamp(n, cmd["q"].get(n, 0.0))
        k = 1.0 if n == GRIPPER else math.degrees(1.0)
        print(f"  {n:<8}{rj * k:>+9.1f}{mj * k:>+12.1f}{(mj - rj) * k:>+9.1f}" + ("  (0..1)" if n == GRIPPER else ""))
    worst = max(abs(goal[n] - start[n]) for n in names if n != GRIPPER)
    if worst > math.radians(args.max_start_deg):
        raise RuntimeError(f"The real arm is {math.degrees(worst):.0f} deg away from MoveIt's pose "
                           f"(limit {args.max_start_deg:.0f}). Run 'python home_position.py go' first "
                           "(MoveIt starts at home), or check SIGN with --mirror.")
    if args.dry_run:
        print("\n[DRY RUN] Motors stay OFF. Printing the motor targets (deg) MoveIt would send.\n")
    else:
        if not args.yes:
            input("\nKeep clear of the robot. Press Enter to turn the motors ON and follow MoveIt... ")
        for j in joints:
            ctrl.switch_control_mode(j.motor, ControlModeCode.MIT)
            ctrl.clear_error(j.motor)
            ctrl.enable(j.motor, ModeOffset.MIT)
            ctrl.control_mit(j.motor, j.kp, j.kd, start[j.name], 0.0, 0.0)
        hp.check_faults(joints)
        print("[OK] Motors ON, following MoveIt. Ctrl+C to stop (motors turn off).\n")

    target = dict(start)                     # rate-limited motor targets
    err_since = {}
    t_prev = time.time()
    last_state = 0.0
    following = True
    while True:
        for m in link.poll():
            if m.get("t") == "cmd":
                cmd, last_cmd_time = m, time.time()
        now = time.time()
        dt = min(now - t_prev, 0.05)
        t_prev = now
        fresh = link.connected and now - last_cmd_time < 0.5

        for n in names:
            j = by_name[n]
            if following and fresh:
                q = clamp(n, cmd["q"].get(n, 0.0))
                want, dq_ff = jmap.to_motor(n, q, cmd.get("dq", {}).get(n, 0.0))
            else:                            # no fresh command: hold where we are
                want, dq_ff = target[n], 0.0
            step = max(-args.max_speed * dt, min(args.max_speed * dt, want - target[n]))
            target[n] += step
            dq = dq_ff if abs(want - target[n]) < 1e-3 else step / dt if dt > 0 else 0.0
            dq = max(-args.max_speed, min(args.max_speed, dq))
            q_cmd = target[n]
            if args.dry_run:
                continue
            if n == GRIPPER:                 # force-limited gripper, like gripper.py
                span = args.grip_force / j.kp
                q_cmd = min(max(q_cmd, j.motor.pos - span), j.motor.pos + span)
            ctrl.control_mit(j.motor, j.kp, j.kd, q_cmd, dq, 0.0)

        if args.dry_run:
            if now - last_state > 0.04:
                last_state = now
                q = {n: jmap.to_joint(n, target[n]) for n in names}   # what the arm would do
                link.send({"t": "state", "q": q, "following": True})
                print("\r[dry run] motor targets: " + " ".join(
                    f"{n[-1] if n != GRIPPER else 'g'}:{math.degrees(target[n]):+6.1f}" for n in names)
                    + ("" if fresh else "   (no ROS command)") + "   ", end="", flush=True)
            time.sleep(0.01)
            continue

        hp.check_faults(joints)

        # tracking check: a joint far behind its target for 1 s -> stop following, hold
        for n in names:
            if n == GRIPPER:
                continue
            if abs(target[n] - by_name[n].motor.pos) > math.radians(args.max_error_deg):
                err_since.setdefault(n, now)
                if following and now - err_since[n] > 1.0:
                    following = False
                    for k in names:
                        target[k] = by_name[k].motor.pos
                    print(f"\n[STOP] {n} cannot follow (blocked or too heavy?). Holding position. "
                          "Ctrl+C to release.")
            else:
                err_since.pop(n, None)

        if now - last_state > 0.04:
            last_state = now
            q = {n: jmap.to_joint(n, by_name[n].motor.pos) for n in names}
            link.send({"t": "state", "q": q, "following": following})
            status = "following" if following and fresh else ("STOPPED" if not following else "holding (no ROS)")
            print("\r" + " ".join(f"{n[-1] if n != GRIPPER else 'g'}:"
                                  f"{math.degrees(v) if n != GRIPPER else v:+6.1f}" for n, v in q.items())
                  + f"   [{status}]   ", end="", flush=True)
        time.sleep(0.002)


def clamp(name, q):
    lo, hi = LIMITS[name]
    return min(max(q, lo), hi)


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mirror", action="store_true",
                    help="motors OFF, only send the real joint angles to ROS (to check SIGN)")
    ap.add_argument("--dry-run", action="store_true",
                    help="follow MoveIt but keep the motors OFF; print the motor targets")
    ap.add_argument("--joints", default=None, help="only these joints, e.g. '1-7' (default: all)")
    ap.add_argument("--max-speed", type=float, default=1.0,
                    help="max motor speed rad/s, whatever MoveIt asks (default 1.0)")
    ap.add_argument("--grip-force", type=float, default=1.0, help="max gripper torque Nm (default 1.0)")
    ap.add_argument("--max-start-deg", type=float, default=15.0,
                    help="refuse to start if the real arm is further than this from MoveIt (default 15)")
    ap.add_argument("--max-error-deg", type=float, default=20.0,
                    help="stop following if a joint lags more than this for 1 s (default 20)")
    ap.add_argument("--port", type=int, default=PORT, help=f"TCP port (default {PORT})")
    ap.add_argument("-y", "--yes", action="store_true", help="do not ask before turning motors on")
    ap.add_argument("--bitrate", type=int, default=1_000_000)
    ap.add_argument("--channel", type=int, default=0)
    args = ap.parse_args()

    joints = hp.build_joints(args.joints)
    jmap = JointMap(joints)
    link = Link(args.port)
    print(f"Listening on 127.0.0.1:{args.port} for the ROS node.")
    ctrl = DamiaoController(channel=args.channel, bitrate=args.bitrate)
    try:
        (run_mirror if args.mirror else run_follow)(ctrl, joints, jmap, link, args)
    except KeyboardInterrupt:
        print("\n[Stopped]")
    except RuntimeError as e:
        print(f"\n[Error] {e}")
    finally:
        hp.disable_all(ctrl, joints)
        ctrl.close()
        link.drop("bridge closed")
        print("Motors disabled.")


if __name__ == "__main__":
    main()
