#!/usr/bin/env python3
"""
Scan the CAN bus for Damiao motors.

Asks every CAN ID (1..15 by default) for its status and lists the motors that answer,
with their master ID, angle, temperature and status. The motors are NOT enabled, so
nothing moves.

It also counts how many replies come back for each ID: more than one reply means
several motors share the same CAN ID (common when motors are new from the factory),
and every motor must get its own ID before the arm can be used.

  python scan_motors.py
  python scan_motors.py --max-id 127
  python scan_motors.py --sniff 3     # just print every frame on the bus for 3 s
"""

import argparse
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from dm_motor import DamiaoController, uint_to_float, format_status  # noqa: E402
from dm_motor.constants import BROADCAST_ID, CMD_QUERY_STATUS, P_MAX, V_MAX, T_MAX  # noqa: E402


def decode(msg):
    """Decode a Damiao feedback frame (DM4310 scaling)."""
    d = msg.data
    return {
        "master_id": msg.arbitration_id,
        "id_low4": d[0] & 0x0F,
        "status": d[0] >> 4,
        "pos": uint_to_float((d[1] << 8) | d[2], -P_MAX, P_MAX, 16),
        "vel": uint_to_float((d[3] << 4) | (d[4] >> 4), -V_MAX, V_MAX, 12),
        "tau": uint_to_float(((d[4] & 0x0F) << 8) | d[5], -T_MAX, T_MAX, 12),
        "t_mos": d[6],
        "t_rotor": d[7],
    }


def ping(ctrl, can_id, listen=0.06):
    """Ask one ID for its status; return every feedback frame that answers it."""
    ctrl.flush_rx()
    ctrl.send_cmd(BROADCAST_ID, [can_id & 0xFF, (can_id >> 8) & 0xFF, CMD_QUERY_STATUS, 0, 0, 0, 0, 0])
    own_ids = {BROADCAST_ID, can_id, 0x100 + can_id, 0x200 + can_id, 0x300 + can_id}
    replies = []
    t0 = time.time()
    while time.time() - t0 < listen:
        msg = ctrl.bus.recv(timeout=0.01)
        if msg is None or msg.arbitration_id in own_ids or len(msg.data) < 8:
            continue
        if getattr(msg, "is_error_frame", False):
            replies.append({"error_frame": True})
            continue
        fb = decode(msg)
        # feedback carries only the low 4 bits of the motor ID
        if fb["id_low4"] == (can_id & 0x0F):
            replies.append(fb)
    return replies


def sniff(ctrl, seconds):
    print(f"Printing every CAN frame for {seconds:.0f} s ...\n")
    t_end = time.time() + seconds
    n = 0
    while time.time() < t_end:
        msg = ctrl.bus.recv(timeout=0.1)
        if msg is not None:
            n += 1
            print(f"  0x{msg.arbitration_id:03X}  {bytes(msg.data).hex(' ')}")
    print(f"\n{n} frame(s).")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--max-id", type=int, default=15, help="highest CAN ID to try (default 15)")
    ap.add_argument("--repeat", type=int, default=3,
                    help="ask each ID this many times (default 3)")
    ap.add_argument("--sniff", type=float, default=0, metavar="SECONDS",
                    help="only print raw frames on the bus for this many seconds")
    ap.add_argument("--bitrate", type=int, default=1_000_000, help="CAN bitrate (default 1 Mbps)")
    ap.add_argument("--channel", type=int, default=0, help="candleLight channel (default 0)")
    args = ap.parse_args()

    ctrl = DamiaoController(channel=args.channel, bitrate=args.bitrate)
    found = {}  # can_id -> {"replies": [...], "max_per_ping": n}
    try:
        if args.sniff:
            sniff(ctrl, args.sniff)
            return
        print(f"Scanning CAN IDs 1..{args.max_id} ({args.repeat} tries each) ...")
        for cid in range(1, args.max_id + 1):
            all_replies, max_per_ping = [], 0
            for _ in range(args.repeat):
                r = ping(ctrl, cid)
                all_replies += r
                max_per_ping = max(max_per_ping, len(r))
            if all_replies:
                found[cid] = {"replies": all_replies, "max_per_ping": max_per_ping}
                print(f"  ID 0x{cid:02X}: answered ({max_per_ping} reply/replies per ping)")
    except KeyboardInterrupt:
        print("\n[Interrupted]")
    finally:
        ctrl.close()

    if args.sniff:
        return

    print("\n=== Motors found ===")
    if not found:
        print("  None. Check: motor power is ON, CAN_H/CAN_L wiring, 120-ohm termination,")
        print("  bitrate (--bitrate), and that IDs are not above --max-id.")
        return

    print(f"  {'CAN ID':<8}{'Master ID(s)':<16}{'angle deg':>10}{'MOS C':>7}{'coil C':>8}  status")
    shared = []
    for cid, info in found.items():
        good = [r for r in info["replies"] if not r.get("error_frame")]
        masters = sorted({r["master_id"] for r in good})
        angles = sorted({round(math.degrees(r["pos"]), 0) for r in good})
        first = good[0] if good else None
        master_txt = ",".join(f"0x{m:03X}" for m in masters)
        if first:
            print(f"  0x{cid:02X}    {master_txt:<16}{math.degrees(first['pos']):>+9.1f}"
                  f"{first['t_mos']:>7}{first['t_rotor']:>8}  {format_status(first['status'])}")
        # signs that more than one motor uses this ID
        if info["max_per_ping"] > 1 or len(masters) > 1 or (angles and angles[-1] - angles[0] > 5) \
                or len(good) < len(info["replies"]):
            shared.append(cid)

    print("\n  (angle uses DM4310 scaling; it is only correct if the model matches)")
    print(f"\n{len(found)} CAN ID(s) answered.")

    if shared:
        print("\n[!] More than one motor seems to answer on: " +
              ", ".join(f"0x{c:02X}" for c in shared))
        print("Give every motor its own ID with set_motor_id.py, with only ONE of the motors")
        print("that share an ID on the bus, e.g. joint1 = 0x01 / 0x11 ... joint8 = 0x08 / 0x18.")
    else:
        print("Every ID has exactly one motor. If motors are missing, check their power and")
        print("CAN wiring, or scan higher IDs with --max-id 127.")


if __name__ == "__main__":
    main()
