#!/usr/bin/env python3
"""
Change the CAN ID (and master ID) of one Damiao motor and save it in the motor.

  python set_motor_id.py --old 0x02 --new 0x01 --master 0x11

Steps: read the motor's current IDs, write the new master ID (register 7) and CAN ID
(register 8), save to flash (0xAA), then check the motor answers on the new ID.
The motor must be DISABLED (it is after power-on). Nothing moves.

Use IDs 1..15 (0x01..0x0F): the dm_motor feedback decoder only reads the low 4 bits
of the ID. A common choice is CAN ID 0x0N with master ID 0x1N.

Tip: if several motors share the same ID, connect only ONE of them while changing it.
"""

import argparse
import os
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from dm_motor import DamiaoController  # noqa: E402
from dm_motor.constants import BROADCAST_ID, CMD_QUERY_STATUS  # noqa: E402

RID_MST_ID = 7   # master ID: the CAN ID the motor answers on
RID_ESC_ID = 8   # the motor's own CAN ID
CMD_READ = 0x33
CMD_WRITE = 0x55
CMD_SAVE = 0xAA


def as_int(text):
    return int(text, 0)  # accepts 0x02, 2, 0b10 ...


def _send(ctrl, can_id, cmd, rid, value=0):
    data = [can_id & 0xFF, (can_id >> 8) & 0xFF, cmd, rid] + list(struct.pack("<I", value))
    ctrl.flush_rx()
    ctrl.send_cmd(BROADCAST_ID, data)


def _wait_reply(ctrl, can_ids, cmd, rid, timeout=0.2):
    """Wait for the motor's echo [id_l, id_h, cmd, rid, value]; return value or None.

    can_ids: IDs the echo may carry. After writing a new CAN ID the motor switches
    at once and answers with the NEW ID, so both old and new are accepted.
    """
    if isinstance(can_ids, int):
        can_ids = (can_ids,)
    t0 = time.time()
    while time.time() - t0 < timeout:
        msg = ctrl.bus.recv(timeout=0.02)
        if msg is None or msg.arbitration_id == BROADCAST_ID or len(msg.data) < 8:
            continue  # nothing, or our own frame echoed back by the adapter
        d = msg.data
        if (d[0] | (d[1] << 8)) in can_ids and d[2] == cmd and d[3] == rid:
            return struct.unpack("<I", bytes(d[4:8]))[0]
    return None


def read_reg(ctrl, can_id, rid, tries=3):
    for _ in range(tries):
        _send(ctrl, can_id, CMD_READ, rid)
        v = _wait_reply(ctrl, can_id, CMD_READ, rid)
        if v is not None:
            return v
    return None


def write_reg(ctrl, can_id, rid, value, tries=3):
    accept = (can_id, value) if rid == RID_ESC_ID else (can_id,)
    for _ in range(tries):
        _send(ctrl, can_id, CMD_WRITE, rid, value)
        v = _wait_reply(ctrl, accept, CMD_WRITE, rid)
        if v is not None:
            return v == value
        if rid == RID_ESC_ID and read_reg(ctrl, value, RID_ESC_ID, tries=1) == value:
            return True  # echo lost, but the motor already answers on the new ID
    return False


def save_params(ctrl, can_id):
    data = [can_id & 0xFF, (can_id >> 8) & 0xFF, CMD_SAVE, 0x01, 0, 0, 0, 0]
    ctrl.flush_rx()
    ctrl.send_cmd(BROADCAST_ID, data)
    time.sleep(0.5)  # flash write


def answers_on(ctrl, can_id, tries=3):
    """True if a motor sends status feedback when asked on this ID."""
    for _ in range(tries):
        ctrl.flush_rx()
        ctrl.send_cmd(BROADCAST_ID, [can_id & 0xFF, (can_id >> 8) & 0xFF, CMD_QUERY_STATUS, 0, 0, 0, 0, 0])
        t0 = time.time()
        while time.time() - t0 < 0.06:
            msg = ctrl.bus.recv(timeout=0.01)
            own = (BROADCAST_ID, can_id, 0x100 + can_id, 0x200 + can_id, 0x300 + can_id)
            if (msg is not None and msg.arbitration_id not in own and len(msg.data) >= 8
                    and (msg.data[0] & 0x0F) == (can_id & 0x0F)):
                return True
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--old", type=as_int, required=True, help="current CAN ID, e.g. 0x02")
    ap.add_argument("--new", type=as_int, required=True, help="new CAN ID, e.g. 0x01")
    ap.add_argument("--master", type=as_int, default=None,
                    help="new master ID (default: 0x10 + new CAN ID)")
    ap.add_argument("-y", "--yes", action="store_true", help="do not ask for confirmation")
    ap.add_argument("--bitrate", type=int, default=1_000_000, help="CAN bitrate (default 1 Mbps)")
    ap.add_argument("--channel", type=int, default=0, help="candleLight channel (default 0)")
    args = ap.parse_args()

    new_master = args.master if args.master is not None else 0x10 + args.new
    for label, v in (("--new", args.new), ("--master", new_master)):
        if not 1 <= v <= 0x7FF:
            sys.exit(f"[Error] {label} must be between 0x01 and 0x7FF")
    if args.new > 0x0F:
        print("[Warning] CAN IDs above 0x0F are not supported by dm_motor's feedback decoder.")
    if new_master == args.new:
        sys.exit("[Error] master ID must be different from the CAN ID")

    ctrl = DamiaoController(channel=args.channel, bitrate=args.bitrate)
    try:
        cur_esc = read_reg(ctrl, args.old, RID_ESC_ID)
        cur_mst = read_reg(ctrl, args.old, RID_MST_ID)
        if cur_esc is None:
            sys.exit(f"[Error] No motor answers on ID 0x{args.old:02X}. Run scan_motors.py first.")
        print(f"Motor found:  CAN ID 0x{cur_esc:02X}, master ID 0x{cur_mst or 0:03X}")
        print(f"Change to:    CAN ID 0x{args.new:02X}, master ID 0x{new_master:03X}")

        if args.new != args.old and answers_on(ctrl, args.new):
            sys.exit(f"[Error] Another motor already uses ID 0x{args.new:02X}. Pick a free ID.")

        if not args.yes and input("Write and save? [y/N]: ").strip().lower() != "y":
            print("Cancelled, nothing changed.")
            return

        ctrl.send_cmd(args.old, [0xFF] * 7 + [0xFD])  # make sure it is disabled
        time.sleep(0.05)

        if not write_reg(ctrl, args.old, RID_MST_ID, new_master):
            sys.exit("[Error] Writing the master ID failed. Nothing was saved.")
        if not write_reg(ctrl, args.old, RID_ESC_ID, args.new):
            sys.exit("[Error] Writing the CAN ID failed. Nothing was saved; power-cycle the motor.")

        # Save to flash. The new ID is normally active already; send on the old one too.
        if args.new != args.old:
            save_params(ctrl, args.new)
        save_params(ctrl, args.old)

        time.sleep(0.2)
        if answers_on(ctrl, args.new):
            print(f"[OK] Motor now answers on CAN ID 0x{args.new:02X} (master 0x{new_master:03X}).")
        else:
            print("[Info] Saved. The new ID may only be active after a power cycle.")
        print("Turn the motor power off and on, then run scan_motors.py to confirm.")
    finally:
        ctrl.close()


if __name__ == "__main__":
    main()
