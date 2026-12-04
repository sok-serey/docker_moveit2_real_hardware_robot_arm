#!/usr/bin/env python3
"""
Read the settings stored inside each Damiao motor and show its status / fault.

  python motor_info.py                 # all motors in the ARM table
  python motor_info.py --ids 1,2       # only some IDs
  python motor_info.py --clear         # also clear latched faults (0xFB)

Nothing moves: the motors stay disabled. Use it to compare motors, e.g. when one
reports OVERVOLT: its UV/OV limits, PMAX/VMAX/TMAX (tell the motor model) and firmware.
"""

import argparse
import os
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import home_position as hp  # noqa: E402
from set_motor_id import read_reg  # noqa: E402
from dm_motor import DamiaoController, DamiaoMotor  # noqa: E402

# Damiao register IDs (RID) and their type: f = float32, u = uint32
REGISTERS = [
    ("UV_Value", 0, "f", "V"),      # under-voltage limit
    ("OV_Value", 29, "f", "V"),     # over-voltage limit
    ("OT_Value", 2, "f", "C"),      # over-temperature limit
    ("OC_Value", 3, "f", ""),       # over-current limit (fraction)
    ("PMAX", 21, "f", "rad"),
    ("VMAX", 22, "f", "rad/s"),
    ("TMAX", 23, "f", "Nm"),
    ("Gr", 20, "f", ""),            # gear ratio
    ("MST_ID", 7, "u", ""),
    ("TIMEOUT", 9, "u", ""),
    ("CTRL_MODE", 10, "u", ""),
    ("hw_ver", 13, "u", ""),
    ("sw_ver", 14, "u", ""),
]


def as_float(u32):
    return struct.unpack("<f", struct.pack("<I", u32))[0]


def guess_model(pmax, vmax, tmax):
    for name, lim in hp.MODEL_LIMITS.items():
        if all(abs(a - b) < 0.05 for a, b in zip(lim, (pmax, vmax, tmax))):
            return name
    return "?"


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ids", default=None, help="CAN IDs, e.g. '1,2' or '1-8' (default: ARM table)")
    ap.add_argument("--clear", action="store_true", help="clear latched faults (0xFB) after reading")
    ap.add_argument("--bitrate", type=int, default=1_000_000)
    ap.add_argument("--channel", type=int, default=0)
    args = ap.parse_args()

    joints = hp.build_joints(args.ids)
    for j in joints:
        j.motor.strict_master = False  # show the motor even if its master ID is not 0x10 + ID
    ctrl = DamiaoController(channel=args.channel, bitrate=args.bitrate)
    rows = []
    try:
        for j in joints:
            m = j.motor
            ctrl.flush_rx()
            alive = ctrl.query_status(m)
            info = {"joint": j.name, "id": j.can_id,
                    "status": m.status_str if alive else "NO ANSWER"}
            if alive:
                for name, rid, typ, _ in REGISTERS:
                    v = read_reg(ctrl, j.can_id, rid)
                    info[name] = None if v is None else (as_float(v) if typ == "f" else v)
            rows.append(info)

        if args.clear:
            for j in joints:
                ctrl.clear_error(j.motor)
            time.sleep(0.1)
            print("Cleared faults (0xFB). Status now:")
            for j in joints:
                ctrl.flush_rx()
                ok = ctrl.query_status(j.motor)
                print(f"  {j.name} (0x{j.can_id:02X}): {j.motor.status_str if ok else 'NO ANSWER'}")
            print()
    finally:
        hp.disable_all(ctrl, joints)
        ctrl.close()

    def fmt(v, unit=""):
        if v is None:
            return "-"
        if isinstance(v, float):
            return f"{v:.2f}{unit}"
        return str(v)

    print(f"{'joint':<8}{'ID':<6}{'status':<14}{'UV':>8}{'OV':>8}{'OT':>7}"
          f"{'PMAX':>7}{'VMAX':>7}{'TMAX':>7}{'Gr':>7}  {'model?':<12}{'MST':<7}{'sw_ver'}")
    for r in rows:
        model = guess_model(r.get("PMAX") or 0, r.get("VMAX") or 0, r.get("TMAX") or 0) \
            if r.get("PMAX") is not None else "-"
        mst = r.get("MST_ID")
        print(f"{r['joint']:<8}{'0x%02X' % r['id']:<6}{r['status']:<14}"
              f"{fmt(r.get('UV_Value')):>8}{fmt(r.get('OV_Value')):>8}{fmt(r.get('OT_Value')):>7}"
              f"{fmt(r.get('PMAX')):>7}{fmt(r.get('VMAX')):>7}{fmt(r.get('TMAX')):>7}"
              f"{fmt(r.get('Gr')):>7}  {model:<12}{('0x%02X' % mst) if mst is not None else '-':<7}"
              f"{fmt(r.get('sw_ver'))}")
    print("\nUV/OV = under/over-voltage limits (V). PMAX/VMAX/TMAX must match the model in the ARM table.")


if __name__ == "__main__":
    main()
