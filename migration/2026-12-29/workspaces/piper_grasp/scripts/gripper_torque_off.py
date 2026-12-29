#!/usr/bin/env python3
"""PiPER CAN gripper driver OFF with feedback verification; does not move arm joints.

Usage:
  python gripper_torque_off.py               # READ-ONLY status
  python gripper_torque_off.py --disable     # DISABLE gripper motor (can release held object)
"""
import argparse
import sys
import time


def read_feedback(p):
    msg = p.GetArmGripperMsgs()
    t = float(getattr(msg, 'time_stamp', 0.0))
    if t <= 0:
        return None, t
    s = msg.gripper_state
    enabled = bool(s.foc_status.driver_enable_status)
    return enabled, t


def wait_fresh(p, prior_time=-1.0, timeout=4.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        enabled, stamp = read_feedback(p)
        if enabled is not None and stamp > prior_time:
            return enabled, stamp
        time.sleep(0.08)
    return None, None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--can', default='piper_can')
    parser.add_argument('--disable', action='store_true', help='Disable gripper driver. Held objects may drop.')
    args = parser.parse_args()

    from piper_sdk import C_PiperInterface_V2
    p = C_PiperInterface_V2(can_name=args.can, judge_flag=False)
    p.ConnectPort()
    enabled, before_stamp = wait_fresh(p)
    if enabled is None:
        raise RuntimeError('No fresh CAN gripper feedback. Check CAN interface and device.')
    print(f'[GRIPPER] Driver enabled before: {enabled}', flush=True)
    print(f'[ARM] 6 joint enabled statuses (read-only): {p.GetArmEnableStatus()}', flush=True)

    if not args.disable:
        print('[READ ONLY] Add --disable to turn off gripper motor.')
        return
    if not enabled:
        print('[OK] Gripper driver is already disabled.')
        return

    # 0x00 = disable gripper motor; 0 = zero torque request. This is NOT a grasp angle command.
    # Do not use EnableArm()/EnablePiper(); all 6 arm axes stay in their original state.
    p.GripperCtrl(0, 0, 0x00, 0)
    final = None
    end = time.monotonic() + 4.0
    last_stamp = before_stamp
    while time.monotonic() < end:
        enabled, stamp = wait_fresh(p, prior_time=last_stamp, timeout=0.6)
        if stamp is not None:
            last_stamp = stamp
            final = enabled
            if final is False:
                break
    if final is not False:
        raise RuntimeError(f'Gripper OFF NOT confirmed. Latest driver_enabled={final!r}.')
    print('[OK] GRIPPER TORQUE OFF CONFIRMED', flush=True)
    print(f'[ARM] 6 joint enabled statuses (read-only): {p.GetArmEnableStatus()}', flush=True)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except Exception as exc:
        print(f'[ERROR] {exc}', file=sys.stderr, flush=True)
        sys.exit(1)
