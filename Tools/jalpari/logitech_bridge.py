#!/usr/bin/env python3
"""
Logitech Extreme 3D Pro -> ArduSub, no QGC joystick calibration needed.

Reads the stick straight from Linux (/dev/input/jsN) and sends MAVLink MANUAL_CONTROL as the GCS
(system id 255), exactly what QGC would send. QGC stays open for video and telemetry; leave QGC's own
joystick input DISABLED so the two don't fight.

  python3 Tools/jalpari/logitech_bridge.py                          # SITL on this PC (tcp:127.0.0.1:5762)
  python3 Tools/jalpari/logitech_bridge.py --connect tcp:192.168.2.2:5760   # real ROV via the AGX
  python3 Tools/jalpari/logitech_bridge.py --heave lever            # throttle lever for up/down instead of the hat

Axes (same as MATE27 jalpari_updated/config/controls_dual.yaml):
  stick forward/back = forward      stick left/right = sideways      twist = turn
  hat up/down        = up/down      (or --heave lever: throttle lever, middle = hold depth)
Arming in Manual switches to Depth Hold automatically (holds depth AND heading; Manual has no heading
control, so it slowly turns on its own). --no-auto-hold turns that off.
Buttons (index = number printed on the stick - 1) are sent as button bits; what each does is set by the
BTNn_FUNCTION parameters in sub-jalpari.parm:
  2 thumb = Depth Hold     3 = Stabilize     4 = lock pods in drive pose     5 = Manual     6 = lock pods at home
  8 = DISARM (kill)        9 / 10 = gain up / down                           12 = arm / disarm
"""
import argparse
import glob
import os
import struct
import sys
import time

from pymavlink import mavutil

JS_EVENT = struct.Struct("IhBB")   # time ms, value, type, number
JS_BUTTON, JS_AXIS, JS_INIT = 0x01, 0x02, 0x80

AX_LATERAL, AX_FORWARD, AX_TWIST, AX_LEVER, AX_HAT_X, AX_HAT_Y = 0, 1, 2, 3, 4, 5


def find_stick(path):
    if path:
        return path
    for link in sorted(glob.glob("/dev/input/by-id/*Extreme_3D*-joystick")):
        if "-event-" not in link:          # want the jsN node, not the evdev eventN one
            return os.path.realpath(link)
    js = sorted(glob.glob("/dev/input/js*"))
    if js:
        return js[0]
    sys.exit("No joystick found. Plug in the Logitech Extreme 3D Pro (or pass --device /dev/input/jsN).")


def shape(v, deadzone):
    """raw -32767..32767 -> -1..1 with a dead zone that doesn't jump at its edge"""
    x = max(-1.0, min(1.0, v / 32767.0))
    if abs(x) < deadzone:
        return 0.0
    return (abs(x) - deadzone) / (1.0 - deadzone) * (1 if x > 0 else -1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--connect", default="tcp:127.0.0.1:5762", help="MAVLink link to the vehicle")
    ap.add_argument("--device", help="joystick device (default: find the Extreme 3D Pro)")
    ap.add_argument("--heave", choices=["hat", "lever"], default="hat")
    ap.add_argument("--deadzone", type=float, default=0.18, help="our stick's twist rests near -0.12")
    ap.add_argument("--rate", type=float, default=25.0, help="Hz")
    ap.add_argument("--no-auto-hold", dest="auto_hold", action="store_false",
                    help="don't switch to Depth Hold when armed in Manual")
    args = ap.parse_args()

    dev = find_stick(args.device)
    fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
    print(f"joystick: {dev}")
    axes, buttons = [0] * 8, [0] * 16

    print(f"vehicle:  {args.connect} (waiting for heartbeat...)")
    mav = mavutil.mavlink_connection(args.connect, source_system=255, source_component=190)
    mav.wait_heartbeat()
    print(f"connected to system {mav.target_system}. Arm: base button 12 (or QGC). Kill: base button 8. Ctrl-C to stop.")

    period = 1.0 / args.rate
    last_hb = last_print = 0.0
    was_armed = False
    while True:
        t0 = time.time()
        try:
            while True:
                data = os.read(fd, JS_EVENT.size * 32)
                if not data:
                    break
                for i in range(0, len(data) - JS_EVENT.size + 1, JS_EVENT.size):
                    _, value, etype, num = JS_EVENT.unpack_from(data, i)
                    etype &= ~JS_INIT
                    if etype == JS_AXIS and num < len(axes):
                        axes[num] = value
                    elif etype == JS_BUTTON and num < len(buttons):
                        buttons[num] = value
        except BlockingIOError:
            pass
        except OSError:
            sys.exit("Joystick unplugged. Stopping (the vehicle's own failsafe takes over).")

        fwd = -shape(axes[AX_FORWARD], args.deadzone)        # push forward = negative raw
        lat = shape(axes[AX_LATERAL], args.deadzone)
        yaw = shape(axes[AX_TWIST], args.deadzone)
        if args.heave == "hat":
            up = -axes[AX_HAT_Y] / 32767.0                    # hat up = negative raw
        else:
            up = -shape(axes[AX_LEVER], 0.08)                 # lever forward = up, middle = hold
        bits = sum(1 << i for i, b in enumerate(buttons) if b)

        mav.mav.manual_control_send(mav.target_system,
                                    int(fwd * 1000), int(lat * 1000), int(500 + up * 500), int(yaw * 1000), bits)
        now = time.time()
        if now - last_hb > 1.0:
            mav.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            last_hb = now
        while True:                              # drain the link; watch for arming
            msg = mav.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_type() == "HEARTBEAT" and msg.get_srcComponent() == 1:
                is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                # just armed in Manual: switch to Depth Hold (holds depth + heading), like the team sim does
                if is_armed and not was_armed and msg.custom_mode == 19 and args.auto_hold:
                    mav.mav.set_mode_send(mav.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 2)
                    print("\narmed -> Depth Hold (button 5 for Manual, 3 for Stabilize)")
                was_armed = is_armed
        if now - last_print > 1.0:
            pressed = [i + 1 for i, b in enumerate(buttons) if b]
            print(f"\rfwd {fwd:+.2f}  side {lat:+.2f}  up {up:+.2f}  turn {yaw:+.2f}  buttons {pressed or '-'}      ",
                  end="", flush=True)
            last_print = now
        time.sleep(max(0.0, period - (time.time() - t0)))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nstopped")
