#!/usr/bin/env python3
"""Run one TARLAND mission with a moving SITL Rover as the target.

Start Copter and Rover SITL on MAVLink endpoints 14550 and 14560, then run:
    python3 python/tarland_sitl_rover.py

The Rover is armed, driven to the requested starting offset, and moved at the
requested velocity while the Copter follows it. The Rover stops on detected
contact by default; use --keep-moving to observe post-contact drift as well.
"""

import argparse
import os
import sys
import time

from pymavlink import mavutil

from tarland_tools import RoverTarget, Run


def parse_params(items):
    params = {}
    for item in items or []:
        name, value = item.split("=", 1)
        params[name.strip()] = float(value)
    return params


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--drone", default="udp:127.0.0.1:14550")
    parser.add_argument("--rover", default="udp:127.0.0.1:14560")
    parser.add_argument("--drone-sysid", type=int, default=1)
    parser.add_argument("--rover-sysid", type=int, default=2)
    parser.add_argument("--vn", type=float, default=0.6, help="Rover north speed (m/s)")
    parser.add_argument("--ve", type=float, default=0.2, help="Rover east speed (m/s)")
    parser.add_argument("--ahead", type=float, default=15.0, help="Rover start distance ahead (m)")
    parser.add_argument("--takeoff-alt", type=float, default=10.0)
    parser.add_argument("--timeout", type=float, default=300.0)
    parser.add_argument("--set", action="append", metavar="PARAM=VALUE")
    parser.add_argument("--dropout", metavar="START:SECONDS",
                        help="mute target updates for a timed interval after FOLLOW begins")
    parser.add_argument("--keep-moving", action="store_true",
                        help="keep the Rover moving after Copter contact is detected")
    parser.add_argument("--no-plots", action="store_true")
    parser.add_argument("-v", "--verbose", action="store_true")
    parser.add_argument("--out", default=os.path.expanduser("~/Ardupilot/TARLAND_logs/SITL_rover"))
    args = parser.parse_args()

    if args.drone == args.rover:
        parser.error("Copter and Rover must use separate MAVLink endpoints")
    try:
        dropout = tuple(map(float, args.dropout.split(":"))) if args.dropout else None
    except ValueError:
        parser.error("--dropout must be START:SECONDS")
    if dropout and len(dropout) != 2:
        parser.error("--dropout must be START:SECONDS")

    from drone_mavlink import DroneMavlink
    from rover_mavlink import RoverMavlink

    drone = rover = run = None
    try:
        drone = DroneMavlink(args.drone, target_system=args.drone_sysid)
        rover = RoverMavlink(args.rover, target_system=args.rover_sysid)
        target = RoverTarget(rover, args.vn, args.ve)
        out_dir = os.path.join(args.out, time.strftime("%Y%m%d_%H%M%S"))
        run = Run(
            drone, target, "moving_rover", out_dir,
            ahead=args.ahead,
            takeoff_alt=args.takeoff_alt,
            plots=not args.no_plots,
            verbose=args.verbose,
            stop_target_on_contact=not args.keep_moving,
        )

        def policy(ctx):
            if dropout and ctx.state == "FOLLOW" and ctx.t_state >= dropout[0] and ctx.once("dropout"):
                ctx.mute(dropout[1])

        run.setup(parse_params(args.set))
        result = run.fly(policy, timeout=args.timeout)
        passed = result["passed"] and result["ended_by"] == "disarmed"
        print(f"\nResult: {'PASS' if passed else 'FAIL'}")
        print(f"Ended by: {result['ended_by']}")
        print(f"Transitions: {', '.join(result['edges']) or '-'}")
        print(f"Horizontal error at contact: {result['contact_err']} m")
        print(f"Log: {result['csv']}")
        return 0 if passed else 1
    except KeyboardInterrupt:
        print("\nInterrupted; stopping and landing.")
        return 130
    except Exception as exc:
        print(f"\nMoving Rover test failed: {exc!r}", file=sys.stderr)
        return 1
    finally:
        if run is not None:
            try:
                run.finish()
            except Exception as exc:
                print(f"Copter cleanup warning: {exc!r}", file=sys.stderr)
        if rover is not None:
            try:
                rover.stop()
                if rover.is_armed():
                    rover.mav_conn.mav.command_long_send(
                        rover.mav_conn.target_system,
                        rover.mav_conn.target_component,
                        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                        0, 0, 0, 0, 0, 0, 0, 0,
                    )
                    rover.wait_armed(False, 10.0)
            except Exception as exc:
                print(f"Rover cleanup warning: {exc!r}", file=sys.stderr)
            rover.disconnect()
        if drone is not None:
            drone.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
