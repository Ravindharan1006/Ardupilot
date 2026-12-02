#!/usr/bin/env python3
"""
tarland_run.py - ONE TARLAND mission for SITL, HITL or flight, with logging + plots.

    SITL, virtual target:   python3 tarland_run.py --conn udp:127.0.0.1:14550
    SITL, rover target:     python3 tarland_run.py --target rover --rover udp:127.0.0.1:14560
    HITL (virtual target):  python3 tarland_run.py --conn <hitl link> --set TLND_DESC_OFS=1.5
    Real flight (target position comes from the platform's own GPS / companion, not from this script):
                            python3 tarland_run.py --target observe --no-takeoff
    Inject one dropout:     --dropout 20:3   (mute the target link for 3 s, 20 s after FOLLOW starts)
"""
import argparse
import os
import sys
import time

import tarland_tools as tt
from tarland_tools import Run


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--conn", default="udp:127.0.0.1:14550")
    ap.add_argument("--rover", default="udp:127.0.0.1:14560")
    ap.add_argument("--target", choices=["virtual", "rover", "observe"], default="virtual")
    ap.add_argument("--vn", type=float, default=0.6)
    ap.add_argument("--ve", type=float, default=0.2)
    ap.add_argument("--ahead", type=float, default=15.0)
    ap.add_argument("--takeoff-alt", type=float, default=10.0)
    ap.add_argument("--timeout", type=float, default=300)
    ap.add_argument("--set", action="append", metavar="PARAM=VALUE")
    ap.add_argument("--dropout", metavar="START:LEN", help="mute the link LEN s, START s into FOLLOW")
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("-v", "--verbose", action="store_true")
    ap.add_argument("--out", default=os.path.expanduser("~/Ardupilot/TARLAND_logs"))
    a = ap.parse_args()

    from drone_mavlink import DroneMavlink
    drone = DroneMavlink(a.conn)
    if a.target == "rover":
        from rover_mavlink import RoverMavlink
        target = tt.RoverTarget(RoverMavlink(a.rover), a.vn, a.ve)
    elif a.target == "observe":
        target = None            # nothing is sent: a real platform / companion publishes FOLLOW_TARGET
    else:
        target = tt.VirtualTarget(a.vn, a.ve)

    drop = tuple(float(x) for x in a.dropout.split(":")) if a.dropout else None

    def policy(c):
        if drop and c.state == "FOLLOW" and c.t_state > drop[0] and c.once("drop"):
            c.mute(drop[1])

    params = {k: float(v) for k, v in (s.split("=") for s in a.set or [])}
    run = Run(drone, target, "mission", os.path.join(a.out, time.strftime("%Y%m%d_%H%M%S")),
              ahead=a.ahead, takeoff_alt=a.takeoff_alt, plots=not a.no_plots, verbose=a.verbose)
    try:
        run.setup(params)
        res = run.fly(policy, expect=[], forbid=[], timeout=a.timeout)
        print("edges:", ", ".join(res["edges"]) or "-", "| contact error:", res["contact_err"], "| ended:", res["ended_by"])
    finally:
        run.finish()


if __name__ == "__main__":
    sys.exit(main())
