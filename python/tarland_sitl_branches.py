#!/usr/bin/env python3
"""
tarland_sitl_branches.py - exercise every edge of the TARLAND state diagram in SITL.

Each scenario flies the copter into TARLAND, injects ONE failure on the target link (mute it, make it
jump, change the target's velocity ...) and checks that the firmware takes the expected branch of the
diagram - and no illegal one. All 17 edges of the diagram are covered (see --list).

SITL with two vehicles (copter + rover):
    sim_vehicle.py -v ArduCopter -I0 --sysid 1 --console --map          # MAVProxy out: udp 14550
    sim_vehicle.py -v Rover      -I1 --sysid 2                          # MAVProxy out: udp 14560
    python3 tarland_sitl_branches.py --target rover
With one vehicle only:  python3 tarland_sitl_branches.py --target virtual
Checking this script without any simulator:  python3 tarland_sitl_branches.py --fake

Examples
    --list                       what is tested and which edge each scenario covers
    -s follow_loss -s hold_abort run only these
    --edge "FOLLOW->HOLD"        run the scenarios that cover this edge
    --step                       ask before every scenario (Enter = run, s = skip, q = quit)
    --set TLND_LOSS_TOL=0.2      override a parameter for every scenario (restored afterwards)
    --repeat 3 --stop-on-fail    repeat the selection, stop at the first failure
"""

import argparse
import json
import os
import sys
import time

import tarland_tools as tt
from tarland_tools import EDGE_LABEL, Run

BAD = ["HOLD", "ABORT", "RECOVERY", "LAND"]     # states a clean landing must never visit


# ---------------------------------------------------------------------------
# Policies: called every tick. ctx.state / ctx.t_state tell where the firmware is.
# ---------------------------------------------------------------------------

def p_nominal(c):
    pass


def p_no_target(c):
    c.mute()                                             # the target never arrives


def p_acq_loss(c):
    if c.state == "TARGET_ACQ" and c.once("x"):
        c.mute(3.0)                                      # lost while still validating


def p_follow_loss(c):
    if c.state == "FOLLOW" and c.t_state > 2 and c.once("x"):
        c.mute(3.0)                                      # longer than TRK_TMO + LOSS_TOL, shorter than HOLD_TMO


def p_hold_abort(c):
    if c.state == "FOLLOW" and c.t_state > 2 and c.once("x"):
        c.mute()                                         # silent until the firmware gives up (HOLD_TMO)
    if c.state == "RECOVERY":
        c.unmute()


def p_glitch(c):
    if c.state == "FOLLOW" and c.t_state > 2 and c.once("a"):
        c.mute(0.9)                                      # ~1.2 s gap: invalid for only ~0.2 s < LOSS_TOL
    if c.state == "DESCENT" and c.t_state > 1 and c.once("b"):
        c.mute(0.9)


def p_approach_jump(c):
    if c.state == "APPROACH" and c.t_state > 0.3 and c.once("x"):
        c.shift(0, 15)                                   # > INT_DIST * APP_HYST


def p_descent_jump(c):
    if c.state == "DESCENT" and c.t_state > 0.5 and c.once("x"):
        c.shift(0, 5)                                    # > DESC_XYMX + XY_TOL


def p_terminal_loss(c):
    if c.state == "TERMINAL" and c.t_state > 0.5 and c.once("x"):
        c.mute()
    if c.state == "RECOVERY":
        c.unmute()


def p_terminal_drift(c):
    if c.state == "TERMINAL" and c.t_state > 0.5 and c.once("x"):
        c.shift(0, 4)                                    # > ABRT_XY + XY_TOL


def p_terminal_glitch(c):
    if c.state == "TERMINAL" and c.t_state > 0.5 and c.once("x"):
        c.mute(1.3)                                      # shorter than TERM_LOST: must NOT abort


def p_retry(c):
    if c.state == "FOLLOW" and c.t_state > 1:
        c.mute()
    if c.state == "RECOVERY":
        c.unmute()


def p_maneuver(c):
    if c.state == "FOLLOW" and c.t_state > 3 and c.once("a"):
        c.set_target_velocity(0.2, -0.6)                 # target turns while being followed
    if c.state == "DESCENT" and c.t_state > 2 and c.once("b"):
        c.set_target_velocity(-0.3, 0.4)                 # and again during the descent


E = lambda s: [tuple(x.strip() for x in e.split(">")) for e in s.split(",")]
LAND_PATH = "INITIALIZE>TARGET_ACQ, TARGET_ACQ>FOLLOW, FOLLOW>APPROACH, APPROACH>DESCENT, DESCENT>TERMINAL, TERMINAL>TOUCHDOWN"

# name, what it proves, policy, expected edges, forbidden states, parameter overrides, timeout
SCENARIOS = [
    ("full_landing", "nominal landing", p_nominal, E(LAND_PATH), BAD, {}, 240),
    ("no_target", "init timeout -> abort -> recovery -> emergency LAND", p_no_target,
     E("INITIALIZE>ABORT, ABORT>RECOVERY, RECOVERY>LAND"), [], {}, 120),
    ("acq_loss", "target lost while acquiring, then back", p_acq_loss,
     E("TARGET_ACQ>HOLD, HOLD>FOLLOW"), [], {"TLND_TRK_OK": 3.0}, 90),
    ("follow_loss", "3 s loss in FOLLOW: HOLD then FOLLOW", p_follow_loss,
     E("FOLLOW>HOLD, HOLD>FOLLOW"), [], {}, 90),
    ("hold_abort", "loss beyond HOLD_TMO: ABORT, RECOVERY, retry", p_hold_abort,
     E("FOLLOW>HOLD, HOLD>ABORT, ABORT>RECOVERY, RECOVERY>FOLLOW"), [], {}, 150),
    ("approach_unstable", "target jumps 15 m in APPROACH", p_approach_jump,
     E("FOLLOW>APPROACH, APPROACH>HOLD, HOLD>FOLLOW"), [], {}, 150),
    ("descent_unsafe", "target jumps 5 m in DESCENT", p_descent_jump,
     E("APPROACH>DESCENT, DESCENT>HOLD, HOLD>FOLLOW"), [], {}, 180),
    ("terminal_loss", "target lost in TERMINAL: ABORT, retry", p_terminal_loss,
     E("DESCENT>TERMINAL, TERMINAL>ABORT, ABORT>RECOVERY, RECOVERY>FOLLOW"), [], {}, 240),
    ("terminal_drift", "target drifts 4 m in TERMINAL: unsafe touchdown", p_terminal_drift,
     E("DESCENT>TERMINAL, TERMINAL>ABORT, ABORT>RECOVERY"), [], {}, 240),
    ("retry_exhausted", "MAX_RETRY used up: second RECOVERY -> LAND", p_retry,
     E("HOLD>ABORT, ABORT>RECOVERY, RECOVERY>FOLLOW, RECOVERY>LAND"), [],
     {"TLND_MAX_RETRY": 1, "TLND_HOLD_TMO": 3.0}, 240),
    ("glitch_tolerance", "1.2 s gaps in FOLLOW and DESCENT are ridden out (LOSS_TOL)", p_glitch,
     E("TERMINAL>TOUCHDOWN"), BAD, {}, 240),
    ("terminal_glitch", "1.3 s gap in TERMINAL is ridden out (TERM_LOST)", p_terminal_glitch,
     E("TERMINAL>TOUCHDOWN"), BAD, {}, 240),
    ("maneuver", "landing on a target that changes direction", p_maneuver,
     E("TERMINAL>TOUCHDOWN"), BAD, {}, 300),
]


def parse_set(items):
    out = {}
    for it in items or []:
        k, v = it.split("=")
        out[k.strip()] = float(v)
    return out


def edge_str(e):
    return f"{e[0]}->{e[1]}"


def pick(args):
    names = {s[0] for s in SCENARIOS}
    chosen = SCENARIOS
    if args.scenario:
        bad = [n for n in args.scenario if n not in names]
        if bad:
            sys.exit(f"unknown scenario(s): {', '.join(bad)} (see --list)")
        chosen = [s for s in SCENARIOS if s[0] in args.scenario]
    if args.edge:
        chosen = [s for s in chosen if any(edge_str(e) == args.edge.replace(" ", "") for e in s[3])]
        if not chosen:
            sys.exit(f"no scenario covers {args.edge}")
    return chosen


def list_scenarios():
    print(f"{'scenario':<18} what it checks / edges it must produce")
    for name, doc, _p, expect, forbid, params, _t in SCENARIOS:
        print(f"{name:<18} {doc}")
        print(f"{'':<18}   {', '.join(edge_str(e) for e in expect)}"
              + (f"   [never: {', '.join(forbid)}]" if forbid else "")
              + (f"   [params: {params}]" if params else ""))
    covered = {e for s in SCENARIOS for e in s[3]}
    print("\nDiagram edges without a scenario:",
          [edge_str(e) for e in EDGE_LABEL if e not in covered] or "none")


def build(args):
    if args.fake:
        import tarland_selftest as st
        clock = st.FakeClock()
        clock.install()
        drone = st.FakeDrone(clock)
        target = (tt.RoverTarget(st.FakeRover(clock), args.vn, args.ve) if args.target == "rover"
                  else tt.VirtualTarget(args.vn, args.ve))
        return drone, target
    from drone_mavlink import DroneMavlink
    drone = DroneMavlink(args.drone)
    if args.target == "rover":
        from rover_mavlink import RoverMavlink
        return drone, tt.RoverTarget(RoverMavlink(args.rover), args.vn, args.ve)
    return drone, tt.VirtualTarget(args.vn, args.ve)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--target", choices=["virtual", "rover"], default="virtual")
    ap.add_argument("--drone", default="udp:127.0.0.1:14550")
    ap.add_argument("--rover", default="udp:127.0.0.1:14560")
    ap.add_argument("-s", "--scenario", action="append")
    ap.add_argument("--edge", help='only scenarios covering this edge, e.g. "FOLLOW->HOLD"')
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--step", action="store_true", help="ask before each scenario")
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--stop-on-fail", action="store_true")
    ap.add_argument("--set", action="append", metavar="PARAM=VALUE", help="parameter override for every scenario")
    ap.add_argument("--vn", type=float, default=0.6, help="target velocity north (m/s)")
    ap.add_argument("--ve", type=float, default=0.2, help="target velocity east (m/s)")
    ap.add_argument("--ahead", type=float, default=15.0, help="target start distance north of the copter (m)")
    ap.add_argument("--takeoff-alt", type=float, default=10.0)
    ap.add_argument("--keep-moving", action="store_true", help="do not stop the target at ground contact")
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("-v", "--verbose", action="store_true", help="print every tick")
    ap.add_argument("--out", default=os.path.expanduser("~/Ardupilot/TARLAND_logs/SITL_branches"))
    ap.add_argument("--fake", action="store_true", help="use the built-in fake vehicles (script self-test)")
    args = ap.parse_args()

    if args.list:
        return list_scenarios() or 0
    plan = pick(args)
    extra = parse_set(args.set)
    drone, target = build(args)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    out = os.path.join(args.out, stamp)
    results = []

    for rep in range(args.repeat):
        for name, doc, policy, expect, forbid, params, timeout in plan:
            label = name if args.repeat == 1 else f"{name}_{rep + 1}"
            print(f"\n{'=' * 78}\n{label}: {doc}\n  expects {', '.join(edge_str(e) for e in expect)}\n{'=' * 78}")
            if args.step:
                a = input("  [Enter]=run  s=skip  q=quit > ").strip().lower()
                if a == "q":
                    break
                if a == "s":
                    continue
            run = Run(drone, target, label, out, ahead=args.ahead, takeoff_alt=args.takeoff_alt,
                      plots=not args.no_plots, verbose=args.verbose, stop_target_on_contact=not args.keep_moving)
            try:
                run.setup({**params, **extra})
                res = run.fly(policy, expect, forbid, timeout=timeout)
            except KeyboardInterrupt:
                run.finish()
                print("interrupted")
                break
            except Exception as exc:
                res = dict(name=label, passed=False, problems=[f"exception: {exc!r}"], ended_by="error",
                           edges=[], contact_err=None, final_err=None, csv=run.prefix + ".csv")
                print(f"  ERROR: {exc!r}")
            finally:
                run.finish()
            results.append(res)
            print(f"\n  >>> {'PASS' if res['passed'] else 'FAIL'}  {label}  {'; '.join(res['problems'])}"
                  f"   (ended: {res['ended_by']})")
            if not res["passed"] and args.stop_on_fail:
                break
        else:
            continue
        break

    # ---- report ----
    covered = {tuple(e.split("->")) for r in results if r["passed"] for e in r["edges"]}
    print(f"\n{'#' * 78}\nSUMMARY ({len(results)} run)\n{'#' * 78}")
    for r in results:
        ce = "" if r["contact_err"] is None else f"  contact error {r['contact_err']:.2f} m"
        print(f"  {'PASS' if r['passed'] else 'FAIL'}  {r['name']:<22}{ce}  {'; '.join(r['problems'])}")
    print("\nDiagram edges seen by passing scenarios:")
    for e, label in EDGE_LABEL.items():
        print(f"  [{'x' if e in covered else ' '}] {edge_str(e):<28} {label}")
    miss = [edge_str(e) for e in EDGE_LABEL if e not in covered]
    print(f"\n{len(EDGE_LABEL) - len(miss)}/{len(EDGE_LABEL)} edges verified, "
          f"{sum(r['passed'] for r in results)}/{len(results)} scenarios passed. Logs: {out}")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "summary.json"), "w") as f:
        json.dump({"results": results, "unverified_edges": miss}, f, indent=2)
    return 0 if results and all(r["passed"] for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
