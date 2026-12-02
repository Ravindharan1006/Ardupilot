#!/usr/bin/env python3
"""
TARLAND_SITL_state_tests.py

Drives ArduPilot SITL through every edge of the TARLAND state machine and
reports PASS/FAIL per scenario, with the same CSV + plot logging as the HITL
script.

How it works
    * One scenario = fresh takeoff -> TARLAND -> a "target policy" that sends,
      mutes or moves the target at the right moment -> check which state
      transitions the firmware reported.
    * Transitions are read from the firmware's own "TL: FROM -> TO (event)"
      STATUSTEXT lines (authoritative). TL_STATE named floats are used for the
      live state and as a fallback if a text line was lost.
    * Every observed transition must be a legal edge of the design diagram, and
      each scenario lists the edges it must produce and the ones it must NOT.
    * The target is sent with DroneMavlink.follow_target(), the same call as the
      HITL and flight scripts.

Run SITL at real-time speed (no --speedup): the script's timers are wall-clock,
the firmware's are simulation time.

Examples
    python3 TARLAND_SITL_state_tests.py --list
    python3 TARLAND_SITL_state_tests.py                      # all scenarios
    python3 TARLAND_SITL_state_tests.py -s full_landing -s hold_to_abort
"""

import os

os.environ.setdefault("MAVLINK20", "1")

import argparse
import csv
import json
import math
import re
import time
from datetime import datetime

import matplotlib

matplotlib.use("Agg")

from pymavlink import mavutil

from drone_mavlink import DroneMavlink
from rover_mavlink import RoverMavlink
from HITL_Moving_target_GPS_Log_v2 import (
    STATE_NAMES,
    LOG_FIELDS,
    diag_values,
    read_param,
    save_timeline_plot,
    save_trajectory_plot,
)

DT = 0.2  # 5 Hz target rate

# --------------------------------------------------------------------------
# State machine definition (mirrors mode_tarland_fsm.h)
# --------------------------------------------------------------------------

DIAGRAM_EDGES = [
    ("INITIALIZE", "TARGET_ACQ"),
    ("INITIALIZE", "ABORT"),
    ("TARGET_ACQ", "FOLLOW"),
    ("TARGET_ACQ", "HOLD"),
    ("FOLLOW", "APPROACH"),
    ("FOLLOW", "HOLD"),
    ("APPROACH", "DESCENT"),
    ("APPROACH", "HOLD"),
    ("DESCENT", "TERMINAL"),
    ("DESCENT", "HOLD"),
    ("TERMINAL", "TOUCHDOWN"),
    ("TERMINAL", "ABORT"),
    ("HOLD", "FOLLOW"),
    ("HOLD", "ABORT"),
    ("ABORT", "RECOVERY"),
    ("RECOVERY", "FOLLOW"),
    ("RECOVERY", "LAND"),
]
# ADDED edge: ground contact detected in any airborne state
for _s in ("TARGET_ACQ", "FOLLOW", "APPROACH", "DESCENT", "HOLD", "ABORT", "RECOVERY"):
    DIAGRAM_EDGES.append((_s, "TOUCHDOWN"))
LEGAL_EDGES = set(DIAGRAM_EDGES)
DIAGRAM_17 = DIAGRAM_EDGES[:17]  # the edges drawn in the diagram

TRANSITION_RE = re.compile(r"TL: (\w+) -> (\w+) \((.*?)\)")


# --------------------------------------------------------------------------
# Scenario context and target policies
# --------------------------------------------------------------------------

class Ctx:
    """What a policy can see and change on every tick."""

    def __init__(self):
        self.state = "INITIALIZE"
        self.state_t0 = time.monotonic()
        self.t0 = time.monotonic()
        self.muted = False
        self.mute_until = 0.0
        self.shift_n = 0.0
        self.shift_e = 0.0
        self.flags = set()

    @property
    def t(self):
        return time.monotonic() - self.t0

    @property
    def t_state(self):
        return time.monotonic() - self.state_t0

    def once(self, key):
        """True the first time it is called with this key."""
        if key in self.flags:
            return False
        self.flags.add(key)
        return True

    def mute_for(self, seconds):
        self.mute_until = time.monotonic() + seconds

    @property
    def sending(self):
        return not self.muted and time.monotonic() >= self.mute_until


def pol_nominal(c):
    pass


def pol_no_target(c):
    c.muted = True


def pol_acq_loss(c):
    # Stop as soon as TARGET_ACQ is entered; TRK_OK is raised to 3 s so the
    # firmware is still in ACQ when the target goes stale.
    if c.state == "TARGET_ACQ" and c.once("drop"):
        c.mute_for(3.0)


def pol_follow_loss(c):
    if c.state == "FOLLOW" and c.t_state > 2.0 and c.once("drop"):
        c.mute_for(3.0)          # > TRK_TMO + LOSS_TOL, < HOLD_TMO


def pol_hold_timeout(c):
    if c.state == "FOLLOW" and c.t_state > 2.0 and c.once("drop"):
        c.muted = True           # silent until the firmware reaches RECOVERY
    if c.state == "RECOVERY":
        c.muted = False


def pol_glitch(c):
    # ~1.2 s gap = just over TRK_TMO (1.0 s) -> target invalid for ~0.2 s,
    # which is below LOSS_TOL (0.5 s): the firmware must NOT go to HOLD.
    if c.state == "FOLLOW" and c.t_state > 2.0 and c.once("g1"):
        c.mute_for(0.9)
    if c.state == "DESCENT" and c.t_state > 1.0 and c.once("g2"):
        c.mute_for(0.9)


def pol_approach_jump(c):
    if c.state == "APPROACH" and c.t_state > 0.3 and c.once("jump"):
        c.shift_e += 15.0        # > INT_DIST * APP_HYST


def pol_descent_jump(c):
    if c.state == "DESCENT" and c.t_state > 0.5 and c.once("jump"):
        c.shift_e += 5.0         # > DESC_XYMX + XY_TOL


def pol_terminal_loss(c):
    if c.state == "TERMINAL" and c.t_state > 0.5 and c.once("drop"):
        c.muted = True
    if c.state == "RECOVERY":
        c.muted = False


def pol_terminal_drift(c):
    if c.state == "TERMINAL" and c.t_state > 0.5 and c.once("jump"):
        c.shift_e += 4.0         # > ABRT_XY + XY_TOL


def pol_retry_exhaust(c):
    # Every time FOLLOW is reached, kill the target until the firmware reaches
    # RECOVERY; with TLND_MAX_RETRY = 1 the second RECOVERY must go to LAND.
    if c.state == "FOLLOW" and c.t_state > 1.0:
        c.muted = True
    if c.state == "RECOVERY":
        c.muted = False


class Scenario:
    def __init__(self, name, title, policy, expect, forbid_to=(), params=None, timeout=240.0, settle=3.0):
        self.name = name
        self.title = title
        self.policy = policy
        self.expect = list(expect)        # edges that MUST be seen
        self.forbid_to = set(forbid_to)   # states that must NEVER be entered
        self.params = params or {}        # temporary firmware parameter overrides
        self.timeout = timeout            # wall-clock seconds in TARLAND
        self.settle = settle              # seconds to keep running after the last expected edge


SCENARIOS = [
    Scenario(
        "full_landing", "Nominal landing on a stationary target",
        pol_nominal,
        expect=[("INITIALIZE", "TARGET_ACQ"), ("TARGET_ACQ", "FOLLOW"), ("FOLLOW", "APPROACH"),
                ("APPROACH", "DESCENT"), ("DESCENT", "TERMINAL"), ("TERMINAL", "TOUCHDOWN")],
        forbid_to=["HOLD", "ABORT", "RECOVERY", "LAND"],
    ),
    Scenario(
        "no_target_init", "No target ever sent: init timeout, abort, recovery, emergency LAND",
        pol_no_target,
        expect=[("INITIALIZE", "ABORT"), ("ABORT", "RECOVERY"), ("RECOVERY", "LAND")],
        timeout=120.0,
    ),
    Scenario(
        "acq_loss", "Target lost while still acquiring, then returns",
        pol_acq_loss,
        expect=[("TARGET_ACQ", "HOLD"), ("HOLD", "FOLLOW")],
        params={"TLND_TRK_OK": 3.0},
        timeout=90.0,
    ),
    Scenario(
        "follow_loss_recover", "3 s target loss in FOLLOW: HOLD, then tracking recovered",
        pol_follow_loss,
        expect=[("FOLLOW", "HOLD"), ("HOLD", "FOLLOW")],
        timeout=90.0,
    ),
    Scenario(
        "hold_to_abort", "Target gone past HOLD timeout: ABORT, RECOVERY, retry landing",
        pol_hold_timeout,
        expect=[("FOLLOW", "HOLD"), ("HOLD", "ABORT"), ("ABORT", "RECOVERY"), ("RECOVERY", "FOLLOW")],
        timeout=150.0,
    ),
    Scenario(
        "glitch_tolerance", "~1.2 s dropouts in FOLLOW and DESCENT are tolerated (no HOLD) and the landing completes",
        pol_glitch,
        expect=[("TERMINAL", "TOUCHDOWN")],
        forbid_to=["HOLD", "ABORT", "RECOVERY", "LAND"],
    ),
    Scenario(
        "approach_unstable", "Target jumps 15 m during APPROACH: HOLD, then FOLLOW again",
        pol_approach_jump,
        expect=[("FOLLOW", "APPROACH"), ("APPROACH", "HOLD"), ("HOLD", "FOLLOW")],
        timeout=150.0,
    ),
    Scenario(
        "descent_unsafe", "Target jumps 5 m during DESCENT: HOLD, then FOLLOW again",
        pol_descent_jump,
        expect=[("APPROACH", "DESCENT"), ("DESCENT", "HOLD"), ("HOLD", "FOLLOW")],
        timeout=180.0,
    ),
    Scenario(
        "terminal_loss", "Target lost in TERMINAL: ABORT, RECOVERY, retry",
        pol_terminal_loss,
        expect=[("DESCENT", "TERMINAL"), ("TERMINAL", "ABORT"), ("ABORT", "RECOVERY"), ("RECOVERY", "FOLLOW")],
        timeout=240.0,
    ),
    Scenario(
        "terminal_drift", "Target drifts 4 m in TERMINAL: ABORT (unsafe touchdown)",
        pol_terminal_drift,
        expect=[("DESCENT", "TERMINAL"), ("TERMINAL", "ABORT"), ("ABORT", "RECOVERY")],
        timeout=240.0,
    ),
    Scenario(
        "retry_exhausted", "Retry budget used up (MAX_RETRY=1): second RECOVERY goes to LAND",
        pol_retry_exhaust,
        expect=[("HOLD", "ABORT"), ("RECOVERY", "FOLLOW"), ("RECOVERY", "LAND")],
        params={"TLND_MAX_RETRY": 1, "TLND_HOLD_TMO": 3.0},
        timeout=240.0,
    ),
]
SCENARIO_BY_NAME = {s.name: s for s in SCENARIOS}


# --------------------------------------------------------------------------
# Small helpers
# --------------------------------------------------------------------------

def set_param(connection, name, value, tries=3):
    conn = connection.mav_conn
    for _ in range(tries):
        conn.mav.param_set_send(
            conn.target_system, conn.target_component, name.encode("ascii"),
            float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        )
        time.sleep(0.3)
        got = read_param(connection, name)
        if got is not None and abs(got - float(value)) < 1e-3:
            return True
    return False


def mode_safe(connection):
    try:
        return connection.get_mode()
    except Exception as exc:
        return f"UNAVAILABLE: {exc}"


def armed_safe(connection):
    try:
        connection.poll()
        return connection.is_armed()
    except Exception:
        return None


def wait_disarmed(connection, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if armed_safe(connection) is False:
            return True
        time.sleep(0.5)
    return False


def land_and_disarm(connection, timeout=150.0):
    if armed_safe(connection) is False:
        return True
    print("  cleanup: LAND")
    try:
        connection.set_mode("LAND")
    except Exception as exc:
        print(f"  cleanup: set_mode(LAND) failed: {exc!r}")
    return wait_disarmed(connection, timeout)


# --------------------------------------------------------------------------
# One scenario
# --------------------------------------------------------------------------

def run_scenario(connection, sc, out_dirs, run_id, args, rover=None):
    csv_dir, plot_dir = out_dirs
    base = f"{run_id}_{sc.name}"
    csv_path = os.path.join(csv_dir, f"tarland_sitl_{base}.csv")
    traj_path = os.path.join(plot_dir, f"tarland_sitl_{base}_trajectory.png")
    tl_path = os.path.join(plot_dir, f"tarland_sitl_{base}_timeline.png")

    print(f"\n{'=' * 78}\nSCENARIO {sc.name}: {sc.title}\n{'=' * 78}")

    fields = ["scenario"] + LOG_FIELDS
    f = open(csv_path, "w", newline="", buffering=1)
    writer = csv.DictWriter(f, fieldnames=fields)
    writer.writeheader()
    t_log0 = time.monotonic()

    def log(event, **values):
        row = {k: "" for k in fields}
        row.update(values)
        row["scenario"] = sc.name
        row["event"] = event
        row["elapsed_s"] = round(time.monotonic() - t_log0, 6)
        writer.writerow(row)

    result = {"scenario": sc.name, "title": sc.title, "passed": False, "reason": "",
              "text_edges": [], "polled_edges": [], "csv": csv_path, "timeline": tl_path}

    text_edges = []       # (t, from, to, event, source)
    polled_edges = []
    saved_params = {}
    timeline_rows = []
    d_n, d_e, t_n, t_e = [], [], [], []
    params_snapshot = {}
    try:
        # ---- temporary parameter overrides ----
        for name, value in sc.params.items():
            old = read_param(connection, name)
            saved_params[name] = old
            ok = set_param(connection, name, value)
            log("PARAM_OVERRIDE", details=f"{name}: {old} -> {value} ({'ok' if ok else 'FAILED'})")
            print(f"  param {name}: {old} -> {value} ({'ok' if ok else 'FAILED'})")
            if not ok:
                raise RuntimeError(f"could not set {name}")
        for name in ("TLND_TRK_TMO", "TLND_LOSS_TOL", "TLND_TRK_OK", "TLND_HOLD_TMO",
                     "TLND_FOLL_DIST", "TLND_XY_TOL", "TLND_DESC_OFS", "TLND_TERM_BAND",
                     "TLND_INT_DIST", "TLND_APP_HYST", "FOLL_ENABLE", "FOLL_SYSID"):
            params_snapshot[name] = read_param(connection, name)

        if params_snapshot.get("FOLL_ENABLE") != 1:
            raise RuntimeError("FOLL_ENABLE must be 1")
        sysid = params_snapshot.get("FOLL_SYSID")
        if sysid not in (None, 0.0, float(connection.target_src_system or 0)):
            raise RuntimeError(f"FOLL_SYSID={sysid} does not match sender id {connection.target_src_system}")

        # ---- GUIDED, arm, take off ----
        connection.request_gps_stream(5)
        connection.set_mode("GUIDED")
        home = None
        gps_deadline = time.monotonic() + 10.0
        while time.monotonic() < gps_deadline:
            connection.poll()
            home = connection.latest_gps(2.0)
            if home is not None:
                break
            time.sleep(0.1)
        if home is None:
            raise RuntimeError("Copter has heartbeat but no fresh GPS; arm was not attempted")
        lat0, lon0, alt0 = home["lat"], home["lon"], home["alt"]

        if rover is not None:
            rover.request_gps_stream(5)
            deadline = time.monotonic() + 15.0
            while time.monotonic() < deadline:
                rover.poll()
                if rover.latest_gps(2.0) is not None:
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError("Rover heartbeat received but no GPS telemetry arrived")

        for attempt in range(6):
            connection.arm_vehicle()
            time.sleep(2)
            if armed_safe(connection):
                break
            print(f"  arm attempt {attempt + 1} not confirmed, retrying")
        else:
            raise RuntimeError("could not arm")

        connection.drone_yaw_alignment_fix()
        connection.takeoff(args.takeoff_alt)
        log("TAKEOFF_REQUEST", details=f"{args.takeoff_alt:g} m")
        t_end = time.monotonic() + 90
        while time.monotonic() < t_end:
            msg = connection.request_message(33, "GLOBAL_POSITION_INT")
            if msg is not None and msg.relative_alt / 1000.0 >= args.takeoff_alt - 1:
                break
            time.sleep(0.3)
        else:
            raise RuntimeError("takeoff altitude not reached")

        # ---- stationary (or slowly moving) target ahead of the drone ----
        base_n, base_e = args.north, args.east
        tgt_alt = alt0
        vel_n, vel_e = args.vel_n, args.vel_e

        # clear stale diagnostics, then enter TARLAND
        connection._latest_tarland_diagnostics.clear()
        connection.poll()
        connection.get_new_statustext(settle_s=0.0)

        log("MODE_CHANGE_REQUEST", mode_change="TARLAND")
        connection.set_mode("TARLAND")

        c = Ctx()
        c.t0 = time.monotonic()
        last_send = None
        next_tick = time.monotonic()
        prev_t = None
        prev_polled_state = None
        last_expected_t = None
        elapsed_since = 0.0
        max_gap = 0.0
        gps = None
        expect_set = set(sc.expect)
        entered = set()

        def seen_edges():
            return {(a, b) for _, a, b, _, _ in text_edges} | {(a, b) for _, a, b, _, _ in polled_edges}

        while True:
            now = time.monotonic()
            dt = DT if prev_t is None else now - prev_t
            prev_t = now
            t_rel = now - c.t0

            # ---- target source: deterministic synthetic track or live Rover GPS ----
            if rover is None:
                base_n += vel_n * dt
                base_e += vel_e * dt
            else:
                rover.poll_messages()
                rover_gps = rover.get_gps_position_cached()
                if rover_gps is not None:
                    base_n = ((rover_gps["lat"] - lat0) * 111111.0
                              + args.north)
                    base_e = ((rover_gps["lon"] - lon0) * 111111.0
                              * math.cos(math.radians(lat0)) + args.east)
                    tgt_alt = rover_gps["alt"]
                    vel_n, vel_e = rover_gps["vx"], rover_gps["vy"]
            tn = base_n + c.shift_n
            te = base_e + c.shift_e
            t_lat = lat0 + tn / 111111.0
            t_lon = lon0 + te / (111111.0 * math.cos(math.radians(lat0)))

            # ---- 1. policy decides, then send first ----
            c.policy_state = c.state
            sc.policy(c)
            sent = 0
            ts_ms = ""
            if c.sending:
                ts_ms = connection.follow_target(t_lat, t_lon, tgt_alt, vel_n, vel_e, 0.0)
                sent = 1
                if last_send is not None:
                    max_gap = max(max_gap, now - last_send)
                last_send = now

            # ---- 2. diagnostics ----
            connection.poll()
            diag = diag_values(connection.get_latest_tarland_diagnostics())

            for rx_t, sev, text in connection.get_new_statustext():
                print(f"  [FC] {text}")
                m = TRANSITION_RE.search(text)
                if m:
                    a, b, ev = m.groups()
                    text_edges.append((rx_t - c.t0, a, b, ev, "text"))
                    log("TL_TRANSITION", details=f"{a} -> {b} ({ev})", tl_state_name=b)
                    if (a, b) in expect_set:
                        last_expected_t = time.monotonic()
                else:
                    log("STATUSTEXT", details=f"[sev {sev}] {text}")

            st = diag.get("tl_state_name")
            if st is not None and st != c.state:
                prev = c.state
                c.state = st
                c.state_t0 = time.monotonic()
                entered.add(st)
                if (prev, st) in LEGAL_EDGES:
                    polled_edges.append((t_rel, prev, st, "", "polled"))
                print(f"  [t={t_rel:6.1f}s] state {prev} -> {st}")

            # ---- 3. drone snapshot ----
            g = connection.get_gps_position()
            if g is not None:
                gps = g
            if gps is None:
                next_tick += DT
                time.sleep(max(0.0, next_tick - time.monotonic()))
                continue

            dn = (gps["lat"] - lat0) * 111111.0
            de = (gps["lon"] - lon0) * 111111.0 * math.cos(math.radians(lat0))
            xy = math.hypot(tn - dn, te - de)
            height = gps["alt"] - tgt_alt
            d_n.append(dn); d_e.append(de); t_n.append(tn); t_e.append(te)

            log("TICK",
                scheduled_dt_s=DT, loop_dt_s=round(dt, 6), flight_mode=mode_safe(connection),
                target_lat=t_lat, target_lon=t_lon, target_alt=tgt_alt,
                target_vx=vel_n, target_vy=vel_e, target_north_m=tn, target_east_m=te,
                drone_lat=gps["lat"], drone_lon=gps["lon"], drone_alt=gps["alt"],
                drone_relative_alt=gps["relative_alt"], drone_vx=gps["vx"], drone_vy=gps["vy"],
                drone_vz=gps["vz"], drone_north_m=dn, drone_east_m=de, horizontal_error_m=xy,
                target_sent=sent, target_ts_ms=ts_ms, height_above_target_m=height, **diag)

            tl_dn = diag.get("tl_dn", float("nan"))
            tl_de = diag.get("tl_de", float("nan"))
            timeline_rows.append({
                "t": t_rel, "height": height, "xy_err": xy,
                "tl_dd": diag.get("tl_dd", float("nan")),
                "tl_xy": math.hypot(tl_dn, tl_de),
                "tl_state": diag.get("tl_state", float("nan")),
                "tl_age_s": diag.get("tl_age_s", float("nan")),
                "sent": sent,
            })

            print(f"  t={t_rel:6.1f}s {c.state:<10} xy={xy:6.2f} h={height:6.2f} "
                  f"age={diag.get('tl_age_s', float('nan')):5.2f} {'SENT' if sent else '----'}")

            # ---- 4. stop conditions ----
            if armed_safe(connection) is False and t_rel > 3.0:
                log("DISARMED")
                print("  vehicle disarmed")
                break
            if expect_set <= seen_edges() and last_expected_t is not None and \
                    time.monotonic() - last_expected_t >= sc.settle:
                print("  all expected edges seen")
                break
            if t_rel > sc.timeout:
                print("  scenario timeout")
                log("SCENARIO_TIMEOUT")
                break

            next_tick += DT
            rem = next_tick - time.monotonic()
            if rem > 0:
                time.sleep(rem)
            elif rem < -DT:
                next_tick = time.monotonic()

        # ---- evaluate ----
        text_set = {(a, b) for _, a, b, _, _ in text_edges}
        polled_only = {(a, b) for _, a, b, _, _ in polled_edges} - text_set
        found = text_set | polled_only
        missing = [e for e in sc.expect if e not in found]
        illegal = [e for e in text_set if e not in LEGAL_EDGES]
        forbidden = [e for e in text_set | polled_only if e[1] in sc.forbid_to]
        reasons = []
        if missing:
            reasons.append("missing edges: " + ", ".join(f"{a}->{b}" for a, b in missing))
        if illegal:
            reasons.append("ILLEGAL edges: " + ", ".join(f"{a}->{b}" for a, b in illegal))
        if forbidden:
            reasons.append("forbidden state entered: " + ", ".join(f"{a}->{b}" for a, b in forbidden))
        used_polled = [e for e in sc.expect if e in polled_only]
        note = ""
        if used_polled:
            note = "(edge seen via TL_STATE only, STATUSTEXT line lost: " + \
                   ", ".join(f"{a}->{b}" for a, b in used_polled) + ")"
        result.update(
            passed=not reasons,
            reason="; ".join(reasons) if reasons else "ok " + note,
            text_edges=[(round(t, 2), a, b, ev) for t, a, b, ev, _ in text_edges],
            polled_edges=sorted(polled_only),
            max_send_gap_s=round(max_gap, 2),
        )
    except Exception as exc:
        log("PYTHON_EXCEPTION", details=repr(exc))
        result["reason"] = f"exception: {exc!r}"
        print(f"  EXCEPTION: {exc!r}")
    finally:
        try:
            land_and_disarm(connection)
        except Exception as exc:
            print(f"  cleanup failed: {exc!r}")
        for name, old in saved_params.items():
            if old is not None:
                ok = set_param(connection, name, old)
                print(f"  restore {name} = {old} ({'ok' if ok else 'FAILED'})")
        f.flush()
        f.close()
        try:
            save_trajectory_plot(traj_path, d_e, d_n, t_e, t_n)
            save_timeline_plot(tl_path, timeline_rows, params_snapshot)
        except Exception as exc:
            print(f"  plotting failed: {exc!r}")

    print(f"\n  RESULT {sc.name}: {'PASS' if result['passed'] else 'FAIL'} - {result['reason']}")
    if result["text_edges"]:
        print("  transitions seen:")
        for t, a, b, ev in result["text_edges"]:
            print(f"    t={t:6.1f}s  {a:<10} -> {b:<10} ({ev})")
    return result


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description="TARLAND state-machine scenarios for SITL/HITL")
    ap.add_argument("--connection", default="udp:127.0.0.1:14550")
    ap.add_argument("--target-system", type=int, help="override the Copter heartbeat system ID")
    ap.add_argument("--target-source", choices=("synthetic", "rover"), default="synthetic",
                    help="use an injected target track or live Rover GPS")
    ap.add_argument("--rover-connection", default="udp:127.0.0.1:14560",
                    help="Rover telemetry endpoint when --target-source=rover")
    ap.add_argument("-s", "--scenario", action="append", help="scenario name (repeatable); default all")
    ap.add_argument("--list", action="store_true", help="list scenarios and exit")
    ap.add_argument("--target-sysid", type=int, default=42)
    ap.add_argument("--takeoff-alt", type=float, default=10.0)
    ap.add_argument("--north", type=float, default=15.0, help="initial target offset north (m)")
    ap.add_argument("--east", type=float, default=0.0)
    ap.add_argument("--vel-n", type=float, default=0.0, help="target velocity north (m/s), default stationary")
    ap.add_argument("--vel-e", type=float, default=0.0)
    ap.add_argument("--log-root", default=os.path.expanduser("~/Ardupilot/TARLAND_logs/SITL_state_tests"))
    args = ap.parse_args()

    if args.list:
        for s in SCENARIOS:
            print(f"{s.name:<20} {s.title}")
            print(f"{'':<20} expects: " + ", ".join(f"{a}->{b}" for a, b in s.expect))
        return 0

    if args.target_source == "rover" and args.rover_connection == args.connection:
        raise SystemExit("Copter and Rover must use separate MAVLink endpoints")

    names = args.scenario or [s.name for s in SCENARIOS]
    for n in names:
        if n not in SCENARIO_BY_NAME:
            raise SystemExit(f"unknown scenario '{n}' (use --list)")

    csv_dir = os.path.join(args.log_root, "CSV")
    plot_dir = os.path.join(args.log_root, "Plots")
    os.makedirs(csv_dir, exist_ok=True)
    os.makedirs(plot_dir, exist_ok=True)
    run_id = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S")

    print("Connecting to SITL...")
    connection = DroneMavlink(connection_string=args.connection,
                              target_system=args.target_system)
    connection.target_src_system = args.target_sysid if args.target_sysid > 0 else None
    rover = RoverMavlink(connection_string=args.rover_connection) \
        if args.target_source == "rover" else None

    results = []
    try:
        if rover is not None:
            print("Starting Rover target vehicle...")
            rover.start()
            rover.drive(args.vel_n, args.vel_e)
        for n in names:
            results.append(run_scenario(connection, SCENARIO_BY_NAME[n],
                                        (csv_dir, plot_dir), run_id, args, rover))
    except KeyboardInterrupt:
        print("\nInterrupted.")
        land_and_disarm(connection)
    finally:
        if rover is not None:
            rover.stop()
            rover.disconnect()
        connection.disconnect()

    # ---- summary ----
    print(f"\n{'#' * 78}\nSUMMARY\n{'#' * 78}")
    for r in results:
        print(f"  {'PASS' if r['passed'] else 'FAIL'}  {r['scenario']:<20} {r['reason']}")

    covered = set()
    for r in results:
        if r["passed"]:
            covered |= {(a, b) for _, a, b, _ in r["text_edges"]}
            covered |= set(map(tuple, r["polled_edges"]))
    print("\nEdge coverage (diagram edges, from passed scenarios):")
    for a, b in DIAGRAM_17:
        print(f"  [{'x' if (a, b) in covered else ' '}] {a} -> {b}")
    missing = [e for e in DIAGRAM_17 if e not in covered]
    print(f"\n{len(DIAGRAM_17) - len(missing)}/{len(DIAGRAM_17)} diagram edges covered, "
          f"{sum(r['passed'] for r in results)}/{len(results)} scenarios passed")

    summary_path = os.path.join(csv_dir, f"tarland_sitl_summary_{run_id}.json")
    with open(summary_path, "w") as fh:
        json.dump({"run_id": run_id, "results": results,
                   "covered_edges": sorted(f"{a}->{b}" for a, b in covered),
                   "uncovered_edges": [f"{a}->{b}" for a, b in missing]}, fh, indent=2)
    print(f"Summary saved: {summary_path}")
    return 0 if all(r["passed"] for r in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
