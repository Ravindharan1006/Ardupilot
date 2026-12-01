#!/usr/bin/env python3
"""
HITL_Moving_target_GPS_Log_v2.py

Moving-target publisher + logger for TARLAND HITL and flight verification.

Same architecture as HITL_Moving_target_GPS_Log.py:
    GUIDED -> arm -> takeoff -> TARLAND -> 5 Hz target loop,
    CSV event log (CSV/) and trajectory plot (Plots/).

What is different (see TARLAND_Target_Tolerance_and_Changes.pdf):

  * The target is sent through DroneMavlink.follow_target(), the SAME wrapper
    call and MAVLink link the flight-test script uses, so HITL verifies the
    exact code path that flies. The payload is hardened inside the wrapper:
    millisecond timestamp, dedicated sender system id (default 42),
    valid attitude quaternion.
  * Sending happens FIRST in every tick and ticks follow an absolute schedule
    (no drift, not delayed by the blocking GPS request that follows).
  * The target position keeps moving while updates are suppressed
    (dropout injection), exactly as a real target would.
  * Firmware diagnostics are logged: TL_STATE / TL_AGE / TL_* named floats
    and every "TL:" status line (state transitions, with the reason).
  * Firmware parameters (FOLL_*, TLND_*) are read and logged before takeoff.
  * A second plot (timeline) shows height, horizontal error, TARLAND state and
    target age with the tolerance bands from the firmware parameters.

Examples
    python3 HITL_Moving_target_GPS_Log_v2.py
    python3 HITL_Moving_target_GPS_Log_v2.py --dropout DESCENT:0.4
    python3 HITL_Moving_target_GPS_Log_v2.py --dropout FOLLOW:2.0 --dropout TERMINAL:1.5
    python3 HITL_Moving_target_GPS_Log_v2.py --dropout @45:0.3
"""

import os

# Must be set before pymavlink is imported (the wrapper also sets it).
os.environ.setdefault("MAVLINK20", "1")

import argparse
import csv
import math
import time
from datetime import datetime

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt

from drone_mavlink import DroneMavlink

# ============================================================
# Configuration
# ============================================================

DT = 0.2  # Target update interval: 5 Hz

STATE_NAMES = {
    0: "INITIALIZE",
    1: "TARGET_ACQ",
    2: "FOLLOW",
    3: "APPROACH",
    4: "DESCENT",
    5: "TERMINAL",
    6: "TOUCHDOWN",
    7: "HOLD",
    8: "ABORT",
    9: "RECOVERY",
    10: "LAND",
}

# Named floats published by the firmware -> CSV column
DIAG_COLUMNS = {
    "TL_STATE": "tl_state",
    "TL_AGE": "tl_age_s",
    "TL_DN": "tl_dn",
    "TL_DE": "tl_de",
    "TL_DD": "tl_dd",
    "TL_ON": "tl_on",
    "TL_OE": "tl_oe",
    "TL_OD": "tl_od",
    "TL_TVX": "tl_tvx",
    "TL_TVY": "tl_tvy",
    "TL_TVZ": "tl_tvz",
    "TL_CVX": "tl_cvx",
    "TL_CVY": "tl_cvy",
    "TL_CVZ": "tl_cvz",
    "TL_PVX": "tl_pvx",
    "TL_PVY": "tl_pvy",
    "TL_PVZ": "tl_pvz",
    "TL_FLG": "tl_flg",
}

# Firmware parameters recorded at the start of every run
PARAMS_TO_LOG = [
    "FOLL_ENABLE", "FOLL_SYSID", "FOLL_POS_P", "FOLL_OFS_TYPE", "FOLL_YAW_BEHAVE",
    "TLND_DESC_OFS", "TLND_FOLL_DIST", "TLND_HOVER_ALT", "TLND_INT_ALT",
    "TLND_INT_DIST", "TLND_DESC_SPD", "TLND_TRK_TMO", "TLND_TRK_OK",
    "TLND_HOLD_TMO", "TLND_HOLD_CLMB", "TLND_DESC_XYMX", "TLND_ABRT_XY",
    "TLND_TERM_LOST", "TLND_ABRT_CLMB", "TLND_ABRT_SPD", "TLND_RCV_TMO",
    "TLND_MAX_RETRY", "TLND_INIT_TMO", "TLND_APP_HYST", "TLND_TERM_BAND",
    "TLND_LOSS_TOL", "TLND_XY_TOL",
]

LOG_FIELDS = [
    "event",
    "elapsed_s",
    "loop_dt_s",
    "scheduled_dt_s",
    "flight_mode",
    "mode_change",
    "target_lat",
    "target_lon",
    "target_alt",
    "target_vx",
    "target_vy",
    "target_vz",
    "target_north_m",
    "target_east_m",
    "drone_lat",
    "drone_lon",
    "drone_alt",
    "drone_relative_alt",
    "drone_vx",
    "drone_vy",
    "drone_vz",
    "drone_north_m",
    "drone_east_m",
    "horizontal_error_m",
    "target_send_start_s",
    "target_send_end_s",
    # --- new in v2 ---
    "target_sent",
    "target_ts_ms",
    "send_interval_s",
    "height_above_target_m",
    "tl_state",
    "tl_state_name",
    "tl_age_s",
    "tl_dn",
    "tl_de",
    "tl_dd",
    "tl_on",
    "tl_oe",
    "tl_od",
    "tl_tvx",
    "tl_tvy",
    "tl_tvz",
    "tl_cvx",
    "tl_cvy",
    "tl_cvz",
    "tl_pvx",
    "tl_pvy",
    "tl_pvz",
    "tl_flg",
    "details",
]


# ============================================================
# CSV logging
# ============================================================

class RunLog:
    def __init__(self, log_root):
        self.log_start = time.monotonic()

        self.csv_dir = os.path.join(log_root, "CSV")
        self.plot_dir = os.path.join(log_root, "Plots")
        os.makedirs(self.csv_dir, exist_ok=True)
        os.makedirs(self.plot_dir, exist_ok=True)

        self.run_id = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S")

        self.log_file_path = os.path.join(
            self.csv_dir, f"tarland_hitl_moving_target_{self.run_id}.csv"
        )
        self.traj_plot_path = os.path.join(
            self.plot_dir, f"tarland_hitl_moving_target_trajectory_{self.run_id}.png"
        )
        self.timeline_plot_path = os.path.join(
            self.plot_dir, f"tarland_hitl_moving_target_timeline_{self.run_id}.png"
        )

        self.file = open(self.log_file_path, "w", newline="", buffering=1)
        self.writer = csv.DictWriter(self.file, fieldnames=LOG_FIELDS)
        self.writer.writeheader()

        print(f"CSV logging: {self.log_file_path}")
        print(f"Plot output: {self.traj_plot_path}")
        print(f"             {self.timeline_plot_path}")

    def elapsed(self):
        return time.monotonic() - self.log_start

    def event(self, event, **values):
        row = {field: "" for field in LOG_FIELDS}
        row.update(values)
        row["event"] = event
        row["elapsed_s"] = round(self.elapsed(), 6)
        self.writer.writerow(row)
        self.file.flush()

    def close(self):
        if not self.file.closed:
            self.file.flush()
            self.file.close()
        print(f"\nCSV log saved: {os.path.abspath(self.log_file_path)}")


# ============================================================
# Helpers
# ============================================================

def get_mode_safely(connection):
    try:
        return connection.get_mode()
    except Exception as exc:
        return f"UNAVAILABLE: {exc}"


def read_param(connection, name, timeout=2.0):
    """Read one firmware parameter. Returns float, or None if unavailable."""
    conn = connection.mav_conn
    conn.mav.param_request_read_send(
        conn.target_system, conn.target_component, name.encode("ascii"), -1
    )

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = conn.recv_match(
            type="PARAM_VALUE", blocking=True,
            timeout=max(0.05, deadline - time.monotonic()),
        )
        if msg is None:
            break
        if DroneMavlink._text(msg.param_id) == name:
            return float(msg.param_value)

    return None


def snapshot_params(connection, log):
    values = {}
    for name in PARAMS_TO_LOG:
        value = read_param(connection, name)
        values[name] = value
        log.event("PARAM", details=f"{name}={value}")
    return values


def parse_dropouts(specs):
    """
    'STATE:SECONDS'  -> stop sending for SECONDS the first time TARLAND enters STATE
    '@T:SECONDS'     -> stop sending for SECONDS, T seconds after TARLAND was selected
    """
    dropouts = []
    for spec in specs or []:
        try:
            trigger, duration = spec.rsplit(":", 1)
            duration = float(duration)
            if trigger.startswith("@"):
                dropouts.append({"kind": "time", "at": float(trigger[1:]),
                                 "duration": duration, "fired": False, "spec": spec})
            else:
                state = trigger.upper()
                if state not in STATE_NAMES.values():
                    raise ValueError(f"unknown state {state}")
                dropouts.append({"kind": "state", "state": state,
                                 "duration": duration, "fired": False, "spec": spec})
        except ValueError as exc:
            raise SystemExit(f"Bad --dropout '{spec}': {exc}")
    return dropouts


def diag_values(diag):
    """Map the latest firmware named floats to CSV columns."""
    out = {}
    for name, column in DIAG_COLUMNS.items():
        if name in diag:
            out[column] = diag[name]
    if "TL_STATE" in diag:
        state = int(round(diag["TL_STATE"]))
        out["tl_state"] = state
        out["tl_state_name"] = STATE_NAMES.get(state, f"UNKNOWN_{state}")
    return out


# ============================================================
# Plots
# ============================================================

def save_trajectory_plot(path, drone_east, drone_north, target_east, target_north):
    if not (drone_north and target_north):
        return

    plt.figure(figsize=(10, 10))

    plt.plot(drone_east, drone_north, "b", linewidth=2, label="Drone")
    plt.plot(target_east, target_north, "r", linewidth=2, label="Target")

    plt.scatter(drone_east[0], drone_north[0], color="blue", marker="o", s=80, label="Drone Start")
    plt.scatter(target_east[0], target_north[0], color="red", marker="o", s=80, label="Target Start")
    plt.scatter(drone_east[-1], drone_north[-1], color="blue", marker="x", s=100, label="Drone End")
    plt.scatter(target_east[-1], target_north[-1], color="red", marker="x", s=100, label="Target End")

    plt.xlabel("East (m)")
    plt.ylabel("North (m)")
    plt.title("Drone and Target Trajectories")
    plt.grid(True)
    plt.legend()
    plt.axis("equal")

    plt.savefig(path, dpi=300, bbox_inches="tight")
    plt.close()
    print(f"Trajectory plot saved: {path}")


def save_timeline_plot(path, rows, params):
    """Height, horizontal error, TARLAND state and target age vs time."""
    if not rows:
        return

    def col(name):
        return [r.get(name, float("nan")) for r in rows]

    t = col("t")
    height = col("height")
    err = col("xy_err")
    tl_dd = col("tl_dd")
    tl_xy = col("tl_xy")
    state = col("tl_state")
    age = col("tl_age_s")
    sent = col("sent")

    def p(name, default=None):
        value = params.get(name)
        return default if value is None else value

    fig, axes = plt.subplots(4, 1, figsize=(12, 11), sharex=True)

    # 1. Height above target
    ax = axes[0]
    ax.plot(t, height, label="height above target (script)", color="#1F3A6E")
    ax.plot(t, tl_dd, label="TL_DD (firmware)", color="#16a085", linewidth=1, alpha=0.8)
    desc_ofs = p("TLND_DESC_OFS")
    band = p("TLND_TERM_BAND", 0.0)
    if desc_ofs is not None:
        ax.axhline(desc_ofs, color="#c0392b", ls="--", label=f"DESC_OFS {desc_ofs:g} m")
        if band:
            ax.axhline(desc_ofs + band, color="#2e7d32", ls=":",
                       label=f"TERMINAL trigger {desc_ofs + band:g} m")
    ax.set_ylabel("m")
    ax.set_title("Height above target")
    ax.legend(loc="upper right", fontsize=8)

    # 2. Horizontal error
    ax = axes[1]
    ax.plot(t, err, label="horizontal error (script)", color="#8e44ad")
    ax.plot(t, tl_xy, label="firmware xy", color="#16a085", linewidth=1, alpha=0.8)
    foll = p("TLND_FOLL_DIST")
    tol = p("TLND_XY_TOL", 0.0)
    if foll is not None:
        ax.axhline(foll, color="#c0392b", ls="--", label=f"FOLL_DIST {foll:g} m")
        if tol:
            ax.axhline(foll + tol, color="#2e7d32", ls=":", label=f"+XY_TOL {foll + tol:g} m")
    ax.set_ylabel("m")
    ax.set_title("Horizontal error")
    ax.set_ylim(0, max(3.0, min(25.0, (max([v for v in err if v == v] or [3.0]) * 1.05))))
    ax.legend(loc="upper right", fontsize=8)

    # 3. State timeline
    ax = axes[2]
    ax.step(t, state, where="post", color="#1F3A6E")
    ax.set_yticks(list(STATE_NAMES.keys()))
    ax.set_yticklabels(list(STATE_NAMES.values()), fontsize=7)
    ax.set_title("TARLAND state (TL_STATE)")

    # 4. Target age
    ax = axes[3]
    ax.plot(t, age, color="#d35400", label="TL_AGE (firmware view of target age)")
    trk = p("TLND_TRK_TMO")
    if trk is not None:
        ax.axhline(trk, color="#c0392b", ls="--", label=f"TRK_TMO {trk:g} s")
    ax.set_ylabel("s")
    ax.set_xlabel("time since TARLAND selected (s)")
    ax.set_title("Target age seen by the firmware")
    ax.legend(loc="upper right", fontsize=8)

    # Shade periods where the script deliberately stopped sending
    start = None
    for tt, s in zip(t, sent):
        if s == 0 and start is None:
            start = tt
        elif s == 1 and start is not None:
            for a in axes:
                a.axvspan(start, tt, color="#999999", alpha=0.25)
            start = None
    if start is not None:
        for a in axes:
            a.axvspan(start, t[-1], color="#999999", alpha=0.25)

    for a in axes:
        a.grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"Timeline plot saved: {path}")


# ============================================================
# Main HITL experiment
# ============================================================

def parse_arguments():
    parser = argparse.ArgumentParser(description="TARLAND HITL moving-target test")
    parser.add_argument("--connection", default="udp:127.0.0.1:14550")
    parser.add_argument("--target-sysid", type=int, default=42,
                        help="MAVLink system id the target is published under "
                             "(set FOLL_SYSID to the same value, or 0). "
                             "Use 0 to send as the connection's own id.")
    parser.add_argument("--takeoff-alt", type=float, default=10.0)
    parser.add_argument("--north", type=float, default=20.0, help="initial target offset north (m)")
    parser.add_argument("--east", type=float, default=0.0, help="initial target offset east (m)")
    parser.add_argument("--vel-n", type=float, default=0.6, help="target velocity north (m/s)")
    parser.add_argument("--vel-e", type=float, default=0.2, help="target velocity east (m/s)")
    parser.add_argument("--duration", type=float, default=400.0,
                        help="stop the experiment after this many seconds in TARLAND")
    parser.add_argument(
        "--stop-height", type=float, default=0.0,
        help="freeze target motion and request LAND below this target-relative height in metres",
    )
    parser.add_argument("--dropout", action="append", default=[],
                        help="inject a target dropout: STATE:SECONDS or @T:SECONDS (repeatable)")
    parser.add_argument("--log-root", default=os.path.expanduser(
        "~/Ardupilot/TARLAND_logs/Moving_target"))
    parser.add_argument("--ignore-param-check", action="store_true",
                        help="continue even if FOLL_ENABLE / FOLL_SYSID look wrong")
    parser.add_argument("--stationary-target",action="store_true",help="Keep the target fixed at its initial position",)
    return parser.parse_args()


def main():
    args = parse_arguments()
    dropouts = parse_dropouts(args.dropout)

    log = RunLog(args.log_root)

    drone_north_log, drone_east_log = [], []
    target_north_log, target_east_log = [], []
    timeline_rows = []
    params = {}

    print("Connecting to vehicle...")
    connection = DroneMavlink(connection_string=args.connection)
    connection.target_src_system = args.target_sysid if args.target_sysid > 0 else None

    last_mode = None
    last_tl_state = None

    try:
        log.event("SCRIPT_START",
                  details=f"HITL Moving target-follow experiment started "
                          f"(target sysid={connection.target_src_system}, "
                          f"vel=({args.vel_n},{args.vel_e}) m/s)")

        # --------------------------------------------------------
        # Parameter snapshot + pre-flight check
        # --------------------------------------------------------
        print("Reading firmware parameters...")
        params = snapshot_params(connection, log)

        foll_enable = params.get("FOLL_ENABLE")
        foll_sysid = params.get("FOLL_SYSID")
        problems = []
        if foll_enable is not None and int(foll_enable) != 1:
            problems.append(f"FOLL_ENABLE={foll_enable:g}, must be 1")
        if (foll_sysid is not None and connection.target_src_system is not None
                and int(foll_sysid) not in (0, connection.target_src_system)):
            problems.append(
                f"FOLL_SYSID={foll_sysid:g} but the target is published as sysid "
                f"{connection.target_src_system}: AP_Follow would ignore it"
            )
        for problem in problems:
            print(f"PARAMETER PROBLEM: {problem}")
            log.event("PARAM_PROBLEM", details=problem)
        if problems and not args.ignore_param_check:
            raise SystemExit("Fix the parameters above (or use --ignore-param-check).")

        # --------------------------------------------------------
        # GUIDED
        # --------------------------------------------------------
        print("Setting GUIDED mode...")
        log.event("MODE_CHANGE_REQUEST", mode_change="GUIDED")

        connection.set_mode("GUIDED")
        time.sleep(2)

        log.event("MODE_AFTER_GUIDED_REQUEST", flight_mode=get_mode_safely(connection))

        # --------------------------------------------------------
        # Initial GPS snapshot
        # --------------------------------------------------------
        home_gps = connection.get_gps_position()

        drone_home_lat = home_gps["lat"]
        drone_home_lon = home_gps["lon"]
        drone_home_alt = home_gps["alt"]
        drone_home_relative_alt = home_gps["relative_alt"]

        drone_home_vx = home_gps["vx"]
        drone_home_vy = home_gps["vy"]
        drone_home_vz = home_gps["vz"]

        print(
            f"Home lat={drone_home_lat}, lon={drone_home_lon}, "
            f"alt={drone_home_alt}, relative_alt={drone_home_relative_alt}, "
            f"vx={drone_home_vx}, vy={drone_home_vy}, vz={drone_home_vz}"
        )

        log.event(
            "HOME_GPS",
            drone_lat=drone_home_lat,
            drone_lon=drone_home_lon,
            drone_alt=drone_home_alt,
            drone_relative_alt=drone_home_relative_alt,
            drone_vx=drone_home_vx,
            drone_vy=drone_home_vy,
            drone_vz=drone_home_vz,
        )

        # --------------------------------------------------------
        # Arm and take off
        # --------------------------------------------------------
        print("Arming vehicle...")
        log.event("ARM_REQUEST")
        connection.arm_vehicle()
        time.sleep(2)

        print("Taking off...")
        connection.drone_yaw_alignment_fix()
        connection.takeoff(args.takeoff_alt)

        log.event("TAKEOFF_REQUEST", details=f"Altitude={args.takeoff_alt:g} m")

        while True:
            msg = connection.request_message(33, "GLOBAL_POSITION_INT")
            if msg is None:
                time.sleep(0.2)
                continue

            takeoff_alt = round(msg.relative_alt / 1000.0)
            print(f"Takeoff altitude = {takeoff_alt} m")

            log.event(
                "TAKEOFF_ALTITUDE_CHECK",
                drone_relative_alt=msg.relative_alt / 1000.0,
                details=f"Rounded altitude={takeoff_alt} m",
            )

            if takeoff_alt >= args.takeoff_alt - 1:
                print("Reached the takeoff altitude")
                break

            time.sleep(0.2)

        # --------------------------------------------------------
        # Initial target location and velocity
        # --------------------------------------------------------
        offset_distance = math.hypot(args.north, args.east)
        print(f"Target initial offset distance = {offset_distance:.2f} m")

        target_lat = drone_home_lat + args.north / 111111.0
        target_lon = drone_home_lon + (
            args.east / (111111.0 * math.cos(math.radians(drone_home_lat)))
        )
        target_alt = drone_home_alt

        # NED velocity in m/s, as expected by DroneMavlink.follow_target()
        if args.stationary_target:
            target_vx = 0.0
            target_vy = 0.0
        else:
            target_vx = drone_home_vx + args.vel_n
            target_vy = drone_home_vy + args.vel_e

        target_vz = 0.0

        log.event(
            "TARGET_INITIALIZED",
            target_lat=target_lat,
            target_lon=target_lon,
            target_alt=target_alt,
            target_vx=target_vx,
            target_vy=target_vy,
            target_vz=target_vz,
        )

        # --------------------------------------------------------
        # Switch to TARLAND
        # --------------------------------------------------------
        print("Switching to TARLAND...")
        log.event("MODE_CHANGE_REQUEST", mode_change="TARLAND")

        connection.set_mode("TARLAND")
        tarland_t0 = time.monotonic()
        time.sleep(0.2)

        mode_after_request = get_mode_safely(connection)
        log.event("MODE_AFTER_TARLAND_REQUEST", flight_mode=mode_after_request)

        print(f"Mode reported after request: {mode_after_request}")
        print("Starting target updates...")

        # --------------------------------------------------------
        # Target tracking loop (absolute 5 Hz schedule, send first)
        # --------------------------------------------------------
        previous_loop_time = None
        last_send_time = None
        next_tick = time.monotonic()
        dropout_until = None
        active_dropout = None
        cutoff_reached = False
        land_mode_requested = False

        last_gps = None

        while True:
            loop_start = time.monotonic()
            loop_dt = DT if previous_loop_time is None else loop_start - previous_loop_time
            previous_loop_time = loop_start

            t_rel = loop_start - tarland_t0

            # Move the TRUE target by the real elapsed time. This continues
            # during a dropout: only the messages stop, the target does not.
            north_step = target_vx * loop_dt
            east_step = target_vy * loop_dt

            target_lat += north_step / 111111.0
            target_lon += east_step / (111111.0 * math.cos(math.radians(target_lat)))

            target_north = (target_lat - drone_home_lat) * 111111.0
            target_east = (target_lon - drone_home_lon) * 111111.0 * math.cos(math.radians(drone_home_lat))

            # ---- 1. Send the target FIRST (before any blocking request) ----
            in_dropout = dropout_until is not None and loop_start < dropout_until

            if dropout_until is not None and not in_dropout:
                log.event("DROPOUT_END", details=f"{active_dropout['spec']} ended at t={t_rel:.2f}s")
                print(f"[TEST] Target updates resumed ({active_dropout['spec']})")
                dropout_until = None
                active_dropout = None

            send_start = time.monotonic()
            target_ts_ms = ""
            send_interval = ""
            sent = 0

            if not in_dropout:
                target_ts_ms = connection.follow_target(
                    target_lat, target_lon, target_alt, target_vx, target_vy, target_vz
                )
                sent = 1
                if last_send_time is not None:
                    send_interval = round(send_start - last_send_time, 6)
                last_send_time = send_start

            send_end = time.monotonic()

            # ---- 2. Collect firmware diagnostics ---------------------------
            connection.poll()
            diag = diag_values(connection.get_latest_tarland_diagnostics())

            for rx_t, severity, text in connection.get_new_statustext():
                print(f"[FC] {text}")
                log.event("STATUSTEXT", details=f"[sev {severity}] {text}",
                          drone_relative_alt="" if last_gps is None else last_gps["relative_alt"])

            tl_state = diag.get("tl_state")
            if tl_state is not None and tl_state != last_tl_state:
                old = STATE_NAMES.get(last_tl_state, "-") if last_tl_state is not None else "-"
                new = STATE_NAMES.get(tl_state, f"UNKNOWN_{tl_state}")
                print(f"[TARLAND STATE] {old} -> {new}")
                log.event("TL_STATE_CHANGE", details=f"{old} -> {new}",
                          tl_state=tl_state, tl_state_name=new)
                last_tl_state = tl_state

            # ---- dropout triggers ------------------------------------------
            if dropout_until is None:
                for d in dropouts:
                    if d["fired"]:
                        continue
                    hit = (d["kind"] == "time" and t_rel >= d["at"]) or \
                          (d["kind"] == "state" and diag.get("tl_state_name") == d["state"])
                    if hit:
                        d["fired"] = True
                        active_dropout = d
                        dropout_until = time.monotonic() + d["duration"]
                        print(f"[TEST] Stopping target updates for {d['duration']:g}s ({d['spec']})")
                        log.event("DROPOUT_START",
                                  details=f"{d['spec']} at t={t_rel:.2f}s duration={d['duration']:g}s")
                        break

            # ---- 3. Read the drone (blocking request, as in the original) --
            drone_gps = connection.get_gps_position()
            gps_ok = drone_gps is not None
            if not gps_ok:
                drone_gps = last_gps
                log.event("GPS_UNAVAILABLE", details="get_gps_position returned None")
                if drone_gps is None:
                    next_tick += DT
                    time.sleep(max(0.0, next_tick - time.monotonic()))
                    continue
            last_gps = drone_gps

            drone_lat = drone_gps["lat"]
            drone_lon = drone_gps["lon"]
            drone_alt = drone_gps["alt"]
            drone_relative_alt = drone_gps["relative_alt"]

            drone_vx = drone_gps["vx"]
            drone_vy = drone_gps["vy"]
            drone_vz = drone_gps["vz"]

            drone_north = (drone_lat - drone_home_lat) * 111111.0
            drone_east = (drone_lon - drone_home_lon) * 111111.0 * math.cos(math.radians(drone_home_lat))

            north_error = target_north - drone_north
            east_error = target_east - drone_east
            distance = math.hypot(north_error, east_error)
            height = drone_alt - target_alt

            print(
                f"t={t_rel:6.1f}s | XY error={distance:6.3f} m | "
                f"height={height:6.2f} m | "
                f"state={diag.get('tl_state_name', '?'):<10} | "
                f"age={diag.get('tl_age_s', float('nan')):5.2f} s | "
                f"{'SENT' if sent else 'DROPOUT'}"
            )

            target_north_log.append(target_north)
            target_east_log.append(target_east)
            drone_north_log.append(drone_north)
            drone_east_log.append(drone_east)

            current_mode = get_mode_safely(connection)
            if current_mode != last_mode:
                log.event("MODE_OBSERVED", flight_mode=current_mode,
                          mode_change=f"{last_mode} -> {current_mode}")
                last_mode = current_mode

            log.event(
                "TARGET_UPDATE_AND_DRONE_SNAPSHOT",
                scheduled_dt_s=DT,
                loop_dt_s=round(loop_dt, 6),
                flight_mode=current_mode,
                target_lat=target_lat,
                target_lon=target_lon,
                target_alt=target_alt,
                target_vx=target_vx,
                target_vy=target_vy,
                target_vz=target_vz,
                target_north_m=target_north,
                target_east_m=target_east,
                drone_lat=drone_lat,
                drone_lon=drone_lon,
                drone_alt=drone_alt,
                drone_relative_alt=drone_relative_alt,
                drone_vx=drone_vx,
                drone_vy=drone_vy,
                drone_vz=drone_vz,
                drone_north_m=drone_north,
                drone_east_m=drone_east,
                horizontal_error_m=distance,
                target_send_start_s=round(send_start - log.log_start, 6),
                target_send_end_s=round(send_end - log.log_start, 6),
                target_sent=sent,
                target_ts_ms=target_ts_ms,
                send_interval_s=send_interval,
                height_above_target_m=height,
                details="" if gps_ok else "GPS_UNAVAILABLE (previous values reused)",
                **diag,
            )

            tl_dn = diag.get("tl_dn", float("nan"))
            tl_de = diag.get("tl_de", float("nan"))
            timeline_rows.append({
                "t": t_rel,
                "height": height,
                "xy_err": distance,
                "tl_dd": diag.get("tl_dd", float("nan")),
                "tl_xy": math.hypot(tl_dn, tl_de),
                "tl_state": diag.get("tl_state", float("nan")),
                "tl_age_s": diag.get("tl_age_s", float("nan")),
                "sent": sent,
            })

            # ---- stop conditions -------------------------------------------
            armed = connection.is_armed()

            if armed is None:
                print("WARNING: ARM state unavailable")

            elif armed is False:
                print("Vehicle DISARMED - stopping experiment")
                log.event("EXPERIMENT_STOPPED", flight_mode=current_mode,
                          drone_relative_alt=drone_relative_alt, details="Vehicle disarmed")
                break

            # Do not just exit at the cutoff: stopping MAVLink updates would
            # make TARLAND see a lost target and could trigger a recovery climb.
            # Freeze the target, request LAND without blocking, and keep sending
            # the frozen estimate until a heartbeat confirms the mode change.
            if not cutoff_reached and height < args.stop_height:
                cutoff_reached = True
                target_vx = target_vy = target_vz = 0.0
                log.event("RELATIVE_HEIGHT_CUTOFF", flight_mode=current_mode,
                          height_above_target_m=height,
                          details=(f"height {height:.3f} m crossed below "
                                   f"{args.stop_height:.3f} m; target frozen"))
                print(f"Height {height:.2f} m is below cutoff; freezing target and requesting LAND")

            if cutoff_reached and not land_mode_requested:
                try:
                    mode_mapping = connection.mav_conn.mode_mapping() or {}
                    if "LAND" not in mode_mapping:
                        raise RuntimeError("LAND mode is unavailable in this firmware")
                    connection.mav_conn.set_mode(mode_mapping["LAND"])
                    land_mode_requested = True
                    log.event("CUTOFF_LAND_REQUEST", flight_mode=current_mode,
                              height_above_target_m=height,
                              details="Requested LAND mode after height cutoff")
                except Exception as exc:
                    log.event("CUTOFF_LAND_REQUEST_FAILED", flight_mode=current_mode,
                              height_above_target_m=height, details=repr(exc))
                    print(f"LAND request failed; continuing with frozen target: {exc!r}")

            if cutoff_reached and current_mode == "LAND":
                log.event("CUTOFF_LAND_CONFIRMED", flight_mode=current_mode,
                          height_above_target_m=height,
                          details="LAND mode confirmed; stopping experiment")
                print("LAND mode confirmed - stopping experiment")
                break

            if t_rel >= args.duration:
                print(f"Duration limit {args.duration:g}s reached - stopping experiment")
                log.event("EXPERIMENT_TIMEOUT", flight_mode=current_mode,
                          drone_relative_alt=drone_relative_alt,
                          details=f"Duration limit {args.duration:g}s")
                break

            # ---- absolute schedule -----------------------------------------
            next_tick += DT
            remaining = next_tick - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            elif remaining < -DT:
                log.event("SCHEDULE_OVERRUN", details=f"loop late by {-remaining:.3f}s")
                next_tick = time.monotonic()

    except KeyboardInterrupt:
        print("\nSimulation interrupted by user.")
        log.event("USER_INTERRUPT")

    except Exception as exc:
        log.event("PYTHON_EXCEPTION", details=repr(exc))
        raise

    finally:
        log.close()

        # Plots are saved even after an interrupt or an exception.
        try:
            save_trajectory_plot(log.traj_plot_path, drone_east_log, drone_north_log,
                                 target_east_log, target_north_log)
            save_timeline_plot(log.timeline_plot_path, timeline_rows, params)
        except Exception as exc:
            print(f"Plotting failed: {exc!r}")


if __name__ == "__main__":
    main()
