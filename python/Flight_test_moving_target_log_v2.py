#!/usr/bin/env python3
"""
Flight_test_moving_target_log_v2.py

TARLAND flight test: publish a virtual moving target to the copter and log everything needed to debug
the flight afterwards. The PILOT does all vehicle control from the transmitter:

    arm -> take off -> fly to the start position -> [Enter here: target appears] -> switch to TARLAND
    -> watch -> (failsafe) switch to RTL / take over -> land

THIS SCRIPT NEVER ARMS, TAKES OFF, CHANGES MODE OR SETS PARAMETERS. It only
  * sends FOLLOW_TARGET (same wrapper call and link as HITL_Moving_target_GPS_Log_v2.py),
  * reads parameters, and asks the autopilot to stream a few extra messages (rates only, until reboot).
If the script dies or the link drops, the target simply stops and the firmware's own failsafes act
(HOLD -> ABORT -> RECOVERY -> LAND); the pilot can always override from the transmitter.

Keyboard (type then Enter, in the terminal where the script runs)
    <Enter>        start the target (first time)           m   mute / unmute the target messages
    d [seconds]    dropout for N s (default --dropout-len)  t   target stops / moves again
    q              stop the script (vehicle keeps flying)   any other text = a note saved in the log

Examples
    python3 Flight_test_moving_target_log_v2.py
    python3 Flight_test_moving_target_log_v2.py --connection /dev/ttyUSB0,57600 --north 15 --vel-n 0.5 --vel-e 0
    python3 Flight_test_moving_target_log_v2.py --stationary --start-alt 12
    python3 Flight_test_moving_target_log_v2.py --frame ned --north 20 --east 0
    python3 Flight_test_moving_target_log_v2.py --dropout DESCENT:0.4        # planned dropout, as in HITL
"""

import os

os.environ.setdefault("MAVLINK20", "1")          # before pymavlink is imported

import argparse
import csv
import json
import math
import select
import sys
import time
from datetime import datetime

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from pymavlink import mavutil

from drone_mavlink import DroneMavlink
# shared with the HITL script so both write the same TL_* columns and the same trajectory plot
from HITL_Moving_target_GPS_Log_v2 import DIAG_COLUMNS, STATE_NAMES, diag_values, parse_dropouts, save_trajectory_plot

DT = 0.2                         # target rate: 5 Hz
M_PER_DEG = 111111.0             # same flat-earth constant as the HITL script
DIAG_STALE_S = 2.5               # firmware diagnostics older than this are not logged as current

# message id -> rate (Hz). Rates only; nothing is changed on the vehicle except these stream rates.
STREAMS = {33: 5, 30: 5, 24: 2, 1: 1, 74: 2, 193: 1, 65: 2}   # GPI, ATTITUDE, GPS_RAW, SYS_STATUS, VFR_HUD, EKF, RC

PARAMS_TO_LOG = [
    "FOLL_ENABLE", "FOLL_SYSID", "FOLL_POS_P", "FOLL_OFS_TYPE", "FOLL_YAW_BEHAVE",
    "TLND_DESC_OFS", "TLND_FOLL_DIST", "TLND_HOVER_ALT", "TLND_INT_ALT", "TLND_INT_DIST", "TLND_DESC_SPD",
    "TLND_TRK_TMO", "TLND_TRK_OK", "TLND_HOLD_TMO", "TLND_HOLD_CLMB", "TLND_DESC_XYMX", "TLND_ABRT_XY",
    "TLND_TERM_LOST", "TLND_ABRT_CLMB", "TLND_ABRT_SPD", "TLND_RCV_TMO", "TLND_MAX_RETRY", "TLND_INIT_TMO",
    "TLND_APP_HYST", "TLND_TERM_BAND", "TLND_LOSS_TOL", "TLND_XY_TOL", "TLND_TD_HGT", "TLND_TD_CONF", "TLND_TD_MODE",
    # failsafe / flight context
    "FS_THR_ENABLE", "FS_GCS_ENABLE", "FS_EKF_ACTION", "BATT_FS_LOW_ACT", "BATT_FS_CRT_ACT",
    "RTL_ALT", "ANGLE_MAX", "LAND_SPEED", "WPNAV_SPEED", "PILOT_SPEED_UP",
]

LOG_FIELDS = [
    "event", "elapsed_s", "t_arm_s", "phase", "loop_dt_s",
    "flight_mode", "mode_change", "armed",
    # target (virtual, true position) and what was sent
    "target_sent", "target_muted", "target_ts_ms", "send_interval_s",
    "target_lat", "target_lon", "target_alt", "target_vx", "target_vy", "target_vz",
    "target_north_m", "target_east_m",
    # vehicle
    "gps_age_s", "drone_lat", "drone_lon", "drone_alt", "drone_relative_alt",
    "drone_vx", "drone_vy", "drone_vz", "drone_north_m", "drone_east_m",
    "horizontal_error_m", "height_above_target_m",
    "roll_deg", "pitch_deg", "yaw_deg", "groundspeed", "throttle_pct",
    "gps_fix", "gps_sats", "gps_hdop",
    "batt_v", "batt_a", "batt_pct",
    "ekf_flags", "ekf_vel_var", "ekf_hpos_var", "ekf_vpos_var", "ekf_compass_var",
    "rc1", "rc2", "rc3", "rc4",
    # firmware diagnostics (TL_*)
    "tl_state", "tl_state_name", "tl_age_s", "tl_dn", "tl_de", "tl_dd", "tl_on", "tl_oe", "tl_od",
    "tl_tvx", "tl_tvy", "tl_tvz", "tl_cvx", "tl_cvy", "tl_cvz", "tl_pvx", "tl_pvy", "tl_pvz",
    "tl_flg", "tl_cnt_s",
    "details",
]


# ============================================================
# Telemetry cache: everything the vehicle sends, kept as the latest value
# ============================================================

class Telemetry:
    """Message hook: sees every message pymavlink parses, so nothing is lost while the script blocks."""

    def __init__(self, conn):
        self.conn = conn
        self.gps = None            # (rx_monotonic, dict)
        self.att = None
        self.gps_raw = None
        self.sys = None
        self.vfr = None
        self.ekf = None
        self.rc = None
        self.armed = None
        self.custom_mode = None
        self.texts = []            # (rx_monotonic, severity, text) not yet logged
        self._chunks = {}
        self._mode_names = {}
        try:
            self._mode_names = {v: k for k, v in conn.mav_conn.mode_mapping().items()}
        except Exception:
            pass
        self._mode_names.setdefault(29, "TARLAND")

    def mode_name(self):
        if self.custom_mode is None:
            return None
        return self._mode_names.get(self.custom_mode, f"MODE_{self.custom_mode}")

    def hook(self, conn, msg):
        kind = msg.get_type()
        if kind == "BAD_DATA" or msg.get_srcSystem() != conn.target_system:
            return
        now = time.monotonic()

        if kind == "HEARTBEAT":
            if msg.type == mavutil.mavlink.MAV_TYPE_GCS or msg.get_srcComponent() != conn.target_component:
                return
            self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            self.custom_mode = msg.custom_mode
        elif kind == "GLOBAL_POSITION_INT":
            self.gps = (now, {
                "lat": msg.lat / 1e7, "lon": msg.lon / 1e7, "alt": msg.alt / 1000.0,
                "relative_alt": msg.relative_alt / 1000.0,
                "vx": msg.vx / 100.0, "vy": msg.vy / 100.0, "vz": msg.vz / 100.0,
            })
        elif kind == "ATTITUDE":
            self.att = {"roll": math.degrees(msg.roll), "pitch": math.degrees(msg.pitch),
                        "yaw": math.degrees(msg.yaw)}
        elif kind == "GPS_RAW_INT":
            self.gps_raw = {"fix": msg.fix_type, "sats": msg.satellites_visible, "hdop": msg.eph / 100.0}
        elif kind == "SYS_STATUS":
            self.sys = {"v": msg.voltage_battery / 1000.0, "a": msg.current_battery / 100.0,
                        "pct": msg.battery_remaining}
        elif kind == "VFR_HUD":
            self.vfr = {"groundspeed": msg.groundspeed, "throttle": msg.throttle}
        elif kind == "EKF_STATUS_REPORT":
            self.ekf = {"flags": msg.flags, "vel": msg.velocity_variance, "hpos": msg.pos_horiz_variance,
                        "vpos": msg.pos_vert_variance, "compass": msg.compass_variance}
        elif kind == "RC_CHANNELS":
            self.rc = (msg.chan1_raw, msg.chan2_raw, msg.chan3_raw, msg.chan4_raw)
        elif kind == "STATUSTEXT":
            text = msg.text.decode("utf-8", "ignore") if isinstance(msg.text, bytes) else str(msg.text)
            text = text.rstrip("\x00")
            if not text:
                return
            ident = getattr(msg, "id", 0)
            if ident:                                   # chunked: join by id, the last chunk is < 50 chars
                if getattr(msg, "chunk_seq", 0) == 0:
                    self._chunks[ident] = ""
                text = self._chunks.get(ident, "") + text
                self._chunks[ident] = text
                if len(msg.text) >= 50:
                    return
                self._chunks.pop(ident, None)
            self.texts.append((now, msg.severity, text))

    def gps_age(self):
        return None if self.gps is None else time.monotonic() - self.gps[0]


def request_streams(conn):
    """Ask for the messages the log needs (fire and forget; rates reset at the next reboot)."""
    c = conn.mav_conn
    for msg_id, hz in STREAMS.items():
        c.mav.command_long_send(c.target_system, c.target_component,
                                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)
        time.sleep(0.05)


# ============================================================
# Log files
# ============================================================

class FlightLog:
    def __init__(self, log_root):
        self.t0 = time.monotonic()
        self.csv_dir = os.path.join(log_root, "CSV")
        self.plot_dir = os.path.join(log_root, "Plots")
        os.makedirs(self.csv_dir, exist_ok=True)
        os.makedirs(self.plot_dir, exist_ok=True)
        self.run_id = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S")
        stem = f"tarland_flight_test_moving_target_{self.run_id}"
        self.csv_path = os.path.join(self.csv_dir, stem + ".csv")
        self.summary_path = os.path.join(self.csv_dir, stem + "_summary.txt")
        self.traj_plot = os.path.join(self.plot_dir, stem + "_trajectory.png")
        self.timeline_plot = os.path.join(self.plot_dir, stem + "_timeline.png")
        self.file = open(self.csv_path, "w", newline="", buffering=1)
        self.writer = csv.DictWriter(self.file, fieldnames=LOG_FIELDS)
        self.writer.writeheader()
        self.t_arm = None
        print(f"CSV log: {self.csv_path}")

    def event(self, event, **values):
        row = {f: "" for f in LOG_FIELDS}
        row.update(values)
        row["event"] = event
        now = time.monotonic()
        row["elapsed_s"] = round(now - self.t0, 3)
        if self.t_arm is not None and "t_arm_s" not in values:
            row["t_arm_s"] = round(now - self.t_arm, 3)
        self.writer.writerow(row)
        self.file.flush()

    def close(self):
        if not self.file.closed:
            self.file.close()
        print(f"CSV saved: {self.csv_path}")


def snapshot_params(conn, log):
    values = {}
    for name in PARAMS_TO_LOG:
        values[name] = conn.get_param(name, timeout=1.5)
        log.event("PARAM", details=f"{name}={values[name]}")
    return values


# ============================================================
# Plots
# ============================================================

def save_timeline(path, rows, params, mode_events):
    """Height, horizontal error, TARLAND state, target age and lean angles vs time since arming."""
    if not rows:
        return

    def col(n):
        return [r.get(n, float("nan")) for r in rows]

    t = col("t")
    fig, ax = plt.subplots(5, 1, figsize=(12, 14), sharex=True)

    ax[0].plot(t, col("height"), color="#1F3A6E", label="height above target (script)")
    ax[0].plot(t, col("tl_dd"), color="#16a085", lw=1, alpha=0.8, label="TL_DD (firmware)")
    ofs, band = params.get("TLND_DESC_OFS"), params.get("TLND_TERM_BAND") or 0.0
    if ofs is not None:
        ax[0].axhline(ofs, color="#c0392b", ls="--", label=f"DESC_OFS {ofs:g} m")
        if band:
            ax[0].axhline(ofs + band, color="#2e7d32", ls=":", label=f"TERMINAL trigger {ofs + band:g} m")
    ax[0].set_ylabel("m")
    ax[0].set_title("Height above target")
    ax[0].legend(loc="upper right", fontsize=8)

    err = col("xy_err")
    ax[1].plot(t, err, color="#8e44ad", label="horizontal error (script)")
    ax[1].plot(t, col("tl_xy"), color="#16a085", lw=1, alpha=0.8, label="firmware xy")
    foll, tol = params.get("TLND_FOLL_DIST"), params.get("TLND_XY_TOL") or 0.0
    if foll is not None:
        ax[1].axhline(foll, color="#c0392b", ls="--", label=f"FOLL_DIST {foll:g} m")
        if tol:
            ax[1].axhline(foll + tol, color="#2e7d32", ls=":", label=f"+XY_TOL {foll + tol:g} m")
    finite = [v for v in err if v == v]
    ax[1].set_ylim(0, max(3.0, min(40.0, (max(finite) if finite else 3.0) * 1.05)))
    ax[1].set_ylabel("m")
    ax[1].set_title("Horizontal error to the true target")
    ax[1].legend(loc="upper right", fontsize=8)

    ax[2].step(t, col("tl_state"), where="post", color="#1F3A6E")
    ax[2].set_yticks(list(STATE_NAMES.keys()))
    ax[2].set_yticklabels(list(STATE_NAMES.values()), fontsize=7)
    ax[2].set_title("TARLAND state (TL_STATE)")

    ax[3].plot(t, col("tl_age"), color="#d35400", label="TL_AGE (firmware view of target age)")
    trk = params.get("TLND_TRK_TMO")
    if trk is not None:
        ax[3].axhline(trk, color="#c0392b", ls="--", label=f"TRK_TMO {trk:g} s")
    ax[3].set_ylabel("s")
    ax[3].set_title("Target age seen by the firmware")
    ax[3].legend(loc="upper right", fontsize=8)

    ax[4].plot(t, col("roll"), label="roll", color="#2c3e50")
    ax[4].plot(t, col("pitch"), label="pitch", color="#e67e22")
    ax[4].set_ylabel("deg")
    ax[4].set_xlabel("time since arming (s)")
    ax[4].set_title("Lean angles (large pitch/roll near touchdown = tip-over risk)")
    ax[4].legend(loc="upper right", fontsize=8)

    start = None                                   # grey = target messages not being sent
    for tt, s in zip(t, col("sent")):
        if s == 0 and start is None:
            start = tt
        elif s == 1 and start is not None:
            for a in ax:
                a.axvspan(start, tt, color="#999999", alpha=0.25)
            start = None
    if start is not None:
        for a in ax:
            a.axvspan(start, t[-1], color="#999999", alpha=0.25)

    for when, label in mode_events:                # black line + label at every flight-mode change
        for a in ax:
            a.axvline(when, color="black", lw=0.8)
        ax[0].text(when, 0.98, label, transform=ax[0].get_xaxis_transform(), rotation=90,
                   va="top", ha="right", fontsize=8)

    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"Timeline plot: {path}")


# ============================================================
# Keyboard (non-blocking)
# ============================================================

def read_command():
    """One typed line if there is one, else None. Never blocks."""
    if not sys.stdin or not sys.stdin.isatty():
        return None
    ready, _, _ = select.select([sys.stdin], [], [], 0)
    if ready:
        return sys.stdin.readline().rstrip("\n")
    return None


# ============================================================
# Main
# ============================================================

def parse_arguments():
    p = argparse.ArgumentParser(description="TARLAND flight test: pilot flies, script sends the target and logs",
                                formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    p.add_argument("--connection", default="udp:127.0.0.1:14550",
                   help="MAVLink link, e.g. udp:127.0.0.1:14550 or /dev/ttyUSB0,57600")
    p.add_argument("--target-sysid", type=int, default=42,
                   help="system id the target is published under (FOLL_SYSID must match, or be 0); 0 = own id")
    p.add_argument("--frame", choices=["body", "ned"], default="body",
                   help="body: --north/--east/--vel-* mean forward/right of the copter's nose at the moment the "
                        "target is started; ned: true north/east")
    p.add_argument("--north", type=float, default=20.0, help="start offset north (or forward) from the copter, m")
    p.add_argument("--east", type=float, default=0.0, help="start offset east (or right) from the copter, m")
    p.add_argument("--vel-n", type=float, default=0.6, help="target velocity north (or forward), m/s")
    p.add_argument("--vel-e", type=float, default=0.2, help="target velocity east (or right), m/s")
    p.add_argument("--stationary", action="store_true", help="target does not move")
    p.add_argument("--ground-amsl", type=float, default=None,
                   help="altitude AMSL of the target's ground (m); default: altitude of the arming point")
    p.add_argument("--start-alt", type=float, default=None,
                   help="start the target automatically once the copter is this high (m) instead of waiting for Enter")
    p.add_argument("--duration", type=float, default=0.0, help="stop after this many seconds of target (0 = until landed)")
    p.add_argument("--dropout", action="append", default=[], help="planned dropout STATE:SECONDS or @T:SECONDS")
    p.add_argument("--dropout-len", type=float, default=2.0, help="default length of the 'd' keyboard dropout, s")
    p.add_argument("--no-stream-request", action="store_true", help="do not ask the autopilot for extra message streams")
    p.add_argument("--ignore-param-check", action="store_true")
    p.add_argument("--log-root", default=os.path.expanduser("~/Ardupilot/TARLAND_logs/Flight_test"))
    return p.parse_args()


def to_ne(args, yaw_deg, a, b):
    """(a, b) = (north|forward, east|right) -> (north, east)."""
    if args.frame == "ned":
        return a, b
    y = math.radians(yaw_deg)
    return a * math.cos(y) - b * math.sin(y), a * math.sin(y) + b * math.cos(y)


def main():
    args = parse_arguments()
    dropouts = parse_dropouts(args.dropout)
    log = FlightLog(args.log_root)

    traj = {"dn": [], "de": [], "tn": [], "te": []}
    timeline, mode_events = [], []
    params, summary = {}, {"transitions": [], "modes": [], "texts": [], "notes": []}

    print("Connecting...")
    conn = DroneMavlink(connection_string=args.connection)
    conn.target_src_system = args.target_sysid if args.target_sysid > 0 else None
    tm = Telemetry(conn)
    conn.mav_conn.message_hooks.append(tm.hook)
    if not args.no_stream_request:
        request_streams(conn)

    try:
        log.event("SCRIPT_START", details=f"flight test; target sysid={conn.target_src_system}; frame={args.frame}; "
                                          f"offset=({args.north},{args.east}); vel=({args.vel_n},{args.vel_e}); "
                                          f"stationary={args.stationary}")

        # ---- parameters + pre-flight checks ----
        print("Reading parameters...")
        params = snapshot_params(conn, log)
        problems = []
        if params.get("FOLL_ENABLE") is not None and int(params["FOLL_ENABLE"]) != 1:
            problems.append(f"FOLL_ENABLE={params['FOLL_ENABLE']:g}, must be 1")
        sid = params.get("FOLL_SYSID")
        if sid is not None and conn.target_src_system is not None and int(sid) not in (0, conn.target_src_system):
            problems.append(f"FOLL_SYSID={sid:g} but the target is published as sysid {conn.target_src_system}")
        if params.get("TLND_DESC_OFS") is None:
            problems.append("TLND_* parameters not found: old firmware?")
        for pr in problems:
            print(f"PARAMETER PROBLEM: {pr}")
            log.event("PARAM_PROBLEM", details=pr)
        if problems and not args.ignore_param_check:
            raise SystemExit("Fix the parameters above (or use --ignore-param-check).")
        if params.get("TLND_TD_MODE") == 1:
            msg = ("TLND_TD_MODE=1 (match target velocity after contact) with a VIRTUAL target: the target is not "
                   "carrying the copter, so it would slide along the ground. Use TLND_TD_MODE=0 for this test.")
            print("WARNING:", msg)
            log.event("WARNING", details=msg)

        # ---- wait for GPS + heartbeat ----
        print("Waiting for GPS and heartbeat...")
        end = time.monotonic() + 30
        while (tm.gps is None or tm.armed is None) and time.monotonic() < end:
            conn.poll()
            time.sleep(0.1)
        if tm.gps is None:
            raise SystemExit("No GLOBAL_POSITION_INT received (check link / stream rates).")

        home = tm.gps[1]
        ref_lat, ref_lon = home["lat"], home["lon"]
        ground_amsl = args.ground_amsl if args.ground_amsl is not None else home["alt"] - home["relative_alt"]
        print(f"Reference lat={ref_lat:.7f} lon={ref_lon:.7f}; target ground = {ground_amsl:.1f} m AMSL")
        log.event("HOME_GPS", drone_lat=ref_lat, drone_lon=ref_lon, drone_alt=home["alt"],
                  drone_relative_alt=home["relative_alt"], target_alt=ground_amsl)

        cos_ref = math.cos(math.radians(ref_lat))
        print("\nReady. Arm and take off from the transmitter. "
              + ("The target starts automatically at %.0f m." % args.start_alt if args.start_alt else
                 "Hover where you want, then press ENTER here to start the target."))
        print("Keys: Enter=start  m=mute  d [s]=dropout  t=target stop/go  q=quit  other text=note\n")

        # ---- state ----
        phase = "WAIT_ARM"
        target = None                      # dict n, e, vn, ve once started
        target_moving = not args.stationary
        muted = False
        mute_until = None
        active_dropout = None
        dropout_until = None
        last_send = None
        last_mode, last_tl_state, last_armed = None, None, None
        has_flown = False
        tarland_t0 = None
        touchdown_err = None
        prev_loop = None
        next_tick = time.monotonic()
        tick = 0
        last_gps_used = None
        max_xy_tarland, min_height = 0.0, float("inf")
        last_stale_note = 0.0

        while True:
            loop_start = time.monotonic()
            loop_dt = DT if prev_loop is None else loop_start - prev_loop
            prev_loop = loop_start
            tick += 1
            conn.poll()

            armed = tm.armed
            mode = tm.mode_name()
            gps_ok = tm.gps is not None and tm.gps_age() < 1.5
            gps = tm.gps[1] if tm.gps else None
            att = tm.att or {}
            tl_diag = conn.get_latest_tarland_diagnostics()
            diag_fresh = "rx_time_s" in tl_diag and (loop_start - tl_diag["rx_time_s"]) < DIAG_STALE_S
            diag = diag_values(tl_diag) if diag_fresh else {}
            tl_state = diag.get("tl_state")
            tl_name = diag.get("tl_state_name")

            # ---- arm / mode / text events ----
            if armed != last_armed:
                if armed and log.t_arm is None:
                    log.t_arm = loop_start
                print(f"[ARMED] {last_armed} -> {armed}")
                log.event("ARM_CHANGE", armed=armed, details=f"{last_armed} -> {armed}")
                last_armed = armed
                phase = "FLYING" if armed else phase
            if mode != last_mode:
                t_arm = 0.0 if log.t_arm is None else loop_start - log.t_arm
                extra = f" (TARLAND state was {tl_name})" if tl_name and last_mode == "TARLAND" else ""
                print(f"[MODE] {last_mode} -> {mode}{extra}")
                log.event("MODE_CHANGE", flight_mode=mode, mode_change=f"{last_mode} -> {mode}",
                          tl_state_name=tl_name or "", details=extra.strip(),
                          drone_relative_alt="" if gps is None else gps["relative_alt"])
                mode_events.append((t_arm, f"{mode}"))
                summary["modes"].append({"t_arm_s": round(t_arm, 2), "mode": mode})
                if mode == "TARLAND":
                    tarland_t0 = loop_start
                last_mode = mode
            for rx_t, sev, text in tm.texts:
                print(f"[FC] {text}")
                log.event("STATUSTEXT", details=f"[sev {sev}] {text}")
                summary["texts"].append(text)
                if text.startswith("TL:") and "->" in text:
                    summary["transitions"].append(text)
            tm.texts.clear()
            if tl_state is not None and tl_state != last_tl_state:
                old = STATE_NAMES.get(last_tl_state, "-") if last_tl_state is not None else "-"
                print(f"[TARLAND STATE] {old} -> {tl_name}")
                log.event("TL_STATE_CHANGE", details=f"{old} -> {tl_name}", tl_state=tl_state, tl_state_name=tl_name)
                last_tl_state = tl_state

            if gps is not None:
                if gps["relative_alt"] >= 1.5 and armed:
                    has_flown = True

            # ---- keyboard ----
            cmd = read_command()
            if cmd is not None:
                c = cmd.strip()
                low = c.lower()
                if low == "" and target is None:
                    args.start_now = True
                elif low == "q":
                    log.event("USER_QUIT")
                    print("Quit requested; the vehicle is NOT touched.")
                    break
                elif low == "m":
                    muted = not muted
                    print(f"[TEST] target messages {'MUTED' if muted else 'RESUMED'}")
                    log.event("MUTE" if muted else "UNMUTE", details="keyboard")
                elif low.startswith("d"):
                    try:
                        length = float(low.split()[1]) if len(low.split()) > 1 else args.dropout_len
                    except ValueError:
                        length = args.dropout_len
                    mute_until = time.monotonic() + length
                    print(f"[TEST] dropout {length:g} s")
                    log.event("DROPOUT_START", details=f"keyboard {length:g}s")
                elif low == "t":
                    target_moving = not target_moving
                    print(f"[TEST] target {'MOVING' if target_moving else 'STOPPED'}")
                    log.event("TARGET_MOVING" if target_moving else "TARGET_STOPPED", details="keyboard")
                elif c:
                    print(f"[NOTE] {c}")
                    log.event("NOTE", details=c)
                    summary["notes"].append(c)

            # ---- start the target ----
            want_start = getattr(args, "start_now", False) or (
                args.start_alt is not None and gps is not None and gps["relative_alt"] >= args.start_alt and armed)
            if target is None and want_start:
                if not gps_ok or not armed:
                    print("Not started: vehicle must be armed with a fresh GPS position.")
                    args.start_now = False
                else:
                    yaw = att.get("yaw", 0.0)
                    off_n, off_e = to_ne(args, yaw, args.north, args.east)
                    vn, ve = (0.0, 0.0) if args.stationary else to_ne(args, yaw, args.vel_n, args.vel_e)
                    drone_n = (gps["lat"] - ref_lat) * M_PER_DEG
                    drone_e = (gps["lon"] - ref_lon) * M_PER_DEG * cos_ref
                    target = {"n": drone_n + off_n, "e": drone_e + off_e, "vn": vn, "ve": ve}
                    phase = "TARGET_ON"
                    print(f"[TARGET] started {math.hypot(off_n, off_e):.1f} m from the copter "
                          f"(N {off_n:+.1f}, E {off_e:+.1f}), velocity N {vn:+.2f} E {ve:+.2f} m/s. "
                          "Now switch to TARLAND.")
                    log.event("TARGET_INITIALIZED", target_north_m=target["n"], target_east_m=target["e"],
                              target_vx=vn, target_vy=ve, target_alt=ground_amsl, yaw_deg=yaw,
                              details=f"offset N {off_n:.2f} E {off_e:.2f} from the copter at start")

            # ---- move + send the target (send FIRST) ----
            sent, ts_ms, send_interval = 0, "", ""
            t_lat = t_lon = t_north = t_east = ""
            t_vx = t_vy = ""
            if target is not None:
                vn = target["vn"] if target_moving else 0.0
                ve = target["ve"] if target_moving else 0.0
                target["n"] += vn * loop_dt
                target["e"] += ve * loop_dt
                t_lat = ref_lat + target["n"] / M_PER_DEG
                t_lon = ref_lon + target["e"] / (M_PER_DEG * cos_ref)
                t_north, t_east, t_vx, t_vy = target["n"], target["e"], vn, ve

                now = time.monotonic()
                if dropout_until is not None and now >= dropout_until:
                    log.event("DROPOUT_END", details=f"{active_dropout['spec']}")
                    print(f"[TEST] target updates resumed ({active_dropout['spec']})")
                    dropout_until = active_dropout = None
                if mute_until is not None and now >= mute_until:
                    log.event("DROPOUT_END", details="keyboard")
                    print("[TEST] target updates resumed")
                    mute_until = None
                blocked = muted or (dropout_until is not None) or (mute_until is not None)

                if not blocked:
                    s0 = time.monotonic()
                    ts_ms = conn.follow_target(t_lat, t_lon, ground_amsl, vn, ve, 0.0)
                    sent = 1
                    if last_send is not None:
                        send_interval = round(s0 - last_send, 6)
                    last_send = s0

                if dropout_until is None:
                    for d in dropouts:
                        if d["fired"]:
                            continue
                        t_rel = 0.0 if tarland_t0 is None else loop_start - tarland_t0
                        if (d["kind"] == "time" and tarland_t0 is not None and t_rel >= d["at"]) or \
                                (d["kind"] == "state" and tl_name == d["state"]):
                            d["fired"] = True
                            active_dropout = d
                            dropout_until = time.monotonic() + d["duration"]
                            print(f"[TEST] stopping target updates for {d['duration']:g}s ({d['spec']})")
                            log.event("DROPOUT_START", details=f"{d['spec']} duration={d['duration']:g}s")
                            break

            # ---- derived vehicle values ----
            row_vals = {}
            distance = height = float("nan")
            if gps is not None:
                dn = (gps["lat"] - ref_lat) * M_PER_DEG
                de = (gps["lon"] - ref_lon) * M_PER_DEG * cos_ref
                height = gps["alt"] - ground_amsl
                if target is not None:
                    distance = math.hypot(target["n"] - dn, target["e"] - de)
                    traj["dn"].append(dn); traj["de"].append(de)
                    traj["tn"].append(target["n"]); traj["te"].append(target["e"])
                row_vals.update(drone_lat=gps["lat"], drone_lon=gps["lon"], drone_alt=gps["alt"],
                                drone_relative_alt=gps["relative_alt"], drone_vx=gps["vx"], drone_vy=gps["vy"],
                                drone_vz=gps["vz"], drone_north_m=dn, drone_east_m=de, height_above_target_m=height)
                if target is not None:
                    row_vals["horizontal_error_m"] = distance
                    if mode == "TARLAND" and distance == distance:
                        max_xy_tarland = max(max_xy_tarland, distance)
                if mode == "TARLAND" and height == height:
                    min_height = min(min_height, height)
            if not gps_ok and gps is not None and loop_start - last_stale_note > 5:
                last_stale_note = loop_start
                print(f"WARNING: GPS data {tm.gps_age():.1f} s old")
                log.event("GPS_STALE", details=f"GLOBAL_POSITION_INT age {tm.gps_age():.2f}s")

            g = tm.gps_raw or {}
            s = tm.sys or {}
            v = tm.vfr or {}
            e = tm.ekf or {}
            rc = tm.rc or ("", "", "", "")
            t_arm_now = "" if log.t_arm is None else round(loop_start - log.t_arm, 3)

            # log every tick once armed; once a second while waiting on the ground
            if armed or tick % 5 == 0:
                log.event(
                    "SNAPSHOT", phase=phase, loop_dt_s=round(loop_dt, 4), flight_mode=mode, armed=armed,
                    target_sent=sent if target is not None else "", target_muted=int(muted) if target else "",
                    target_ts_ms=ts_ms, send_interval_s=send_interval,
                    target_lat=t_lat, target_lon=t_lon, target_alt=ground_amsl if target else "",
                    target_vx=t_vx, target_vy=t_vy, target_vz=0.0 if target else "",
                    target_north_m=t_north, target_east_m=t_east,
                    gps_age_s="" if tm.gps is None else round(tm.gps_age(), 3),
                    roll_deg=att.get("roll", ""), pitch_deg=att.get("pitch", ""), yaw_deg=att.get("yaw", ""),
                    groundspeed=v.get("groundspeed", ""), throttle_pct=v.get("throttle", ""),
                    gps_fix=g.get("fix", ""), gps_sats=g.get("sats", ""), gps_hdop=g.get("hdop", ""),
                    batt_v=s.get("v", ""), batt_a=s.get("a", ""), batt_pct=s.get("pct", ""),
                    ekf_flags=e.get("flags", ""), ekf_vel_var=e.get("vel", ""), ekf_hpos_var=e.get("hpos", ""),
                    ekf_vpos_var=e.get("vpos", ""), ekf_compass_var=e.get("compass", ""),
                    rc1=rc[0], rc2=rc[1], rc3=rc[2], rc4=rc[3],
                    t_arm_s=t_arm_now, **row_vals, **diag)

            if armed and target is not None:
                tl_dn, tl_de = diag.get("tl_dn", float("nan")), diag.get("tl_de", float("nan"))
                timeline.append({
                    "t": loop_start - log.t_arm, "height": height, "xy_err": distance,
                    "tl_dd": diag.get("tl_dd", float("nan")), "tl_xy": math.hypot(tl_dn, tl_de),
                    "tl_state": diag.get("tl_state", float("nan")), "tl_age": diag.get("tl_age_s", float("nan")),
                    "roll": att.get("roll", float("nan")), "pitch": att.get("pitch", float("nan")), "sent": sent})

            if gps is not None and sent is not None and tick % 5 == 0 and armed:
                print(f"t={t_arm_now:>7} | {phase:<9} | {str(mode):<9} | state={str(tl_name or '-'):<10} | "
                      f"height={height:6.2f} m | XY err={distance:6.2f} m | age={diag.get('tl_age_s', float('nan')):5.2f} s | "
                      f"{('SENT' if sent else 'NO MSG') if target is not None else 'no target yet'}")

            # touchdown accuracy: error when the vehicle stops on the ground while TARLAND is landing
            if (touchdown_err is None and target is not None and gps is not None and height < 0.6
                    and math.sqrt(gps["vx"] ** 2 + gps["vy"] ** 2 + gps["vz"] ** 2) < 0.05
                    and tl_name in ("TERMINAL", "TOUCHDOWN")):
                touchdown_err = distance
                print(f"[TOUCHDOWN] stopped on the ground: horizontal error at contact = {distance:.2f} m")
                log.event("TOUCHDOWN_CONTACT", horizontal_error_m=distance, height_above_target_m=height,
                          details=f"horizontal error at ground contact = {distance:.3f} m")

            # ---- stop conditions ----
            if has_flown and armed is False:
                print("Vehicle disarmed after flight - stopping.")
                log.event("EXPERIMENT_STOPPED", details=f"disarmed; error at contact={touchdown_err}")
                break
            if args.duration and tarland_t0 is not None and loop_start - tarland_t0 >= args.duration:
                print(f"Duration limit {args.duration:g}s reached - stopping the script (vehicle untouched).")
                log.event("EXPERIMENT_TIMEOUT", details=f"{args.duration:g}s")
                break

            next_tick += DT
            remaining = next_tick - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            elif remaining < -DT:
                log.event("SCHEDULE_OVERRUN", details=f"loop late by {-remaining:.3f}s")
                next_tick = time.monotonic()

        summary["touchdown_error_m"] = touchdown_err
        summary["max_xy_error_in_tarland_m"] = round(max_xy_tarland, 2)
        summary["min_height_in_tarland_m"] = None if min_height == float("inf") else round(min_height, 2)

    except KeyboardInterrupt:
        print("\nInterrupted by user (the vehicle is NOT touched).")
        log.event("USER_INTERRUPT")
    except Exception as exc:
        log.event("PYTHON_EXCEPTION", details=repr(exc))
        raise
    finally:
        log.close()
        try:
            summary["params"] = params
            with open(log.summary_path, "w") as f:
                json.dump(summary, f, indent=2, default=str)
            print(f"Summary: {log.summary_path}")
            save_trajectory_plot(log.traj_plot, traj["de"], traj["dn"], traj["te"], traj["tn"])
            save_timeline(log.timeline_plot, timeline, params, mode_events)
        except Exception as exc:
            print(f"Plot/summary failed: {exc!r}")


if __name__ == "__main__":
    main()
