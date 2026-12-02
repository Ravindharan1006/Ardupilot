#!/usr/bin/env python3
"""
TarLand moving-target SITL experiment runner.

Architecture
------------
1. Vehicle control/telemetry: DroneMavlink -> udp:127.0.0.1:14550
2. FOLLOW_TARGET publisher: udpin:127.0.0.1:14560
   (waits for the ArduPilot SERIAL1-side heartbeat before transmitting)
3. TarLand diagnostics: udpin:127.0.0.1:14551
   (receives NAMED_VALUE_FLOAT messages)
4. Logs: timestamped CSV, event text file, and plots.

Run from the repository's python/ directory, or ensure that directory is
on PYTHONPATH so that drone_mavlink.py and its mavlink_interface dependency
can be imported.

This script intentionally keeps target publishing independent of the
DroneMavlink wrapper. It uses the same FOLLOW_TARGET payload fields as
DroneMavlink.follow_target(), while preserving the SITL target-port routing.
"""

import argparse
import csv
import math
import os
import socket
import sys
import time
import traceback
from datetime import datetime
from pathlib import Path

from pymavlink import mavutil

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    HAVE_MATPLOTLIB = True
except Exception:
    HAVE_MATPLOTLIB = False
    plt = None

try:
    from drone_mavlink import DroneMavlink
except ImportError as exc:
    raise SystemExit(
        "Could not import DroneMavlink. Run this script from the repository "
        "python/ directory, or add that directory to PYTHONPATH."
    ) from exc


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

VEHICLE_CONNECTION = "udp:127.0.0.1:14550"
DIAGNOSTIC_CONNECTION = "udpin:127.0.0.1:14551"
TARGET_CONNECTION = "udpin:127.0.0.1:14560"

TARGET_SYSID = 42
TARGET_COMPID = mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER

TARGET_RATE_HZ = 5.0
LOOP_DT = 1.0 / TARGET_RATE_HZ
TAKEOFF_ALT_M = 10.0

TARGET_INITIAL_NORTH_M = 20.0
TARGET_INITIAL_EAST_M = 0.0
TARGET_VEL_N_MPS = 0.6
TARGET_VEL_E_MPS = 0.2
TARGET_VEL_D_MPS = 0.0

TARGET_CAPABILITIES = 0x03
EARTH_RADIUS_M = 6378137.0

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

DIAGNOSTIC_NAMES = (
    "TL_STATE",
    "TL_AGE",
    "TL_DN",
    "TL_DE",
    "TL_DD",
    "TL_ON",
    "TL_OE",
    "TL_OD",
    "TL_TVX",
    "TL_TVY",
    "TL_TVZ",
    "TL_CVX",
    "TL_CVY",
    "TL_CVZ",
)

LOG_FIELDS = [
    "event",
    "elapsed_s",
    "loop_dt_s",
    "scheduled_dt_s",
    "flight_mode",
    "mode_change",
    "armed",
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
    "target_packets_sent",
    "target_enabled",
    "target_age_s",
] + [name.lower() for name in DIAGNOSTIC_NAMES] + ["details"]


# ---------------------------------------------------------------------------
# Geographic helpers
# ---------------------------------------------------------------------------

def offset_lat_lon(lat_deg, lon_deg, north_m, east_m):
    """Apply a local north/east displacement to a WGS84 latitude/longitude."""
    lat_rad = math.radians(lat_deg)
    d_lat = north_m / EARTH_RADIUS_M
    cos_lat = max(1e-8, math.cos(lat_rad))
    d_lon = east_m / (EARTH_RADIUS_M * cos_lat)
    return (
        lat_deg + math.degrees(d_lat),
        lon_deg + math.degrees(d_lon),
    )


def gps_values(gps):
    """
    Normalize the DroneMavlink GPS return value.
    Returns None if the position is absent or invalid.
    """
    if gps is None:
        return None

    if isinstance(gps, dict):
        lat = gps.get("lat")
        lon = gps.get("lon")
        alt = gps.get("alt")
        relative_alt = gps.get("relative_alt")
        vx = gps.get("vx", float("nan"))
        vy = gps.get("vy", float("nan"))
        vz = gps.get("vz", float("nan"))
    elif isinstance(gps, (tuple, list)) and len(gps) >= 3:
        lat, lon, alt = gps[:3]
        relative_alt = gps[3] if len(gps) > 3 else float("nan")
        vx = gps[4] if len(gps) > 4 else float("nan")
        vy = gps[5] if len(gps) > 5 else float("nan")
        vz = gps[6] if len(gps) > 6 else float("nan")
    else:
        lat = getattr(gps, "lat", None)
        lon = getattr(gps, "lon", None)
        alt = getattr(gps, "alt", None)
        relative_alt = getattr(gps, "relative_alt", float("nan"))
        vx = getattr(gps, "vx", float("nan"))
        vy = getattr(gps, "vy", float("nan"))
        vz = getattr(gps, "vz", float("nan"))

    if lat is None or lon is None or alt is None:
        return None

    lat = float(lat)
    lon = float(lon)
    # Also accept raw GLOBAL_POSITION_INT integer-scaled coordinates.
    if abs(lat) > 90.0:
        lat /= 1e7
    if abs(lon) > 180.0:
        lon /= 1e7
    if abs(float(alt)) > 100000.0:
        alt = float(alt) / 1000.0

    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        return None

    return {
        "lat": lat,
        "lon": lon,
        "alt": float(alt),
        "relative_alt": float(relative_alt) if relative_alt is not None else float("nan"),
        "vx": float(vx) if vx is not None else float("nan"),
        "vy": float(vy) if vy is not None else float("nan"),
        "vz": float(vz) if vz is not None else float("nan"),
    }


# ---------------------------------------------------------------------------
# Experiment runner
# ---------------------------------------------------------------------------

class TarlandSITL:
    def __init__(self, args):
        self.args = args
        self.start_monotonic = time.monotonic()
        self.previous_loop_time = None
        self.last_mode = None

        self.connection = None
        self.target = None
        self.diagnostics = None

        self.target_packets_sent = 0
        self.target_enabled = True
        self.target_last_send_s = float("nan")
        self.latest_diag = {}
        self.latest_state = None

        self.home = None
        self.target_lat = None
        self.target_lon = None
        self.target_alt = None

        self.run_id = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S")
        default_root = Path(__file__).resolve().parent.parent / "TARLAND_logs" / "Moving_target" / "SITL"
        self.run_dir = Path(args.log_root).expanduser() if args.log_root else default_root
        self.run_dir = self.run_dir / self.run_id
        self.csv_dir = self.run_dir / "CSV"
        self.plot_dir = self.run_dir / "Plots"
        self.events_dir = self.run_dir / "Events"
        for folder in (self.csv_dir, self.plot_dir, self.events_dir):
            folder.mkdir(parents=True, exist_ok=True)

        self.csv_path = self.csv_dir / "tarland_sitl_log.csv"
        self.events_path = self.events_dir / "tarland_events.txt"
        self.trajectory_plot_path = self.plot_dir / "tarland_trajectory.png"
        self.timeline_plot_path = self.plot_dir / "tarland_state_timeline.png"
        self.age_plot_path = self.plot_dir / "target_age.png"

        self.csv_file = open(self.csv_path, "w", newline="", buffering=1)
        self.csv_writer = csv.DictWriter(self.csv_file, fieldnames=LOG_FIELDS)
        self.csv_writer.writeheader()
        self.events_file = open(self.events_path, "w", buffering=1)

        self.drone_north = []
        self.drone_east = []
        self.target_north = []
        self.target_east = []
        self.elapsed_samples = []
        self.state_samples = []
        self.target_age_samples = []

        print(f"Run directory: {self.run_dir}")
        print(f"CSV: {self.csv_path}")

    def elapsed(self):
        return time.monotonic() - self.start_monotonic

    def event(self, name, details="", **values):
        row = {field: "" for field in LOG_FIELDS}
        row.update(values)
        row["event"] = name
        row["elapsed_s"] = round(self.elapsed(), 6)
        row["details"] = details
        self.csv_writer.writerow(row)
        self.csv_file.flush()

        line = f"[{row['elapsed_s']:10.3f}s] {name}"
        if details:
            line += f" | {details}"
        self.events_file.write(line + "\n")
        print(line)

    def connect(self):
        print(f"Connecting vehicle: {VEHICLE_CONNECTION}")
        self.connection = DroneMavlink(connection_string=VEHICLE_CONNECTION)

        print(f"Opening diagnostic listener: {DIAGNOSTIC_CONNECTION}")
        self.diagnostics = mavutil.mavlink_connection(DIAGNOSTIC_CONNECTION)

        print(f"Opening target publisher: {TARGET_CONNECTION}")
        self.target = mavutil.mavlink_connection(
            TARGET_CONNECTION,
            source_system=TARGET_SYSID,
            source_component=TARGET_COMPID,
        )

        # The ArduPilot SERIAL1-side endpoint must be alive before we publish.
        print("Waiting for heartbeat on target/serial1 link...")
        hb = self.target.wait_heartbeat(timeout=self.args.heartbeat_timeout)
        if hb is None:
            raise TimeoutError(
                f"No heartbeat received on {TARGET_CONNECTION} within "
                f"{self.args.heartbeat_timeout:.1f} s. Check the SITL SERIAL1 "
                "UDP endpoint and its port mapping."
            )
        print(
            f"Target link heartbeat: system={self.target.target_system}, "
            f"component={self.target.target_component}"
        )
        self.event(
            "CONNECTIONS_READY",
            details="Vehicle, diagnostic and target links initialized",
        )

    def get_mode(self):
        try:
            mode = self.connection.get_mode()
            return mode if mode is not None else "UNKNOWN"
        except Exception as exc:
            return f"UNAVAILABLE:{exc}"

    def set_mode(self, mode):
        self.event("MODE_CHANGE_REQUEST", details=f"Requesting {mode}", mode_change=mode)
        result = self.connection.set_mode(mode)
        if result is False:
            raise RuntimeError(f"DroneMavlink rejected mode request: {mode}")

        # Wait for the mode to be observable, without assuming one ACK is enough.
        deadline = time.monotonic() + self.args.mode_timeout
        while time.monotonic() < deadline:
            observed = self.get_mode()
            if observed == mode:
                self.log_mode_change(observed)
                return True
            time.sleep(0.2)

        observed = self.get_mode()
        raise TimeoutError(
            f"Mode change to {mode} was not observed within "
            f"{self.args.mode_timeout:.1f}s (last mode: {observed})."
        )

    def log_mode_change(self, mode):
        if mode != self.last_mode:
            previous = self.last_mode
            self.last_mode = mode
            self.event(
                "MODE_OBSERVED",
                details=f"{previous} -> {mode}",
                flight_mode=mode,
                mode_change=f"{previous} -> {mode}",
            )

    def wait_for_gps(self):
        deadline = time.monotonic() + self.args.gps_timeout
        while time.monotonic() < deadline:
            gps = gps_values(self.connection.get_gps_position())
            if gps is not None:
                return gps
            time.sleep(0.25)
        raise TimeoutError("No valid GLOBAL_POSITION_INT GPS snapshot received.")

    def wait_for_armed(self, desired=True):
        deadline = time.monotonic() + self.args.arm_timeout
        while time.monotonic() < deadline:
            armed = self.connection.is_armed()
            if armed is desired:
                return True
            time.sleep(0.2)
        raise TimeoutError(
            f"Vehicle did not become {'armed' if desired else 'disarmed'} "
            f"within {self.args.arm_timeout:.1f}s."
        )

    def takeoff(self):
        self.set_mode("GUIDED")
        self.home = self.wait_for_gps()
        self.event(
            "HOME_GPS",
            details="Initial vehicle GPS reference",
            drone_lat=self.home["lat"],
            drone_lon=self.home["lon"],
            drone_alt=self.home["alt"],
            drone_relative_alt=self.home["relative_alt"],
            drone_vx=self.home["vx"],
            drone_vy=self.home["vy"],
            drone_vz=self.home["vz"],
        )

        # Keep the working SITL yaw alignment step before arming.
        try:
            self.connection.drone_yaw_alignment_fix()
        except Exception as exc:
            self.event("YAW_ALIGNMENT_WARNING", details=repr(exc))

        self.event("ARM_REQUEST")
        self.connection.arm_vehicle()
        self.wait_for_armed(True)
        self.event("ARMED")

        self.event("TAKEOFF_REQUEST", details=f"Altitude={TAKEOFF_ALT_M:.1f}m")
        self.connection.takeoff(TAKEOFF_ALT_M, wait_for_altitude=False)

        deadline = time.monotonic() + self.args.takeoff_timeout
        while time.monotonic() < deadline:
            gps = gps_values(self.connection.get_gps_position())
            if gps is not None:
                self.event(
                    "TAKEOFF_ALTITUDE_CHECK",
                    drone_relative_alt=gps["relative_alt"],
                    details=f"Target={TAKEOFF_ALT_M:.1f}m",
                )
                if gps["relative_alt"] >= TAKEOFF_ALT_M - self.args.takeoff_tolerance:
                    self.event("TAKEOFF_REACHED", drone_relative_alt=gps["relative_alt"])
                    break
            time.sleep(0.5)
        else:
            raise TimeoutError(
                f"Vehicle did not reach {TAKEOFF_ALT_M:.1f}m within "
                f"{self.args.takeoff_timeout:.1f}s."
            )

        self.set_mode("TARLAND")
        self.initialize_target()

    def initialize_target(self):
        self.target_lat, self.target_lon = offset_lat_lon(
            self.home["lat"],
            self.home["lon"],
            TARGET_INITIAL_NORTH_M,
            TARGET_INITIAL_EAST_M,
        )
        self.target_alt = self.home["alt"]
        self.event(
            "TARGET_INITIALIZED",
            details=(
                f"Initial offset N={TARGET_INITIAL_NORTH_M:.2f}m, "
                f"E={TARGET_INITIAL_EAST_M:.2f}m"
            ),
            target_lat=self.target_lat,
            target_lon=self.target_lon,
            target_alt=self.target_alt,
            target_vx=TARGET_VEL_N_MPS,
            target_vy=TARGET_VEL_E_MPS,
            target_vz=TARGET_VEL_D_MPS,
        )

    def send_follow_target(self):
        if not self.target_enabled:
            return False

        now = time.monotonic()
        timestamp_us = int(time.time() * 1e6)

        self.target.mav.follow_target_send(
            timestamp_us,
            TARGET_CAPABILITIES,
            int(self.target_lat * 1e7),
            int(self.target_lon * 1e7),
            float(self.target_alt),
            [float(TARGET_VEL_N_MPS), float(TARGET_VEL_E_MPS), float(TARGET_VEL_D_MPS)],
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            0,
        )
        self.target_packets_sent += 1
        self.target_last_send_s = now - self.start_monotonic
        return True

    def process_diagnostics(self):
        """Drain pending NAMED_VALUE_FLOAT diagnostics without blocking."""
        if self.diagnostics is None:
            return

        while True:
            msg = self.diagnostics.recv_match(
                type="NAMED_VALUE_FLOAT", blocking=False
            )
            if msg is None:
                break

            try:
                name = msg.name
                if isinstance(name, bytes):
                    name = name.decode("ascii", errors="ignore")
                name = str(name).strip("\x00 ")
                value = float(msg.value)
                if name in DIAGNOSTIC_NAMES:
                    self.latest_diag[name] = value
                    if name == "TL_STATE":
                        state = int(round(value))
                        if state != self.latest_state:
                            old = self.latest_state
                            self.latest_state = state
                            state_name = STATE_NAMES.get(state, f"STATE_{state}")
                            self.event(
                                "TARLAND_STATE_CHANGE",
                                details=f"{old} -> {state} ({state_name})",
                                tl_state=value,
                            )
            except Exception as exc:
                self.event("DIAGNOSTIC_PARSE_WARNING", details=repr(exc))

    def target_age(self):
        if not math.isfinite(self.target_last_send_s):
            return float("nan")
        return max(0.0, self.elapsed() - self.target_last_send_s)

    def snapshot(self, event_name="SAMPLE"):
        gps = self.get_latest_gps_nonblocking()
        if gps is None:
            self.event("GPS_SNAPSHOT_MISSING", details="Skipping sample: GPS unavailable")
            return       
        drone_n = math.radians(gps["lat"] - self.home["lat"]) * EARTH_RADIUS_M
        drone_e = (
            math.radians(gps["lon"] - self.home["lon"])
            * EARTH_RADIUS_M
            * math.cos(math.radians(self.home["lat"]))
        )
        target_n = math.radians(self.target_lat - self.home["lat"]) * EARTH_RADIUS_M
        target_e = (
            math.radians(self.target_lon - self.home["lon"])
            * EARTH_RADIUS_M
            * math.cos(math.radians(self.home["lat"]))
        )
        error = math.hypot(target_n - drone_n, target_e - drone_e)

        mode = self.get_mode()
        self.log_mode_change(mode)
        try:
            armed = self.connection.is_armed()
        except Exception:
            armed = None

        age = self.target_age()
        row = {
            "loop_dt_s": round(self.current_loop_dt, 6),
            "scheduled_dt_s": LOOP_DT,
            "flight_mode": mode,
            "armed": armed,
            "target_lat": self.target_lat,
            "target_lon": self.target_lon,
            "target_alt": self.target_alt,
            "target_vx": TARGET_VEL_N_MPS,
            "target_vy": TARGET_VEL_E_MPS,
            "target_vz": TARGET_VEL_D_MPS,
            "target_north_m": target_n,
            "target_east_m": target_e,
            "drone_lat": gps["lat"],
            "drone_lon": gps["lon"],
            "drone_alt": gps["alt"],
            "drone_relative_alt": gps["relative_alt"],
            "drone_vx": gps["vx"],
            "drone_vy": gps["vy"],
            "drone_vz": gps["vz"],
            "drone_north_m": drone_n,
            "drone_east_m": drone_e,
            "horizontal_error_m": error,
            "target_packets_sent": self.target_packets_sent,
            "target_enabled": self.target_enabled,
            "target_age_s": age,
        }
        for name in DIAGNOSTIC_NAMES:
            row[name.lower()] = self.latest_diag.get(name, "")

        self.event(event_name, **row)

        self.drone_north.append(drone_n)
        self.drone_east.append(drone_e)
        self.target_north.append(target_n)
        self.target_east.append(target_e)
        self.elapsed_samples.append(self.elapsed())
        self.state_samples.append(self.latest_diag.get("TL_STATE", float("nan")))
        self.target_age_samples.append(age)

    def step(self):
        loop_start = time.monotonic()
        if self.previous_loop_time is None:
            dt = LOOP_DT
        else:
            dt = loop_start - self.previous_loop_time
        self.previous_loop_time = loop_start
        self.current_loop_dt = dt

        # Integrate the target trajectory using measured elapsed time.
        # Target velocity components are NED-compatible north/east m/s.
        self.target_lat, self.target_lon = offset_lat_lon(
            self.target_lat,
            self.target_lon,
            TARGET_VEL_N_MPS * dt,
            TARGET_VEL_E_MPS * dt,
        )

        send_start = self.elapsed()
        sent = self.send_follow_target()
        send_end = self.elapsed()

        self.process_diagnostics()
        self.snapshot(
            "TARGET_UPDATE_AND_DRONE_SNAPSHOT" if sent else "TARGET_DISABLED_SAMPLE"
        )

        # Attach send timing to the latest CSV sample as a separate event row.
        self.event(
            "TARGET_SEND",
            details="FOLLOW_TARGET transmitted" if sent else "Target publisher paused",
            target_send_start_s=round(send_start, 6),
            target_send_end_s=round(send_end, 6),
            target_packets_sent=self.target_packets_sent,
            target_enabled=self.target_enabled,
        )

        remaining = LOOP_DT - (time.monotonic() - loop_start)
        if remaining > 0:
            time.sleep(remaining)

    def wait_for_state(self, desired_state, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.process_diagnostics()
            if self.latest_state == desired_state:
                return True
            self.step()
        return False

    def run_nominal(self):
        deadline = time.monotonic() + self.args.duration
        while time.monotonic() < deadline:
            self.step()
            if self.connection.is_armed() is False:
                self.event("VEHICLE_DISARMED", details="Vehicle disarmed; ending run")
                break

    def run_follow_loss_recovery(self):
        self.event("SCENARIO_START", details="Follow-loss and recovery")
        if not self.wait_for_state(2, self.args.state_wait_timeout):
            self.event("SCENARIO_WARNING", details="FOLLOW state not observed before timeout")
        loss_start = time.monotonic()
        self.target_enabled = False
        self.event("TARGET_LOSS_INJECTED", details=f"Duration={self.args.loss_duration:.1f}s")
        while time.monotonic() - loss_start < self.args.loss_duration:
            self.step()
        self.target_enabled = True
        self.event("TARGET_RECOVERY_INJECTED")
        recovery_start = time.monotonic()
        while time.monotonic() - recovery_start < self.args.recovery_duration:
            self.step()
        self.event("SCENARIO_END", details="Follow-loss and recovery completed")

    def run_full_landing(self):
        self.event("SCENARIO_START", details="Full landing observation")
        deadline = time.monotonic() + self.args.timeout
        while time.monotonic() < deadline:
            self.step()
            if self.latest_state in (6, 10):
                self.event(
                    "LANDING_STATE_OBSERVED",
                    details=STATE_NAMES.get(self.latest_state, str(self.latest_state)),
                )
                return
            if self.connection.is_armed() is False:
                self.event("LANDING_COMPLETE", details="Vehicle disarmed")
                return
        self.event("SCENARIO_TIMEOUT", details="Full landing timeout reached")

    def run_terminal_loss(self):
        self.event("SCENARIO_START", details="Terminal target-loss test")
        if not self.wait_for_state(5, self.args.state_wait_timeout):
            self.event("SCENARIO_WARNING", details="TERMINAL state not observed before timeout")
        self.target_enabled = False
        self.event(
            "TERMINAL_TARGET_LOSS_INJECTED",
            details=f"Grace period={self.args.terminal_grace:.1f}s",
        )
        start = time.monotonic()
        while time.monotonic() - start < self.args.terminal_grace:
            self.step()
        self.target_enabled = True
        self.event("TARGET_RESTORED")
        for _ in range(max(1, int(self.args.recovery_duration / LOOP_DT))):
            self.step()
        self.event("SCENARIO_END", details="Terminal target-loss test completed")

    def run(self):
        self.connect()
        self.takeoff()

        # Allow the target stream to settle before beginning scenario timing.
        warmup_end = time.monotonic() + self.args.warmup
        while time.monotonic() < warmup_end:
            self.step()

        if self.args.scenario == "nominal":
            self.run_nominal()
        elif self.args.scenario == "follow-loss-recovery":
            self.run_follow_loss_recovery()
        elif self.args.scenario == "full-landing":
            self.run_full_landing()
        elif self.args.scenario == "terminal-loss":
            self.run_terminal_loss()
        else:
            raise ValueError(f"Unknown scenario: {self.args.scenario}")

    def save_plots(self):
        if not HAVE_MATPLOTLIB:
            self.event("PLOT_SKIPPED", details="matplotlib is not installed")
            return
        if not self.drone_north:
            return

        fig, ax = plt.subplots(figsize=(9, 8))
        ax.plot(self.drone_east, self.drone_north, linewidth=1.8, label="Drone")
        ax.plot(self.target_east, self.target_north, linewidth=1.8, label="Target")
        ax.scatter(self.drone_east[0], self.drone_north[0], marker="o", s=65, label="Drone start")
        ax.scatter(self.target_east[0], self.target_north[0], marker="o", s=65, label="Target start")
        ax.scatter(self.drone_east[-1], self.drone_north[-1], marker="x", s=85, label="Drone end")
        ax.scatter(self.target_east[-1], self.target_north[-1], marker="x", s=85, label="Target end")
        ax.set_xlabel("East (m)")
        ax.set_ylabel("North (m)")
        ax.set_title("TarLand SITL: Drone and Moving Target Trajectories")
        ax.grid(True)
        ax.legend()
        ax.axis("equal")
        fig.tight_layout()
        fig.savefig(self.trajectory_plot_path, dpi=250)
        plt.close(fig)

        valid = [
            (t, s) for t, s in zip(self.elapsed_samples, self.state_samples)
            if isinstance(s, (int, float)) and math.isfinite(s)
        ]
        if valid:
            fig, ax = plt.subplots(figsize=(11, 4))
            ax.step([x[0] for x in valid], [x[1] for x in valid], where="post")
            ax.set_yticks(sorted(set(int(round(x[1])) for x in valid)))
            ax.set_yticklabels([
                STATE_NAMES.get(int(round(s)), str(int(round(s))))
                for s in sorted(set(x[1] for x in valid))
            ])
            ax.set_xlabel("Elapsed time (s)")
            ax.set_ylabel("TarLand state")
            ax.set_title("TarLand State Timeline")
            ax.grid(True)
            fig.tight_layout()
            fig.savefig(self.timeline_plot_path, dpi=250)
            plt.close(fig)

        finite_age = [
            (t, a) for t, a in zip(self.elapsed_samples, self.target_age_samples)
            if isinstance(a, (int, float)) and math.isfinite(a)
        ]
        if finite_age:
            fig, ax = plt.subplots(figsize=(11, 4))
            ax.plot([x[0] for x in finite_age], [x[1] for x in finite_age])
            ax.set_xlabel("Elapsed time (s)")
            ax.set_ylabel("Time since last target packet (s)")
            ax.set_title("FOLLOW_TARGET Packet Age")
            ax.grid(True)
            fig.tight_layout()
            fig.savefig(self.age_plot_path, dpi=250)
            plt.close(fig)

        print(f"Plots saved under: {self.plot_dir}")

    def close(self):
        try:
            self.save_plots()
        except Exception:
            traceback.print_exc()

        if self.args.land_on_exit and self.connection is not None:
            try:
                armed = self.connection.is_armed()
                if armed:
                    self.event("LAND_ON_EXIT", details="Requesting LAND mode")
                    self.connection.set_mode("LAND")
            except Exception as exc:
                self.event("LAND_ON_EXIT_WARNING", details=repr(exc))

        for obj, label in (
            (self.target, "target"),
            (self.diagnostics, "diagnostics"),
        ):
            try:
                if obj is not None:
                    obj.close()
            except Exception as exc:
                print(f"Warning closing {label} link: {exc}")

        try:
            if self.connection is not None:
                self.connection.disconnect()
        except Exception as exc:
            print(f"Warning disconnecting vehicle: {exc}")

        try:
            if not self.csv_file.closed:
                self.csv_file.flush()
                self.csv_file.close()
            if not self.events_file.closed:
                self.events_file.flush()
                self.events_file.close()
        except Exception:
            pass


    def get_latest_gps_nonblocking(self):
        """
        Read the latest GLOBAL_POSITION_INT without blocking.
        Uses pymavlink's message cache if no new GPS packet arrives.
        """
        mav_conn = self.connection.mav_conn
        latest = None

        # Drain available MAVLink messages and retain the newest GPS packet.
        while True:
            msg = mav_conn.recv_match(
                type="GLOBAL_POSITION_INT",
                blocking=False
            )

            if msg is None:
                break

            latest = msg

        # Use cached GPS data if no new packet arrived this iteration.
        if latest is None:
            latest = mav_conn.messages.get("GLOBAL_POSITION_INT")

        if latest is None:
            return None

        # Reject cached data that is more than 2 seconds old.
        timestamp = getattr(latest, "_timestamp", None)

        if timestamp is not None and time.time() - timestamp > 2.0:
            return None

        return {
            "lat": latest.lat / 1e7,
            "lon": latest.lon / 1e7,
            "alt": latest.alt / 1000.0,
            "relative_alt": latest.relative_alt / 1000.0,
            "vx": latest.vx / 100.0,
            "vy": latest.vy / 100.0,
            "vz": latest.vz / 100.0,
        }

    
def parse_args():
    parser = argparse.ArgumentParser(
        description="TarLand moving-target SITL experiment with CSV/event logging and plots."
    )
    parser.add_argument(
        "--scenario",
        choices=("nominal", "follow-loss-recovery", "full-landing", "terminal-loss"),
        default="nominal",
    )
    parser.add_argument("--duration", type=float, default=180.0,
                        help="Nominal scenario duration in seconds.")
    parser.add_argument("--timeout", type=float, default=300.0,
                        help="Maximum duration for full-landing scenario.")
    parser.add_argument("--warmup", type=float, default=5.0)
    parser.add_argument("--loss-duration", type=float, default=5.0)
    parser.add_argument("--recovery-duration", type=float, default=15.0)
    parser.add_argument("--terminal-grace", type=float, default=5.0)
    parser.add_argument("--state-wait-timeout", type=float, default=90.0)
    parser.add_argument("--heartbeat-timeout", type=float, default=30.0)
    parser.add_argument("--gps-timeout", type=float, default=30.0)
    parser.add_argument("--takeoff-timeout", type=float, default=90.0)
    parser.add_argument("--takeoff-tolerance", type=float, default=1.0)
    parser.add_argument("--arm-timeout", type=float, default=30.0)
    parser.add_argument("--mode-timeout", type=float, default=15.0)
    parser.add_argument("--log-root", default=None,
                        help="Optional parent directory for SITL run folders.")
    parser.add_argument("--no-land-on-exit", dest="land_on_exit", action="store_false")
    parser.set_defaults(land_on_exit=True)
    return parser.parse_args()


def main():
    args = parse_args()
    runner = TarlandSITL(args)
    try:
        runner.event("SCRIPT_START", details=f"Scenario={args.scenario}")
        runner.run()
        runner.event("SCRIPT_FINISHED", details="Experiment finished normally")
    except KeyboardInterrupt:
        print("\nInterrupted by user.")
        runner.event("USER_INTERRUPT", details="KeyboardInterrupt")
    except Exception as exc:
        runner.event("PYTHON_EXCEPTION", details=repr(exc))
        traceback.print_exc()
        raise
    finally:
        runner.close()
        print(f"\nExperiment files: {runner.run_dir}")


if __name__ == "__main__":
    main()
