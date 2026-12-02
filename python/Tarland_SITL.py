#!/usr/bin/env python3
"""
Tarland_SITL.py

TARLAND SITL target publisher and diagnostic logger.

Vehicle connection:
    udp:127.0.0.1:14550

TARLAND diagnostic listener:
    udpin:127.0.0.1:14551

FOLLOW_TARGET serial1 UDP link:
    udpin:127.0.0.1:14560

Target MAVLink source system ID: 42

Scenarios:
    nominal
    follow-loss-recovery
    full-landing
    terminal-loss
"""

import argparse
import csv
import math
import os
import sys
import time
from datetime import datetime

from pymavlink import mavutil
from drone_mavlink import DroneMavlink


# ---------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------

VEHICLE_CONNECTION = "udp:127.0.0.1:14550"
DIAGNOSTIC_CONNECTION = "udpin:127.0.0.1:14551"
TARGET_CONNECTION = "udpin:127.0.0.1:14560"

TARGET_SYSID = 42
TARGET_COMPID = mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER

TARGET_RATE_HZ = 5.0
TARGET_PERIOD = 1.0 / TARGET_RATE_HZ

TAKEOFF_ALT_M = 10.0

# Target position relative to the vehicle's takeoff GPS position.
TARGET_NORTH_M = 20.0
TARGET_EAST_M = 0.0

# Target velocity in NED coordinates (m/s).
TARGET_VEL_N = 0.6
TARGET_VEL_E = 0.2
TARGET_VEL_D = 0.0

# Target estimate capabilities: position + velocity.
TARGET_CAPABILITIES = 0x03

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

DIAGNOSTIC_NAMES = [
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
]


# ---------------------------------------------------------------------
# Utility functions
# ---------------------------------------------------------------------

def gps_values(gps):
    """
    Extract latitude, longitude and altitude from common GPS return types.

    Supports:
      - dict: {'lat': ..., 'lon': ..., 'alt': ...}
      - tuple/list: (lat, lon, alt)
      - object with lat/lon/alt attributes

    Latitude and longitude are returned in degrees.
    Altitude is returned in metres.
    """

    if isinstance(gps, dict):
        lat = gps.get("lat", gps.get("latitude"))
        lon = gps.get("lon", gps.get("lng", gps.get("longitude")))
        alt = gps.get("alt", gps.get("altitude"))

    elif isinstance(gps, (tuple, list)) and len(gps) >= 3:
        lat, lon, alt = gps[0], gps[1], gps[2]

    else:
        lat = getattr(gps, "lat", getattr(gps, "latitude", None))
        lon = getattr(gps, "lon", getattr(gps, "longitude", None))
        alt = getattr(gps, "alt", getattr(gps, "altitude", None))

    if lat is None or lon is None or alt is None:
        raise ValueError(
            "Could not extract lat/lon/alt from get_gps_position(). "
            f"Received: {gps!r}"
        )

    lat = float(lat)
    lon = float(lon)
    alt = float(alt)

    # Some wrappers return MAVLink-scaled GPS coordinates.
    if abs(lat) > 180.0:
        lat /= 1e7
    if abs(lon) > 180.0:
        lon /= 1e7

    # Reject clearly invalid GPS coordinates.
    if not (-90.0 <= lat <= 90.0):
        raise ValueError(f"Invalid latitude: {lat}")
    if not (-180.0 <= lon <= 180.0):
        raise ValueError(f"Invalid longitude: {lon}")

    return lat, lon, alt


def offset_lat_lon(lat_deg, lon_deg, north_m, east_m):
    """Apply a small local N/E offset to a latitude/longitude position."""

    earth_radius = 6378137.0

    lat_rad = math.radians(lat_deg)

    new_lat = lat_deg + math.degrees(north_m / earth_radius)

    cos_lat = max(abs(math.cos(lat_rad)), 1e-8)
    new_lon = lon_deg + math.degrees(
        east_m / (earth_radius * cos_lat)
    )

    return new_lat, new_lon


def decode_name(value):
    """Decode MAVLink char-array names."""

    if isinstance(value, bytes):
        return value.decode("utf-8", errors="ignore").rstrip("\x00")

    return str(value).rstrip("\x00")


# ---------------------------------------------------------------------
# Main TARLAND SITL class
# ---------------------------------------------------------------------

class TarlandSITL:

    def __init__(self, args):
        self.args = args

        self.vehicle = None
        self.diagnostics = None
        self.target = None

        self.home_lat = None
        self.home_lon = None
        self.home_alt = None

        self.target_lat = None
        self.target_lon = None
        self.target_alt = None

        self.target_packets_sent = 0
        self.target_enabled = True

        self.current_state = None
        self.last_state = None

        self.diagnostics_data = {
            name: float("nan") for name in DIAGNOSTIC_NAMES
        }

        self.start_time = None
        self.last_target_send = 0.0
        self.last_record = 0.0

        self.rows = []
        self.events = []

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

        self.log_dir = os.path.join(
            os.path.expanduser("~"),
            "Ardupilot",
            "TARLAND_logs",
            "Moving_target",
            timestamp,
        )

        os.makedirs(self.log_dir, exist_ok=True)

        self.csv_path = os.path.join(
            self.log_dir, "tarland_sitl_log.csv"
        )

        self.events_path = os.path.join(
            self.log_dir, "tarland_events.txt"
        )

        self.plot_path = os.path.join(
            self.log_dir, "tarland_trajectory.png"
        )

        print(f"[LOG] Output directory: {self.log_dir}")

    # -----------------------------------------------------------------
    # Connections
    # -----------------------------------------------------------------

    def connect(self):
        print("\n[CONNECT] Connecting to vehicle...")

        self.vehicle = DroneMavlink(
            connection_string=VEHICLE_CONNECTION
        )

        print("[CONNECT] Vehicle wrapper created.")

        print("[CONNECT] Opening TARLAND diagnostic listener...")

        self.diagnostics = mavutil.mavlink_connection(
            DIAGNOSTIC_CONNECTION,
            source_system=255,
            source_component=190,
        )

        print("[CONNECT] Opening target UDP listener...")

        self.target = mavutil.mavlink_connection(
            TARGET_CONNECTION,
            source_system=TARGET_SYSID,
            source_component=TARGET_COMPID,
        )

        # Important:
        # Receive a packet from SITL serial1 before attempting to send
        # FOLLOW_TARGET back through this udpin connection.
        print(
            "[TARGET] Waiting for SITL serial1 heartbeat "
            "on UDP port 14560..."
        )

        heartbeat = self.target.wait_heartbeat(timeout=15)

        if heartbeat is None:
            raise RuntimeError(
                "No heartbeat received on UDP port 14560.\n"
                "Check that SITL was started with:\n"
                '  -A "--serial1=udpclient:127.0.0.1:14560"\n'
                "Also verify SERIAL1_PROTOCOL=2."
            )

        print(
            "[TARGET] Serial1 UDP link established. "
            f"Heartbeat sysid={self.target.target_system}, "
            f"compid={self.target.target_component}"
        )

        print("[CONNECT] Waiting for vehicle GPS...")

        self.wait_for_gps(timeout=60)

        print(
            f"[GPS] Home: lat={self.home_lat:.7f}, "
            f"lon={self.home_lon:.7f}, "
            f"alt={self.home_alt:.2f} m"
        )

        self.target_lat, self.target_lon = offset_lat_lon(
            self.home_lat,
            self.home_lon,
            TARGET_NORTH_M,
            TARGET_EAST_M,
        )

        self.target_alt = self.home_alt

        print(
            f"[TARGET] Initial target: "
            f"lat={self.target_lat:.7f}, "
            f"lon={self.target_lon:.7f}, "
            f"alt={self.target_alt:.2f} m"
        )

        self.event("Connections established")
        self.event(
            f"Target UDP heartbeat received from "
            f"sysid={self.target.target_system}"
        )

    # -----------------------------------------------------------------
    # GPS and vehicle control
    # -----------------------------------------------------------------

    def wait_for_gps(self, timeout=60):
        start = time.time()

        while time.time() - start < timeout:
            gps = self.vehicle.get_gps_position()

            if gps:
                try:
                    lat, lon, alt = gps_values(gps)

                    if lat != 0.0 and lon != 0.0:
                        self.home_lat = lat
                        self.home_lon = lon
                        self.home_alt = alt
                        return

                except (TypeError, ValueError):
                    pass

            time.sleep(0.5)

        raise TimeoutError("GPS position was not available.")

    def set_mode(self, mode):
        print(f"[VEHICLE] Requesting mode {mode}...")
        self.vehicle.set_mode(mode)
        time.sleep(1.0)

        current = self.vehicle.get_mode()
        print(f"[VEHICLE] Current mode: {current}")

    def arm(self):
        print("[VEHICLE] Running yaw alignment fix...")
        self.vehicle.drone_yaw_alignment_fix()

        print("[VEHICLE] Arming...")
        result = self.vehicle.arm_vehicle()

        time.sleep(2.0)

        if not self.vehicle.is_armed():
            raise RuntimeError(
                f"Vehicle did not arm. arm_vehicle() returned {result!r}"
            )

        print("[VEHICLE] Armed.")
        self.event("Vehicle armed")

    def takeoff(self):
        self.set_mode("GUIDED")
        self.arm()

        print(
            f"[VEHICLE] Taking off to {TAKEOFF_ALT_M:.1f} m..."
        )

        self.vehicle.takeoff(TAKEOFF_ALT_M)

        self.event(f"Takeoff commanded to {TAKEOFF_ALT_M:.1f} m")

        # Allow the vehicle to climb before switching to TARLAND.
        time.sleep(5.0)

        print("[VEHICLE] Switching to TARLAND...")
        self.set_mode("TARLAND")

        self.start_time = time.monotonic()

    # -----------------------------------------------------------------
    # Target publisher
    # -----------------------------------------------------------------

    def send_follow_target(self):
        if not self.target_enabled:
            return

        now = time.monotonic()

        if now - self.last_target_send < TARGET_PERIOD:
            return

        self.last_target_send = now

        timestamp_us = time.monotonic_ns() // 1000

        velocity = [
            float(TARGET_VEL_N),
            float(TARGET_VEL_E),
            float(TARGET_VEL_D),
        ]

        acceleration = [0.0, 0.0, 0.0]
        attitude_q = [1.0, 0.0, 0.0, 0.0]
        rates = [0.0, 0.0, 0.0]
        position_cov = [0.0, 0.0, 0.0]

        self.target.mav.follow_target_send(
            timestamp_us,
            TARGET_CAPABILITIES,
            int(self.target_lat * 1e7),
            int(self.target_lon * 1e7),
            float(self.target_alt),
            velocity,
            acceleration,
            attitude_q,
            rates,
            position_cov,
            0,
        )

        self.target_packets_sent += 1

        if self.target_packets_sent <= 5:
            print(
                f"[TARGET TX] packet={self.target_packets_sent} "
                f"source_sysid={TARGET_SYSID} "
                f"lat={self.target_lat:.7f} "
                f"lon={self.target_lon:.7f} "
                f"alt={self.target_alt:.2f} "
                f"vel_NED={velocity}"
            )

        elif self.target_packets_sent % 25 == 0:
            print(
                f"[TARGET TX] {self.target_packets_sent} "
                f"FOLLOW_TARGET packets sent"
            )

    # -----------------------------------------------------------------
    # Diagnostic receiver
    # -----------------------------------------------------------------

    def process_diagnostics(self):
        if self.diagnostics is None:
            return

        while True:
            msg = self.diagnostics.recv_match(blocking=False)

            if msg is None:
                break

            msg_type = msg.get_type()

            if msg_type == "NAMED_VALUE_FLOAT":
                name = decode_name(msg.name)

                if name in self.diagnostics_data:
                    self.diagnostics_data[name] = float(msg.value)

                    if name == "TL_STATE":
                        new_state = int(round(float(msg.value)))

                        if new_state != self.current_state:
                            self.last_state = self.current_state
                            self.current_state = new_state

                            state_name = STATE_NAMES.get(
                                new_state, f"UNKNOWN_{new_state}"
                            )

                            print(
                                f"[TARLAND STATE] "
                                f"{new_state}: {state_name}"
                            )

                            self.event(
                                f"State changed to {state_name} "
                                f"({new_state})"
                            )

    # -----------------------------------------------------------------
    # Vehicle snapshot and logging
    # -----------------------------------------------------------------

    def vehicle_snapshot(self):
        try:
            gps = self.vehicle.get_gps_position()
            lat, lon, alt = gps_values(gps)
        except Exception:
            lat = float("nan")
            lon = float("nan")
            alt = float("nan")

        try:
            mode = str(self.vehicle.get_mode())
        except Exception:
            mode = "UNKNOWN"

        try:
            armed = bool(self.vehicle.is_armed())
        except Exception:
            armed = False

        return lat, lon, alt, mode, armed

    def record(self):
        now = time.monotonic()

        if now - self.last_record < 0.2:
            return

        self.last_record = now

        elapsed = (
            now - self.start_time if self.start_time is not None else 0.0
        )

        lat, lon, alt, mode, armed = self.vehicle_snapshot()

        row = {
            "time_s": elapsed,
            "vehicle_lat": lat,
            "vehicle_lon": lon,
            "vehicle_alt_m": alt,
            "mode": mode,
            "armed": armed,
            "target_lat": self.target_lat,
            "target_lon": self.target_lon,
            "target_alt_m": self.target_alt,
            "target_packets_sent": self.target_packets_sent,
            "target_enabled": self.target_enabled,
        }

        for name, value in self.diagnostics_data.items():
            row[name] = value

        self.rows.append(row)

    def event(self, message):
        timestamp = datetime.now().strftime("%H:%M:%S")
        line = f"[{timestamp}] {message}"

        self.events.append(line)
        print(f"[EVENT] {message}")

    # -----------------------------------------------------------------
    # Main update loop
    # -----------------------------------------------------------------

    def step(self):
        self.send_follow_target()
        self.process_diagnostics()
        self.record()

    def wait_for_state(self, state_name, timeout):
        target_state = None

        for state_id, name in STATE_NAMES.items():
            if name == state_name:
                target_state = state_id
                break

        if target_state is None:
            raise ValueError(f"Unknown TARLAND state: {state_name}")

        print(
            f"[WAIT] Waiting for TARLAND state {state_name} "
            f"(timeout={timeout}s)..."
        )

        start = time.monotonic()

        while time.monotonic() - start < timeout:
            self.step()

            if self.current_state == target_state:
                print(f"[WAIT] Reached {state_name}.")
                return True

            time.sleep(0.02)

        print(f"[WAIT] Timeout waiting for {state_name}.")
        return False

    # -----------------------------------------------------------------
    # Scenario implementations
    # -----------------------------------------------------------------

    def run_nominal(self):
        print("\n[SCENARIO] NOMINAL")
        self.event("Nominal scenario started")

        start = time.monotonic()

        while time.monotonic() - start < self.args.timeout:
            self.step()
            time.sleep(0.02)

        self.event("Nominal scenario completed")

    def run_follow_loss_recovery(self):
        print("\n[SCENARIO] FOLLOW LOSS AND RECOVERY")
        self.event("Follow-loss-recovery scenario started")

        reached = self.wait_for_state(
            "FOLLOW",
            timeout=self.args.timeout * 0.5,
        )

        if not reached:
            print(
                "[WARNING] FOLLOW was not reached. "
                "Continuing to monitor target diagnostics."
            )

        print("[TEST] Stopping target updates...")
        self.target_enabled = False
        self.event("Target updates stopped")

        loss_start = time.monotonic()

        while time.monotonic() - loss_start < self.args.loss_duration:
            self.process_diagnostics()
            self.record()
            time.sleep(0.02)

        print("[TEST] Resuming target updates...")
        self.target_enabled = True
        self.event("Target updates resumed")

        end_time = time.monotonic() + self.args.recovery_duration

        while time.monotonic() < end_time:
            self.step()
            time.sleep(0.02)

        self.event("Follow-loss-recovery scenario completed")

    def run_full_landing(self):
        print("\n[SCENARIO] FULL LANDING")
        self.event("Full-landing scenario started")

        terminal_states = {"TOUCHDOWN", "LAND"}

        start = time.monotonic()

        while time.monotonic() - start < self.args.timeout:
            self.step()

            if self.current_state is not None:
                state_name = STATE_NAMES.get(
                    self.current_state, "UNKNOWN"
                )

                if state_name in terminal_states:
                    print(
                        f"[SCENARIO] Reached terminal state: "
                        f"{state_name}"
                    )
                    break

            time.sleep(0.02)

        self.event("Full-landing scenario completed")

    def run_terminal_loss(self):
        print("\n[SCENARIO] TERMINAL TARGET LOSS")
        self.event("Terminal-loss scenario started")

        reached = self.wait_for_state(
            "TERMINAL",
            timeout=self.args.timeout * 0.75,
        )

        if not reached:
            print(
                "[WARNING] TERMINAL was not reached. "
                "Target will remain active until timeout."
            )
        else:
            print("[TEST] TERMINAL reached; stopping target updates.")
            self.target_enabled = False
            self.event("Target updates stopped in TERMINAL")

            loss_start = time.monotonic()

            while (
                time.monotonic() - loss_start
                < self.args.terminal_grace_s
            ):
                self.process_diagnostics()
                self.record()
                time.sleep(0.02)

        self.event("Terminal-loss scenario completed")

    # -----------------------------------------------------------------
    # Output
    # -----------------------------------------------------------------

    def save_csv(self):
        if not self.rows:
            print("[LOG] No data rows to save.")
            return

        fieldnames = list(self.rows[0].keys())

        with open(self.csv_path, "w", newline="") as file:
            writer = csv.DictWriter(
                file,
                fieldnames=fieldnames,
            )

            writer.writeheader()
            writer.writerows(self.rows)

        print(f"[LOG] CSV saved: {self.csv_path}")

    def save_events(self):
        with open(self.events_path, "w") as file:
            file.write("\n".join(self.events))
            file.write("\n")

        print(f"[LOG] Events saved: {self.events_path}")

    def save_plot(self):
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            print(
                "[PLOT] matplotlib is not installed. "
                "Skipping plot generation."
            )
            return

        if not self.rows:
            return

        times = [r["time_s"] for r in self.rows]
        states = [r["TL_STATE"] for r in self.rows]
        ages = [r["TL_AGE"] for r in self.rows]

        fig, axes = plt.subplots(2, 1, figsize=(12, 8))

        axes[0].plot(times, states)
        axes[0].set_xlabel("Time (s)")
        axes[0].set_ylabel("TARLAND state ID")
        axes[0].set_title("TARLAND State Timeline")
        axes[0].grid(True)

        axes[1].plot(times, ages)
        axes[1].set_xlabel("Time (s)")
        axes[1].set_ylabel("Target age (ms)")
        axes[1].set_title("Target Message Age")
        axes[1].grid(True)

        fig.tight_layout()
        fig.savefig(self.plot_path, dpi=150)
        plt.close(fig)

        print(f"[LOG] Plot saved: {self.plot_path}")

    # -----------------------------------------------------------------
    # Shutdown
    # -----------------------------------------------------------------

    def shutdown(self):
        print("\n[SHUTDOWN] Saving logs...")

        try:
            self.save_csv()
            self.save_events()
            self.save_plot()
        except Exception as exc:
            print(f"[SHUTDOWN] Logging error: {exc}")

        if self.args.land_on_exit and self.vehicle is not None:
            try:
                if self.vehicle.is_armed():
                    print("[SHUTDOWN] Requesting LAND mode...")
                    self.vehicle.set_mode("LAND")
            except Exception as exc:
                print(f"[SHUTDOWN] Could not request LAND: {exc}")

        if self.vehicle is not None:
            try:
                self.vehicle.close()
            except Exception:
                pass

        for connection in (self.diagnostics, self.target):
            if connection is not None:
                try:
                    connection.close()
                except Exception:
                    pass

        print(f"[SHUTDOWN] Logs are in: {self.log_dir}")


# ---------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------

def parse_arguments():
    parser = argparse.ArgumentParser(
        description="TARLAND SITL target publisher and test logger"
    )

    parser.add_argument(
        "--scenario",
        choices=[
            "nominal",
            "follow-loss-recovery",
            "full-landing",
            "terminal-loss",
        ],
        default="nominal",
    )

    parser.add_argument(
        "--timeout",
        type=float,
        default=180.0,
        help="Maximum scenario duration in seconds",
    )

    parser.add_argument(
        "--loss-duration",
        type=float,
        default=5.0,
        help="Target-loss duration for follow-loss-recovery",
    )

    parser.add_argument(
        "--recovery-duration",
        type=float,
        default=20.0,
        help="Monitoring duration after target recovery",
    )

    parser.add_argument(
        "--terminal-grace-s",
        type=float,
        default=5.0,
        help="Target-loss duration after entering TERMINAL",
    )

    parser.add_argument(
        "--no-land-on-exit",
        action="store_false",
        dest="land_on_exit",
        help="Do not request LAND mode when the script exits",
    )

    parser.set_defaults(land_on_exit=True)

    return parser.parse_args()


# ---------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------

def main():
    args = parse_arguments()

    print("=" * 65)
    print("TARLAND SITL TEST")
    print("=" * 65)
    print(f"Scenario: {args.scenario}")
    print(f"Vehicle: {VEHICLE_CONNECTION}")
    print(f"Diagnostics: {DIAGNOSTIC_CONNECTION}")
    print(f"Target link: {TARGET_CONNECTION}")
    print(f"Target source system ID: {TARGET_SYSID}")
    print(f"Target rate: {TARGET_RATE_HZ} Hz")
    print("=" * 65)

    test = TarlandSITL(args)

    try:
        test.connect()

        # Start the vehicle in GUIDED, arm, take off, and switch
        # to TARLAND only after the vehicle is airborne.
        test.takeoff()

        # Allow the TARLAND mode to initialize while the target
        # publisher is already running.
        print("[TEST] Publishing target updates...")
        warmup_end = time.monotonic() + 5.0

        while time.monotonic() < warmup_end:
            test.step()
            time.sleep(0.02)

        if args.scenario == "nominal":
            test.run_nominal()

        elif args.scenario == "follow-loss-recovery":
            test.run_follow_loss_recovery()

        elif args.scenario == "full-landing":
            test.run_full_landing()

        elif args.scenario == "terminal-loss":
            test.run_terminal_loss()

    except KeyboardInterrupt:
        print("\n[INTERRUPT] Test interrupted by user.")

    except Exception as exc:
        print(f"\n[ERROR] {type(exc).__name__}: {exc}")
        raise

    finally:
        test.shutdown()


if __name__ == "__main__":
    main()