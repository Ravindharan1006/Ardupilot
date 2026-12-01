import time
from collections import deque
from pymavlink import mavutil
import numpy as np
import math
import time
from pymavlink.dialects.v20 import common as mavlink2

from mavlink_interface import MAVLinkInterface


class DroneMavlink(MAVLinkInterface):

    def __init__(self, connection_string="udp:127.0.0.1:14550"):

        super().__init__(connection_string, vehicle_type="copter")
        self.mav_conn.target_system = 1
        # self.mav_conn.target_component = 1
        # # self.mav_conn.target_component = mavutil.mavlink.MAV_TYPE_QUADROTOR
        # self.mav_conn.target_component = mavlink2.MAV_TYPE_QUADROTOR
        
        # Latest TARLAND diagnostic data received from ArduPilot
        self._latest_tarland_diagnostics = {}

        # TARLAND status text ("TL: ...") reassembled from STATUSTEXT chunks
        self._statustext_partial = {}                # id -> partial message
        self._statustext_done = deque(maxlen=500)    # (rx_monotonic, severity, text)

        # Tap EVERY message that pymavlink parses on this link. Methods such as
        # request_message()/set_mode() call recv_match(type=...), which silently
        # discards all other messages; the hook sees them first.
        self.mav_conn.message_hooks.append(self._on_mavlink_message)

    def takeoff(self, target_altitude, wait_for_altitude=True):
        """
        Send takeoff command

        Args:
            target_altitude (float): Altitude to takeoff to in meters

        Returns:
            bool: True if takeoff command was sent successfully
        """
        self.mav_conn.mav.command_long_send(
            self.mav_conn.target_system,
            self.mav_conn.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,  # COMMAND
            0,  # Confirmation
            0,  # Minimum pitch (if applicable)
            0,
            0,  # Unused parameters
            0,  # Yaw angle (0 = no rotation)
            0,  # Latitude
            0,  # Latitude, Longitude (0 = current position)
            target_altitude,  # Altitude
        )

        if wait_for_altitude:
            self.altitude_reached_wait(target_altitude)
        return True

    def altitude_reached_wait(self, target_alt):
        """
        Pauses the program execution till the target altitude is reached
        """
        while True:
            msg = self.request_message(
                33,
                "GLOBAL_POSITION_INT",
                self.mav_conn.target_system,
                self.mav_conn.target_component,
            )

            if msg is not None:
                alt = round((msg.relative_alt) / 1000)

                if alt == target_alt:
                    print("Altitude = %dm" % alt)
                    break

            time.sleep(0.1)

    def get_attitude(self):
        """
        Get the attitude of the drone

        Returns:
            dict: Dictionary containing roll, pitch, yaw, roll rate, pitch rate, yaw rate in NED frame
        """

        msg = self.request_message(30, "ATTITUDE")

        if not msg:
            return None

        return msg

    def set_gimbal_pitch_yaw(self, pitch, yaw):
        """
        Set the gimbal pitch and yaw angles

        Args:
            pitch (float): Pitch angle in degrees
            yaw (float): Yaw angle in degrees
        """
        self.mav_conn.mav.command_long_send(
            self.mav_conn.target_system,
            self.mav_conn.target_component,
            mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,  # COMMAND
            0,  # Confirmation
            pitch,  # Pitch angle in degrees
            yaw,  # Yaw angle in degrees
            0,
            0,
            0,
            0,
            0,  # Unused parameters
        )

    def drone_yaw_alignment_fix(self):
        """
        Fixes yaw control issue during HITL simulation.
        Sends RC override command to center the yaw control stick
        """
        # Yaw control
        self.mav_conn.mav.rc_channels_override_send(
            self.mav_conn.target_system,
            self.mav_conn.target_component,
            65535,
            65535,
            65535,
            1500,
            65535,
            65535,
            65535,
            65535,
        )

    def is_armed(self, timeout=2):
        hb = self.mav_conn.recv_match(
            type="HEARTBEAT",
            blocking=True,
            timeout=timeout,
        )
        if hb is None:
            return None

        return bool(
            hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        )

    # ------------------------------------------------------------------
    # TARLAND diagnostics (received from ArduPilot)
    # ------------------------------------------------------------------

    @staticmethod
    def _text(value):
        if isinstance(value, bytes):
            value = value.decode("utf-8", errors="ignore")
        return str(value).rstrip("\x00")

    def _on_mavlink_message(self, _conn, msg):
        """Called by pymavlink for every received message."""
        msg_type = msg.get_type()

        # Only the vehicle's own messages
        if msg.get_srcSystem() != self.mav_conn.target_system:
            return

        if msg_type == "NAMED_VALUE_FLOAT":
            name = self._text(msg.name)
            if name.startswith("TL_"):
                self._latest_tarland_diagnostics[name] = float(msg.value)
                self._latest_tarland_diagnostics["rx_time_s"] = time.monotonic()

        elif msg_type == "STATUSTEXT":
            text = self._text(msg.text)
            msg_id = getattr(msg, "id", 0)
            seq = getattr(msg, "chunk_seq", 0)
            now = time.monotonic()

            if msg_id == 0:
                if text.startswith("TL"):
                    self._statustext_done.append((now, msg.severity, text))
                return

            entry = self._statustext_partial.setdefault(
                msg_id, {"severity": msg.severity, "chunks": {}, "t": now}
            )
            entry["chunks"][seq] = text
            entry["t"] = now

    def poll(self, max_messages=500):
        """Drain pending messages without blocking so the hook sees them."""
        count = 0
        while count < max_messages and self.mav_conn.recv_match(blocking=False) is not None:
            count += 1
        return count

    def get_new_statustext(self, settle_s=0.4):
        """
        Return TARLAND status lines received since the last call as
        [(rx_monotonic_s, severity, text), ...]. Chunked messages are joined once
        no further chunk has arrived for `settle_s`.
        """
        now = time.monotonic()

        for msg_id in list(self._statustext_partial):
            entry = self._statustext_partial[msg_id]
            if now - entry["t"] >= settle_s:
                text = "".join(entry["chunks"][k] for k in sorted(entry["chunks"]))
                if text.startswith("TL"):
                    self._statustext_done.append((entry["t"], entry["severity"], text))
                del self._statustext_partial[msg_id]

        out = list(self._statustext_done)
        self._statustext_done.clear()
        return out

    def get_latest_tarland_diagnostics(self) -> dict:
        return self._latest_tarland_diagnostics.copy()