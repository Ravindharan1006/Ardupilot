from pymavlink import mavutil
from mavlink_interface import MAVLinkInterface
from pymavlink.dialects.v20 import common as mavlink2

import numpy as np
import math

# from geopy.distance import geodesic


class RoverMavlink(MAVLinkInterface):

    def __init__(self, connection_string="udp:127.0.0.1:14560", target_system=2,
                 target_component=1):
        super().__init__(connection_string, vehicle_type="rover")
        if target_system is not None:
            self.mav_conn.target_system = int(target_system)
        if target_component is not None:
            self.mav_conn.target_component = int(target_component)
        # # self.mav_conn.target_component = mavutil.mavlink.MAV_TYPE_SURFACE_BOAT
        # self.mav_conn.target_component = mavlink2.MAV_TYPE_SURFACE_BOAT

    # ------------------------------------------------------------------
    # Target-vehicle helpers (SITL second vehicle / real rover)
    # ------------------------------------------------------------------

    def start(self, timeout=60.0):
        """GUIDED + armed. Raises RuntimeError if the rover will not arm."""
        self.request_gps_stream(10)
        self.set_mode("GUIDED")
        for _ in range(10):
            self.arm_vehicle()
            if self.wait_armed(True, 3.0):
                return True
        raise RuntimeError("rover did not arm")

    def drive(self, vn, ve):
        """Velocity command in the local NED frame (m/s); heading follows the direction of travel."""
        if math.hypot(vn, ve) > 0.05:
            self._heading = math.atan2(ve, vn)
        self.set_velocity(vn, ve, 0.0, getattr(self, "_heading", 0.0))

    def stop(self):
        self.drive(0.0, 0.0)
