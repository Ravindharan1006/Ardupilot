import math
import time
from pymavlink import mavutil

R_EARTH = 6378137.0

def offset_position(lat, lon, north, east):
    lat_r = math.radians(lat)
    new_lat = lat + math.degrees(north / R_EARTH)
    new_lon = lon + math.degrees(east / (R_EARTH * max(0.000001, math.cos(lat_r))))
    return new_lat, new_lon

# Receive vehicle telemetry from the existing MAVProxy output.
print("Connecting to SITL telemetry...")
vehicle_link = mavutil.mavlink_connection(
    "udpin:0.0.0.0:14550", source_system=250
)

# Send target messages through SITL SERIAL1.
print("Connecting to target input on TCP 5762...")
target_link = mavutil.mavlink_connection(
    "tcp:127.0.0.1:5762",
    source_system=42,
    source_component=191
)

try:
    target_link.wait_heartbeat(timeout=10)
except Exception:
    print("No SERIAL1 heartbeat received; continuing with target transmission.")

print("Waiting for vehicle GPS position...")
gps = None
while gps is None:
    msg = vehicle_link.recv_match(
        type="GLOBAL_POSITION_INT", blocking=True, timeout=3
    )
    if msg and msg.lat != 0 and msg.lon != 0:
        gps = msg

print("Vehicle GPS acquired.")
start = time.monotonic()
last_report = 0

print("Publishing FOLLOW_TARGET at 10 Hz. Ctrl+C to stop.")

try:
    while True:
        # Refresh vehicle reference position.
        while True:
            msg = vehicle_link.recv_match(
                type="GLOBAL_POSITION_INT", blocking=False
            )
            if msg is None:
                break
            if msg.lat != 0 and msg.lon != 0:
                gps = msg

        t = time.monotonic() - start

        vehicle_lat = gps.lat / 1e7
        vehicle_lon = gps.lon / 1e7
        vehicle_alt = gps.alt / 1000.0

        # Moving target: circular motion centred 8 m north.
        radius = 2.0
        period = 40.0
        omega = 2.0 * math.pi / period
        angle = omega * t

        north = 8.0 + radius * math.cos(angle)
        east = radius * math.sin(angle)

        vel_north = -radius * omega * math.sin(angle)
        vel_east = radius * omega * math.cos(angle)

        target_lat, target_lon = offset_position(
            vehicle_lat, vehicle_lon, north, east
        )

        # FOLLOW_TARGET capabilities:
        # bit 0 = position available
        # bit 1 = velocity available
        target_link.mav.follow_target_send(
            int(time.monotonic() * 1000),
            3,
            int(target_lat * 1e7),
            int(target_lon * 1e7),
            float(vehicle_alt),
            [vel_north, vel_east, 0.0],
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            0
        )

        if t - last_report >= 2.0:
            print(
                f"t={t:.1f}s | target N={north:.2f}m "
                f"E={east:.2f}m | velocity N={vel_north:.2f} "
                f"E={vel_east:.2f} m/s"
            )
            last_report = t

        time.sleep(0.1)

except KeyboardInterrupt:
    print("\nTarget publisher stopped.")

finally:
    target_link.close()
    vehicle_link.close()
