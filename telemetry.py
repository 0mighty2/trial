
from pymavlink import mavutil
import csv
import time
import math
from datetime import datetime, timezone

# Connect to SITL through MAVProxy
master = mavutil.mavlink_connection(
    'udpin:0.0.0.0:14560'
)

print("Waiting for SITL heartbeat...")
master.wait_heartbeat()
print("Connected to ArduCopter SITL!")

# Store latest telemetry values
data = {
    "latitude": None,
    "longitude": None,
    "relative_altitude": None,
    "ground_speed": None,
    "heading": None,
    "roll": None,
    "pitch": None,
    "yaw": None,
    "battery_voltage": None,
    "armed": None,
    "flight_mode": None
}

filename = "telemetry.csv"

headers = [
    "timestamp",
    "latitude",
    "longitude",
    "relative_altitude_m",
    "ground_speed_m_s",
    "heading_deg",
    "roll_deg",
    "pitch_deg",
    "yaw_deg",
    "battery_voltage_V",
    "armed",
    "flight_mode"
]

print("\nStarting 60-second telemetry recording...")

start_time = time.monotonic()
next_log = start_time + 1
duration = 60

with open(filename, "w", newline="") as file:

    writer = csv.DictWriter(file, fieldnames=headers)
    writer.writeheader()

    while time.monotonic() - start_time < duration:

        msg = master.recv_match(
            blocking=True,
            timeout=0.2
        )

        if msg:
            msg_type = msg.get_type()

            # Position and altitude
            if msg_type == "GLOBAL_POSITION_INT":
                data["latitude"] = msg.lat / 1e7
                data["longitude"] = msg.lon / 1e7
                data["relative_altitude"] = (
                    msg.relative_alt / 1000
                )

                if msg.hdg != 65535:
                    data["heading"] = msg.hdg / 100

            # Ground speed and heading
            elif msg_type == "VFR_HUD":
                data["ground_speed"] = msg.groundspeed
                data["heading"] = msg.heading

            # Roll, pitch and yaw
            elif msg_type == "ATTITUDE":
                data["roll"] = math.degrees(msg.roll)
                data["pitch"] = math.degrees(msg.pitch)
                data["yaw"] = math.degrees(msg.yaw)

            # Battery voltage
            elif msg_type == "SYS_STATUS":
                if msg.voltage_battery != 65535:
                    data["battery_voltage"] = (
                        msg.voltage_battery / 1000
                    )

            # Armed state and flight mode
            elif msg_type == "HEARTBEAT":
                if msg.type != mavutil.mavlink.MAV_TYPE_GCS:

                    data["armed"] = (
                        "YES" if (
                            msg.base_mode &
                            mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                        ) else "NO"
                    )

                    data["flight_mode"] = (
                        mavutil.mode_string_v10(msg)
                    )

        # Record and display once every second
        now = time.monotonic()

        if now >= next_log:

            elapsed = int(now - start_time)

            row = {
                "timestamp": datetime.now(
                    timezone.utc
                ).isoformat(timespec="milliseconds"),

                "latitude": data["latitude"],
                "longitude": data["longitude"],
                "relative_altitude_m": data["relative_altitude"],
                "ground_speed_m_s": data["ground_speed"],
                "heading_deg": data["heading"],
                "roll_deg": data["roll"],
                "pitch_deg": data["pitch"],
                "yaw_deg": data["yaw"],
                "battery_voltage_V": data["battery_voltage"],
                "armed": data["armed"],
                "flight_mode": data["flight_mode"]
            }

            writer.writerow(row)
            file.flush()

            # Prepare live display
            altitude = data["relative_altitude"]
            groundspeed = data["ground_speed"]
            battery_voltage = data["battery_voltage"]
            mode = data["flight_mode"]

            altitude_text = (
                f"{altitude:.2f} m"
                if altitude is not None else "N/A"
            )

            speed_text = (
                f"{groundspeed:.2f} m/s"
                if groundspeed is not None else "N/A"
            )

            battery_text = (
                f"{battery_voltage:.2f} V"
                if battery_voltage is not None else "N/A"
            )

            print(
                f"Recorded: {elapsed}s | "
                f"Mode: {mode or 'N/A'} | "
                f"Altitude: {altitude_text} | "
                f"Ground Speed: {speed_text} | "
                f"Battery: {battery_text}"
            )

            next_log += 1

print("\n60-second recording completed!")
print("CSV saved as:", filename)

