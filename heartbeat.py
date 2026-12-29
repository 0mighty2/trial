
from pymavlink import mavutil

master = mavutil.mavlink_connection(
    'udpin:0.0.0.0:14560'
)

print("Waiting for heartbeat...")
master.wait_heartbeat()

print("Connected to ArduCopter SITL!")

while True:

    msg = master.recv_match(
        type='HEARTBEAT',
        blocking=True
    )

    if msg:

        print("\n--- VEHICLE STATUS ---")

        print("Vehicle:", mavutil.mavlink.enums[
            'MAV_TYPE'][msg.type].name)

        print("Autopilot:", mavutil.mavlink.enums[
            'MAV_AUTOPILOT'][msg.autopilot].name)

        print("Flight mode:", master.flightmode)

        print("Armed:", master.motors_armed())

        print("System status:", mavutil.mavlink.enums[
            'MAV_STATE'][msg.system_status].name)
