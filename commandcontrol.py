
from pymavlink import mavutil
import time

master = mavutil.mavlink_connection(
    'udpin:0.0.0.0:14560'
)

state = {
    "heartbeat": False,
    "last_heartbeat": 0,
    "armed": None,
    "mode": None
}


def update_state(msg):

    if msg.get_type() == "HEARTBEAT":

        if msg.type != mavutil.mavlink.MAV_TYPE_GCS:

            state["heartbeat"] = True
            state["last_heartbeat"] = time.monotonic()

            state["armed"] = bool(
                msg.base_mode &
                mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            )

            state["mode"] = mavutil.mode_string_v10(msg)


def process_messages():

    while True:

        msg = master.recv_match(blocking=False)

        if msg is None:
            break

        update_state(msg)


def check_freshness():

    age = time.monotonic() - state["last_heartbeat"]

    if age > 3:
        print("ERROR: Heartbeat lost. Stopping operation.")
        return False

    return True


def check_connection():

    print("\nChecking SITL connection...")

    hb = master.wait_heartbeat(timeout=10)

    if hb is None:
        print("ERROR: No vehicle heartbeat.")
        return False

    update_state(hb)

    print("Connected to SITL!")
    print("System ID:", master.target_system)
    print("Component ID:", master.target_component)

    return True


def check_vehicle():

    process_messages()

    if not check_freshness():
        return False

    print("\nCurrent vehicle state:")
    print("Flight mode:", state["mode"])
    print("Armed:", state["armed"])

    return True


def wait_for_ack(command, timeout=5):

    start = time.monotonic()

    while time.monotonic() - start < timeout:

        msg = master.recv_match(
            blocking=True,
            timeout=0.2
        )

        if msg is None:
            continue

        if msg.get_type() == "HEARTBEAT":
            update_state(msg)

        elif msg.get_type() == "COMMAND_ACK":

            if msg.command == command:

                if msg.result == (
                    mavutil.mavlink.MAV_RESULT_IN_PROGRESS
                ):
                    continue

                return msg.result

    return None


def verify_armed(expected, timeout=5):

    start = time.monotonic()

    while time.monotonic() - start < timeout:

        process_messages()

        if not check_freshness():
            return False

        if state["armed"] == expected:
            return True

        time.sleep(0.1)

    return False


def report_state():

    process_messages()

    print("\n--- VEHICLE STATE ---")
    print("Flight mode:", state["mode"])
    print("Armed:", state["armed"])
    print("---------------------")


def arm_vehicle(arm):

    if not check_vehicle():
        return

    if state["armed"] == arm:
        print("Vehicle already in requested state.")
        return

    action = "ARM" if arm else "DISARM"

    print(f"\nSending {action} command...")

    command = (
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM
    )

    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        command,
        0,
        1 if arm else 0,
        0, 0, 0, 0, 0, 0
    )

    ack = wait_for_ack(command)

    if ack is None:
        print("ERROR: No ACK received. State is unknown.")
        return

    if ack != mavutil.mavlink.MAV_RESULT_ACCEPTED:
        print("Command rejected. ACK result:", ack)
        return

    print("Command ACK: ACCEPTED")

    if verify_armed(arm):
        print("Operation successful!")
    else:
        print("ERROR: Expected armed state not received.")

    report_state()


def change_mode(mode):

    if not check_vehicle():
        return

    modes = master.mode_mapping()

    if mode not in modes:
        print("ERROR: Unsupported flight mode.")
        return

    if state["mode"] == mode:
        print("Vehicle is already in this mode.")
        return

    print("\nRequesting mode:", mode)

    master.set_mode(modes[mode])

    start = time.monotonic()

    while time.monotonic() - start < 5:

        process_messages()

        if not check_freshness():
            return

        if state["mode"] == mode:
            print("Mode change successful!")
            report_state()
            return

        time.sleep(0.1)

    print("ERROR: Expected mode not received.")
    report_state()


# MAIN PROGRAM

if check_connection():

    report_state()

    while True:

        print("\n--- MAVLINK COMMAND MENU ---")
        print("1. Change mode to GUIDED")
        print("2. Arm vehicle")
        print("3. Disarm vehicle")
        print("4. Exit")

        choice = input("Enter choice: ")

        if choice == "1":
            change_mode("GUIDED")

        elif choice == "2":
            arm_vehicle(True)

        elif choice == "3":
            arm_vehicle(False)

        elif choice == "4":
            print("Exiting command program.")
            break

        else:
            print("Invalid choice.")
