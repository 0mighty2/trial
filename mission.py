#!/usr/bin/env python3
"""Upload a 4-waypoint mission to ArduCopter, fly it, and record telemetry.

Usage:  python mission.py [--connect udpin:0.0.0.0:14560]
Writes: telemetry.csv (one row per position update), telemetry.tlog (raw MAVLink),
        mission_log.txt (events)
"""
import argparse
import csv
import math
import struct
import time

from pymavlink import mavutil

mavlink = mavutil.mavlink

TAKEOFF_ALT = 10  # metres above home
# (metres north of home, metres east of home, altitude above home)
WAYPOINTS = [(60, 0, 20), (60, 60, 35), (0, 60, 15), (-30, 20, 30)]

FIELDS = ["time_s", "mode", "armed", "wp_seq", "lat", "lon", "alt_rel_m",
          "vn_ms", "ve_ms", "climb_ms", "heading_deg", "roll_deg", "pitch_deg",
          "yaw_deg", "groundspeed_ms", "battery_v", "battery_a", "gps_fix",
          "satellites"]


class Vehicle:
    """A MAVLink link where every received message is also recorded."""

    def __init__(self, url):
        self.master = mavutil.mavlink_connection(url)
        self.tlog = open("telemetry.tlog", "wb")
        self.csv_file = open("telemetry.csv", "w", newline="")
        self.csv = csv.DictWriter(self.csv_file, fieldnames=FIELDS)
        self.csv.writeheader()
        self.events = open("mission_log.txt", "w")
        self.state = dict.fromkeys(FIELDS, "")
        self.reached = []
        self.max_alt = 0.0
        if self.master.wait_heartbeat(timeout=30) is None:
            raise RuntimeError("No heartbeat from vehicle")

    def log(self, text):
        line = f"[{self.state['time_s'] or 0:>7}s] {text}"
        print(line, flush=True)
        self.events.write(line + "\n")

    def recv(self, timeout=1.0):
        msg = self.master.recv_match(blocking=True, timeout=timeout)
        if msg is None or msg.get_type() == "BAD_DATA":
            return None
        # tlog format: 8-byte microsecond timestamp + raw packet
        self.tlog.write(struct.pack(">Q", int(time.time() * 1e6)) + msg.get_msgbuf())
        self._record(msg)
        return msg

    def _record(self, m):
        s, t = self.state, m.get_type()
        if t == "HEARTBEAT" and m.get_srcComponent() == 1:
            s["mode"] = mavutil.mode_string_v10(m)
            s["armed"] = int(bool(m.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED))
        elif t == "ATTITUDE":
            s["roll_deg"] = round(math.degrees(m.roll), 2)
            s["pitch_deg"] = round(math.degrees(m.pitch), 2)
            s["yaw_deg"] = round(math.degrees(m.yaw), 2)
        elif t == "VFR_HUD":
            s["groundspeed_ms"] = round(m.groundspeed, 2)
        elif t == "SYS_STATUS":
            s["battery_v"] = m.voltage_battery / 1000
            s["battery_a"] = m.current_battery / 100
        elif t == "GPS_RAW_INT":
            s["gps_fix"], s["satellites"] = m.fix_type, m.satellites_visible
        elif t == "MISSION_CURRENT":
            s["wp_seq"] = m.seq
        elif t == "MISSION_ITEM_REACHED":
            self.reached.append(m.seq)
            self.log(f"Reached mission item {m.seq} at {s['alt_rel_m']} m")
        elif t == "STATUSTEXT":
            self.log(f"AP: {m.text}")
        elif t == "GLOBAL_POSITION_INT":
            s.update(time_s=round(m.time_boot_ms / 1000, 2),
                     lat=m.lat / 1e7, lon=m.lon / 1e7,
                     alt_rel_m=round(m.relative_alt / 1000, 2),
                     vn_ms=m.vx / 100, ve_ms=m.vy / 100, climb_ms=-m.vz / 100,
                     heading_deg=m.hdg / 100)
            self.max_alt = max(self.max_alt, s["alt_rel_m"])
            self.csv.writerow(s)

    def wait_for(self, types, condition=lambda m: True, timeout=30):
        end = time.time() + timeout
        while time.time() < end:
            m = self.recv()
            if m and m.get_type() in types and condition(m):
                return m
        raise TimeoutError(f"Timed out waiting for {types}")

    def command(self, cmd, *params, timeout=10):
        params = list(params) + [0] * (7 - len(params))
        self.master.mav.command_long_send(
            self.master.target_system, self.master.target_component, cmd, 0, *params)
        ack = self.wait_for(["COMMAND_ACK"], lambda m: m.command == cmd, timeout)
        return ack.result == mavlink.MAV_RESULT_ACCEPTED

    def set_mode(self, name):
        mode_id = self.master.mode_mapping()[name]
        if not self.command(mavlink.MAV_CMD_DO_SET_MODE,
                            mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id):
            raise RuntimeError(f"Mode change to {name} rejected")
        self.wait_for(["HEARTBEAT"], lambda m: self.state["mode"] == name)
        self.log(f"Mode: {name}")

    def close(self):
        for f in (self.tlog, self.csv_file, self.events):
            f.close()


def offset(lat, lon, north, east):
    """Shift a lat/lon by metres (fine for short distances)."""
    radius = 6378137.0
    return (lat + math.degrees(north / radius),
            lon + math.degrees(east / (radius * math.cos(math.radians(lat)))))


def build_mission(home_lat, home_lon):
    """List of (command, lat, lon, alt). Item 0 is reserved for home."""
    items = [(mavlink.MAV_CMD_NAV_WAYPOINT, home_lat, home_lon, 0),
             (mavlink.MAV_CMD_NAV_TAKEOFF, home_lat, home_lon, TAKEOFF_ALT)]
    for north, east, alt in WAYPOINTS:
        lat, lon = offset(home_lat, home_lon, north, east)
        items.append((mavlink.MAV_CMD_NAV_WAYPOINT, lat, lon, alt))
    items.append((mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0))
    return items


def upload_mission(v, items):
    m = v.master
    target = (m.target_system, m.target_component)
    m.mav.mission_count_send(*target, len(items))
    while True:
        msg = v.wait_for(["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"],
                         timeout=10)
        if msg.get_type() == "MISSION_ACK":
            if msg.type != mavlink.MAV_MISSION_ACCEPTED:
                raise RuntimeError(f"Mission rejected, code {msg.type}")
            break
        cmd, lat, lon, alt = items[msg.seq]
        m.mav.mission_item_int_send(
            *target, msg.seq, mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, cmd,
            0, 1, 0, 0, 0, 0, round(lat * 1e7), round(lon * 1e7), alt)
    v.log(f"Uploaded {len(items)} mission items")


def verify_mission(v, items):
    """Read the mission back and compare it with what was sent."""
    m = v.master
    target = (m.target_system, m.target_component)
    m.mav.mission_request_list_send(*target)
    count = v.wait_for(["MISSION_COUNT"]).count
    if count != len(items):
        raise RuntimeError(f"Vehicle has {count} items, expected {len(items)}")
    for seq in range(1, count):  # item 0 is overwritten with the real home
        m.mav.mission_request_int_send(*target, seq)
        got = v.wait_for(["MISSION_ITEM_INT"], lambda x: x.seq == seq)
        cmd, lat, lon, alt = items[seq]
        if got.command != cmd or abs(got.z - alt) > 0.1:
            raise RuntimeError(f"Item {seq} mismatch")
        if cmd == mavlink.MAV_CMD_NAV_WAYPOINT and (
                abs(got.x - lat * 1e7) > 2 or abs(got.y - lon * 1e7) > 2):
            raise RuntimeError(f"Item {seq} position mismatch")
        v.log(f"Verified item {seq}: command {got.command}, alt {got.z:.0f} m")
    m.mav.mission_ack_send(*target, mavlink.MAV_MISSION_ACCEPTED)


def arm(v, attempts=60):
    """Pre-arm checks can fail while the EKF settles, so retry."""
    for _ in range(attempts):
        if v.command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1):
            v.wait_for(["HEARTBEAT"], lambda m: v.state["armed"] == 1)
            v.log("Armed")
            return
        end = time.time() + 2
        while time.time() < end:
            v.recv()
    raise RuntimeError("Could not arm; see the AP: messages above")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--connect", default="udpin:0.0.0.0:14560")
    args = parser.parse_args()

    v = Vehicle(args.connect)
    try:
        v.master.mav.request_data_stream_send(
            v.master.target_system, v.master.target_component,
            mavlink.MAV_DATA_STREAM_ALL, 5, 1)

        v.log("Waiting for GPS fix and position estimate...")
        need = (mavlink.EKF_POS_HORIZ_ABS | mavlink.EKF_PRED_POS_HORIZ_ABS)
        v.wait_for(["EKF_STATUS_REPORT"], lambda m: m.flags & need == need, 120)
        pos = v.wait_for(["GLOBAL_POSITION_INT"], lambda m: m.lat != 0)

        items = build_mission(pos.lat / 1e7, pos.lon / 1e7)
        upload_mission(v, items)
        verify_mission(v, items)

        v.set_mode("GUIDED")
        arm(v)
        v.set_mode("AUTO")
        if not v.command(mavlink.MAV_CMD_MISSION_START):
            raise RuntimeError("Mission start rejected")
        v.log("Mission started")

        deadline = time.time() + 600
        while v.state["armed"] == 1:  # RTL lands and disarms
            v.recv()
            if time.time() > deadline:
                v.set_mode("RTL")
                raise TimeoutError("Mission took too long; RTL commanded")

        missing = [s for s in range(1, len(items) - 1) if s not in v.reached]
        v.log(f"Disarmed. Max altitude {v.max_alt:.1f} m")
        v.log("MISSION COMPLETE" if not missing else f"INCOMPLETE, missed {missing}")
    finally:
        v.close()


if __name__ == "__main__":
    main()
