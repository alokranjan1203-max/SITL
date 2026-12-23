"""Upload, start, and record an ArduCopter SITL waypoint mission."""

import argparse
import csv
import time
from datetime import datetime, timezone
from pathlib import Path

from pymavlink import mavutil

from .mission import load_config, upload_mission


def wait_for_sitl(master, timeout_s: float = 30.0) -> None:
    """Wait for ArduCopter to initialize mission storage before uploading."""
    deadline = time.monotonic() + timeout_s
    while (remaining := deadline - time.monotonic()) > 0:
        heartbeat = master.wait_heartbeat(timeout=remaining)
        if heartbeat is None:
            break
        if heartbeat.type != mavutil.mavlink.MAV_TYPE_QUADROTOR:
            raise RuntimeError(
                f"Refusing vehicle type {heartbeat.type}; expected ArduCopter SITL"
            )
        if heartbeat.system_status in (
            mavutil.mavlink.MAV_STATE_STANDBY,
            mavutil.mavlink.MAV_STATE_ACTIVE,
        ):
            return
    raise TimeoutError("ArduCopter SITL did not report standby or active within the startup timeout")


def select_stabilize(master, timeout_s: float = 10.0) -> None:
    """Confirm STABILIZE before sending the arm command."""
    if master.flightmode == "STABILIZE":
        return
    print(f"Switching SITL from {master.flightmode} to STABILIZE before arming...")
    master.set_mode("STABILIZE")
    deadline = time.monotonic() + timeout_s
    while (remaining := deadline - time.monotonic()) > 0:
        heartbeat = master.recv_match(type="HEARTBEAT", blocking=True, timeout=remaining)
        if heartbeat is None:
            break
        if heartbeat.get_srcSystem() == master.target_system and master.flightmode == "STABILIZE":
            return
    raise TimeoutError("SITL did not confirm STABILIZE mode before arming")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config/mission.json")
    parser.add_argument("--connect", default="udpin:127.0.0.1:14550")
    parser.add_argument("--output-dir", default="runs")
    parser.add_argument("--show-position", action="store_true",
                        help="Print live GPS coordinates and height above home")
    parser.add_argument("--sitl", action="store_true",
                        help="Confirm the endpoint is an ArduCopter SITL instance")
    args = parser.parse_args()
    if not args.sitl:
        parser.error("mission execution requires --sitl; this project is for simulation only")
    config = load_config(args.config)

    print(f"Connecting to {args.connect} (SITL only)...")
    master = mavutil.mavlink_connection(args.connect, source_system=255)
    wait_for_sitl(master)
    if master.flightmode not in ("STABILIZE", "GUIDED", "AUTO", "LOITER", "ALT_HOLD"):
        print(f"Connected; current mode is {master.flightmode}")

    # Direct SITL connections may only send heartbeats until streams are requested.
    for message_id in (mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
                       mavutil.mavlink.MAVLINK_MSG_ID_MISSION_CURRENT):
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            message_id, 500_000, 0, 0, 0, 0, 0,
        )

    print("Uploading mission...")
    upload_mission(master, config)
    select_stabilize(master)
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0,
    )
    print("Arm command sent; waiting for armed state...")
    deadline = time.monotonic() + 30
    armed = False
    arm_result = None
    status_messages = set()
    while time.monotonic() < deadline:
        msg = master.recv_match(
            type=["HEARTBEAT", "COMMAND_ACK", "STATUSTEXT"], blocking=True, timeout=1,
        )
        if msg is None or msg.get_srcSystem() != master.target_system:
            continue
        kind = msg.get_type()
        if kind == "STATUSTEXT" and msg.text not in status_messages:
            status_messages.add(msg.text)
            print(f"SITL: {msg.text}")
        if kind == "COMMAND_ACK" and msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            arm_result = mavutil.mavlink.enums["MAV_RESULT"][msg.result].name
            print(f"Arm response: {arm_result}")
        if kind == "HEARTBEAT" and msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
            armed = True
            break
    if not armed:
        raise TimeoutError(f"Vehicle did not arm (arm response: {arm_result or 'none received'})")

    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_MISSION_START, 0, 0, 0, 0, 0, 0, 0, 0,
    )
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        msg = master.recv_match(
            type=["HEARTBEAT", "COMMAND_ACK", "STATUSTEXT"], blocking=True, timeout=1,
        )
        if msg is None or msg.get_srcSystem() != master.target_system:
            continue
        kind = msg.get_type()
        if kind == "STATUSTEXT":
            print(f"SITL: {msg.text}")
        if kind == "COMMAND_ACK" and msg.command == mavutil.mavlink.MAV_CMD_MISSION_START:
            if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                raise RuntimeError(f"SITL rejected mission start (MAVLink result {msg.result})")
        if kind == "HEARTBEAT" and master.flightmode == "AUTO":
            break
    else:
        raise TimeoutError("SITL did not confirm AUTO mode within 10 seconds")
    print("AUTO mode selected. Recording telemetry; Ctrl-C stops logging.")

    outdir = Path(args.output_dir)
    outdir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    path = outdir / f"telemetry_{stamp}.csv"
    fields = ["timestamp_utc", "elapsed_s", "lat", "lon", "relative_alt_m",
              "groundspeed_m_s", "heading_deg", "mission_seq", "armed", "mode"]
    start = time.monotonic()
    latest_mission_seq = ""
    next_position_update = 0.0
    try:
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            handle.flush()
            while True:
                msg = master.recv_match(
                    type=["GLOBAL_POSITION_INT", "MISSION_CURRENT", "HEARTBEAT"],
                    blocking=True, timeout=2,
                )
                if msg is None:
                    continue
                kind = msg.get_type()
                if kind == "MISSION_CURRENT":
                    latest_mission_seq = msg.seq
                    continue
                if kind != "GLOBAL_POSITION_INT":
                    continue
                elapsed = time.monotonic() - start
                if args.show_position and elapsed >= next_position_update:
                    print(
                        f"{elapsed:6.1f} s  |  Lat {msg.lat / 1e7:10.7f}°  "
                        f"Lon {msg.lon / 1e7:12.7f}°  |  "
                        f"Height above home {msg.relative_alt / 1000:6.2f} m  |  "
                        f"{master.flightmode}",
                        flush=True,
                    )
                    next_position_update = elapsed + 1.0
                writer.writerow({
                    "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                    "elapsed_s": f"{elapsed:.2f}",
                    "lat": f"{msg.lat / 1e7:.7f}",
                    "lon": f"{msg.lon / 1e7:.7f}",
                    "relative_alt_m": f"{msg.relative_alt / 1000:.3f}",
                    "groundspeed_m_s": f"{((msg.vx**2 + msg.vy**2)**0.5) / 100:.3f}",
                    "heading_deg": f"{msg.hdg / 100:.2f}",
                    "mission_seq": latest_mission_seq,
                    "armed": int(bool(master.motors_armed())),
                    "mode": master.flightmode,
                })
                handle.flush()
                if not master.motors_armed() and elapsed > 15:
                    break
    except KeyboardInterrupt:
        print("Logging interrupted by user.")
    finally:
        master.close()
    print(f"Telemetry saved to {path}")


if __name__ == "__main__":
    main()
