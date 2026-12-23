"""Mission configuration and MAVLink mission item construction."""

import json
from dataclasses import dataclass
from pathlib import Path

from pymavlink import mavutil


@dataclass(frozen=True)
class Waypoint:
    name: str
    lat: float
    lon: float
    altitude_m: float


@dataclass(frozen=True)
class MissionConfig:
    home_lat: float
    home_lon: float
    takeoff_altitude_m: float
    waypoints: tuple[Waypoint, ...]
    acceptance_radius_m: float
    rtl_after_mission: bool


def load_config(path: str | Path) -> MissionConfig:
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    home = raw["home"]
    waypoints = tuple(Waypoint(**item) for item in raw["waypoints"])
    if not waypoints:
        raise ValueError("Configure at least one waypoint")
    for point in (Waypoint("home", home["lat"], home["lon"], 0), *waypoints):
        if not -90 <= point.lat <= 90 or not -180 <= point.lon <= 180:
            raise ValueError(f"Invalid coordinates for {point.name}")
    if raw["takeoff_altitude_m"] <= 0 or any(p.altitude_m <= 0 for p in waypoints):
        raise ValueError("Takeoff and waypoint altitudes must be positive")
    return MissionConfig(
        home_lat=home["lat"], home_lon=home["lon"],
        takeoff_altitude_m=float(raw["takeoff_altitude_m"]),
        waypoints=waypoints,
        acceptance_radius_m=float(raw.get("acceptance_radius_m", 3)),
        rtl_after_mission=bool(raw.get("rtl_after_mission", True)),
    )


def mission_items(config: MissionConfig):
    """Return (command, lat, lon, altitude, param1) entries in mission order."""
    items = [
        (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, config.home_lat,
         config.home_lon, config.takeoff_altitude_m, 0.0)
    ]
    for point in config.waypoints:
        items.append((mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, point.lat,
                      point.lon, point.altitude_m, config.acceptance_radius_m))
    if config.rtl_after_mission:
        items.append((mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
                      0.0, 0.0, 0.0, 0.0))
    return items


def upload_mission(master, config: MissionConfig, timeout_s: float = 10.0) -> None:
    """Upload mission items using the MAVLink mission request protocol."""
    # ArduPilot reserves sequence zero for home. Takeoff must be sequence one.
    home = (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            config.home_lat, config.home_lon, 0.0, 0.0)
    items = [home, *mission_items(config)]
    mav = master.mav
    mav.mission_clear_all_send(master.target_system, master.target_component)
    clear_ack = master.recv_match(type="MISSION_ACK", blocking=True, timeout=timeout_s)
    if clear_ack is None:
        # Some ArduPilot versions do not ACK an empty mission clear; count upload
        # still replaces the mission and will provide a final ACK.
        pass

    mav.mission_count_send(master.target_system, master.target_component,
                           len(items), mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
    sent: set[int] = set()
    deadline = __import__("time").monotonic() + timeout_s
    while __import__("time").monotonic() < deadline:
        message = master.recv_match(
            type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
            blocking=True, timeout=max(0.1, deadline - __import__("time").monotonic()),
        )
        if message is None:
            continue
        if message.get_type() == "MISSION_ACK":
            if message.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
                raise RuntimeError(f"Mission rejected by autopilot (ACK {message.type})")
            return
        seq = int(message.seq)
        if not 0 <= seq < len(items):
            raise RuntimeError(f"Autopilot requested invalid mission item {seq}")
        command, lat, lon, altitude, param1 = items[seq]
        frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        x, y = round(lat * 1e7), round(lon * 1e7)
        if message.get_type() == "MISSION_REQUEST_INT":
            mav.mission_item_int_send(
                master.target_system, master.target_component, seq, frame,
                command, 0 if seq else 1, 1, param1, 0, 0, 0, x, y, altitude,
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
            )
        else:
            mav.mission_item_send(
                master.target_system, master.target_component, seq,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, command,
                0 if seq else 1, 1, param1, 0, 0, 0, lat, lon, altitude,
            )
        sent.add(seq)
        deadline = __import__("time").monotonic() + timeout_s
    raise TimeoutError(f"Mission upload timed out; sent items {sorted(sent)}")
