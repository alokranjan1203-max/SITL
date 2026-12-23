"""Calculate route completion and tracking metrics from a telemetry CSV."""

import argparse
import csv
import json
import math
from pathlib import Path

from .mission import load_config

EARTH_RADIUS_M = 6_371_000.0


def haversine(a, b):
    lat1, lon1 = map(math.radians, a)
    lat2, lon2 = map(math.radians, b)
    dlat, dlon = lat2 - lat1, lon2 - lon1
    h = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    return 2 * EARTH_RADIUS_M * math.asin(math.sqrt(h))


def segment_error(point, start, end):
    """Distance to a segment using a local east/north tangent plane."""
    lat0 = math.radians(start[0])
    def xy(ll):
        return (math.radians(ll[1] - start[1]) * EARTH_RADIUS_M * math.cos(lat0),
                math.radians(ll[0] - start[0]) * EARTH_RADIUS_M)
    px, py = xy(point)
    ex, ey = xy(end)
    denom = ex * ex + ey * ey
    t = 0 if denom == 0 else max(0, min(1, (px * ex + py * ey) / denom))
    return math.hypot(px - t * ex, py - t * ey)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_file")
    parser.add_argument("--config", default="config/mission.json")
    args = parser.parse_args()
    config = load_config(args.config)
    with Path(args.csv_file).open(newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    rows = [r for r in rows if r.get("lat") and r.get("lon")]
    if len(rows) < 2:
        raise SystemExit("Need at least two telemetry positions to evaluate a run")
    track = [(float(r["lat"]), float(r["lon"])) for r in rows]
    targets = [(p.lat, p.lon) for p in config.waypoints]
    reached = []
    for target in targets:
        nearest = min(haversine(pos, target) for pos in track)
        reached.append(nearest <= config.acceptance_radius_m)
    route = [(config.home_lat, config.home_lon), *targets]
    errors = [min(segment_error(p, a, b) for a, b in zip(route, route[1:])) for p in track]
    duration = float(rows[-1]["elapsed_s"]) - float(rows[0]["elapsed_s"])
    metrics = {
        "samples": len(rows),
        "waypoints_reached": sum(reached),
        "waypoints_total": len(targets),
        "mission_complete": all(reached),
        "waypoint_nearest_distances_m": [round(min(haversine(pos, target) for pos in track), 2)
                                         for target in targets],
        "planned_route_distance_m": round(sum(haversine(a, b) for a, b in zip(route, route[1:])), 2),
        "mean_cross_track_error_m": round(sum(errors) / len(errors), 2),
        "max_cross_track_error_m": round(max(errors), 2),
        "duration_s": round(duration, 2),
        "mean_groundspeed_m_s": round(sum(float(r["groundspeed_m_s"]) for r in rows) / len(rows), 2),
    }
    source = Path(args.csv_file)
    output = source.with_name(source.stem + "_metrics.json")
    output.write_text(json.dumps(metrics, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(metrics, indent=2))
    print(f"Saved {output}")


if __name__ == "__main__":
    main()
