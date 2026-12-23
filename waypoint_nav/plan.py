"""Print the configured mission without connecting to an autopilot."""

import argparse
from .mission import load_config, mission_items


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config/mission.json")
    args = parser.parse_args()
    config = load_config(args.config)
    for index, (command, lat, lon, altitude, radius) in enumerate(mission_items(config)):
        print(f"{index:02d}: command={command} lat={lat:.7f} lon={lon:.7f} "
              f"alt={altitude:.1f}m radius={radius:.1f}m")


if __name__ == "__main__":
    main()
