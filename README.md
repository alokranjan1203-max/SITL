# Autonomous Waypoint Navigation using ArduPilot SITL

A small, reproducible project for creating, uploading, and evaluating waypoint missions in ArduCopter SITL. The controller runs as a Python ground station over MAVLink; ArduPilot SITL handles flight control and simulated vehicle dynamics.

> **Simulation only.** The runner requires an explicit `--sitl` confirmation and checks for a quadrotor heartbeat. MAVLink does not reliably identify SITL versus a real Copter, so this confirmation is not a hardware interlock. Do not connect it to a real aircraft.

## What this project demonstrates

- Configurable geographic waypoint missions, including takeoff and return-to-launch.
- MAVLink mission upload with request/acknowledgement handling.
- Automated mission start in SITL and position/mission telemetry logging to CSV.
- A metrics script reporting waypoint completion, route distance, cross-track error, and mission duration.

ArduPilot already provides waypoint following. The project contribution here is a repeatable mission-generation, execution, and measurement workflow; it does not claim a new flight-control algorithm.

## Requirements

- Linux or WSL2
- ArduPilot source tree with `sim_vehicle.py` and its SITL prerequisites
- Python 3.10+

## Setup

Install ArduPilot following its [SITL setup guide](https://ardupilot.org/dev/docs/using-sitl-for-ardupilot-testing.html). From this project directory:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

Start Copter SITL from the ArduPilot checkout (replace the path as needed):

```bash
cd ~/ardupilot/ArduCopter
sim_vehicle.py -v ArduCopter --console --map
```

The default connection is `udpin:127.0.0.1:14550`, commonly forwarded by MAVProxy. Change it with `--connect` if your setup uses another endpoint.

## Run a mission

In another terminal, from this project directory:

```bash
source .venv/bin/activate
python -m waypoint_nav.run --sitl --config config/mission.json
```

The runner waits for a heartbeat, uploads the mission, arms the simulated vehicle, selects AUTO, and logs telemetry. It exits after landing/RTL completes or when interrupted. CSV files are written under `runs/`.

Add `--show-position` to display live latitude, longitude, and height above home in the terminal during a demo.

For a safe dry review of mission geometry, print the planned items without connecting:

```bash
python -m waypoint_nav.plan --config config/mission.json
```

## Configure waypoints

Edit `config/mission.json`. Coordinates in the example are near the default ArduCopter SITL location; set `home` and each waypoint for your chosen SITL location. Altitude is metres above home. Keep the route compact for the default simulation area.

## Evaluate a run

```bash
python -m waypoint_nav.evaluate runs/<telemetry-file>.csv --config config/mission.json
```

Metrics are printed as JSON and saved beside the CSV. `cross_track_error_m` is computed against straight-line segments between configured waypoints using a local tangent-plane approximation, suitable for short SITL routes.

## Project workflow

1. Establish the baseline with the supplied mission.
2. Run it at least five times and retain each telemetry CSV.
3. Change one condition at a time (for example waypoint spacing or wind), then repeat the runs.
4. Compare completion, cross-track error, and duration; discuss variation and failures in the viva.

## Safety and limitations

- Use SITL only. The scripts include a vehicle-type guard, but that is not a substitute for operational safety procedures.
- The sample mission uses ArduCopter commands and is not intended for Plane or Rover.
- GPS-position telemetry is sampled at 2 Hz. Brief excursions between samples can be missed.
- RTL is the final action; verify your SITL home position and parameters before starting.

## Viva details to fill in

- Name: ____________________
- Roll No.: ____________________
- Department: Information Technology
- Semester: 7th
- Project Guide: ____________________
- Project Progress Viva: 06.10.2026
