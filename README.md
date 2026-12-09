# Gazi Autonomous Racing Team – Indy Autonomous Challenge (SIM Race)

ROS 2 software stack developed by the **Gazi University Autonomous Racing Team** for the **Indy Autonomous Challenge (IAC) Simulation Race**, running on Autonoma's AWSIM racing simulator (Monza circuit).

🏁 **Result:** 5th place worldwide in the IAC SIM Race category (2024).

---

## Overview

The stack takes GNSS/INS data from the simulated race car, converts it to a local metric frame, and drives the car around the track by following a pre-computed racing line with a speed profile. It also includes basic overtaking behaviour around NPC vehicles.

```
 AWSIM (Autonoma)                         gazi_ws
┌──────────────────┐   novatel_top/inspva   ┌──────────────────────┐  /gazi/position_x
│  Novatel INS     │ ─────────────────────▶ │  converter           │  /gazi/position_y
│  Vehicle data    │                        │  (geodetic → ENU)    │ ───────────────┐
│  Powertrain data │                        └──────────────────────┘                ▼
│                  │   /vehicle_data, /powertrain_data            ┌──────────────────────────┐
│                  │ ───────────────────────────────────────────▶ │  control                 │
│                  │                                              │  - racing-line tracking  │
│                  │ ◀─────────────────────────────────────────── │  - speed profile         │
│  Vehicle inputs  │            /vehicle_inputs                   │  - gear shifting         │
└──────────────────┘   (throttle, brake, steering, gear)          │  - NPC overtaking        │
                                                                  └──────────────────────────┘
```

## Packages

| Package | Description |
|---|---|
| `localization` | Team's own ROS 2 (Python, `rclpy`) package with the converter and control nodes |
| `sim-msgs-main` | Simulator message definitions (`autonoma_msgs`, `novatel_oem7_msgs`, `vectornav_msgs`, `can_msgs`) provided by Autonoma (Apache-2.0) |

### `converter` node
- Subscribes to Novatel `INSPVA` messages.
- Converts latitude / longitude / height to local **ENU coordinates** relative to a track reference point using `pymap3d`.
- Publishes the vehicle's X/Y position for the controller.

### `control` node
- Loads the racing line (`traj6.csv`): x, y coordinates and a reference speed profile.
- Finds the closest point on the racing line and computes the **lateral (cross-track) error** with respect to the path heading.
- **Lateral control:** PD steering controller with speed-scheduled gains (gains scale with 1/v² and 1/v for stability at high speed).
- **Longitudinal control:** speed tracking with gear-dependent throttle gain and proportional braking.
- **Gear shifting:** RPM-based up/down shift logic.
- `controlsol.py` adds **overtaking**: when an NPC car is closer than 8 m, the target line is shifted ±5 m toward the side with more free space, based on the NPC's distance to the inner and outer track boundaries.

## Tech Stack

ROS 2 Humble · Python (`rclpy`) · NumPy · pandas · pymap3d · Autonoma AWSIM · Ubuntu 22.04

## Build & Run

```bash
cd gazi_ws
colcon build
source install/setup.bash

# Terminal 1 – GNSS to ENU conversion
ros2 run localization converter

# Terminal 2 – racing-line tracking controller
ros2 run localization control
```

> Note: trajectory file paths are currently absolute in `control.py`; update them to your workspace path before running.

## Team

Gazi University Autonomous Racing Team – part of the Gazi Robodrive Community, Gazi University, Ankara, Türkiye.
