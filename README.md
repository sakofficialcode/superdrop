# Superdrop

**FreeRTOS flight-computer firmware for autonomous package-delivery drones.**

![Status](https://img.shields.io/badge/status-in%20development-orange)
![Platform](https://img.shields.io/badge/platform-ESP32--S3-blue)
![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS-green)

Superdrop is flight-computer firmware for a small package-delivery drone. It's built on FreeRTOS through ESP-IDF and targets the ESP32-S3.

The firmware does its own flight control, with sensor fusion, PID loops and motor output running on one core. The other core runs the delivery state machine and talks to a ground service over WiFi using MQTT. The ground service assigns delivery jobs, shows the drone's position on a map, and hosts firmware updates.

In active development, follow [roadmap](#roadmap) for implementation status.

## Contents

- [Features](#features)
- [Architecture](#architecture)
- [Mission state machine](#mission-state-machine)
- [Hardware](#hardware)
- [Repository layout](#repository-layout)
- [Getting started](#getting-started)
- [Ground link (MQTT)](#ground-link-mqtt)
- [Design notes](#design-notes)
- [Roadmap](#roadmap)

## Features

- Cascaded angle and rate PID control at 500 Hz, with motor mixing and DShot motor output
- Orientation estimation with a Mahony filter, and an extended Kalman filter for position and velocity using IMU, barometer and GPS data
- Position and altitude hold, with the drone holding position and then landing if the mission side stops sending setpoints
- A delivery state machine (takeoff, cruise, descent, payload release, return), with return-to-home on link loss, low battery or leaving the geofence
- Telemetry and commands over MQTT
- OTA firmware updates from GitHub Releases
- Watchdog, battery monitoring, and per-task stack and CPU usage
- A PC simulator that runs the control and mission code against a quadcopter physics model

## Architecture

The firmware is an ESP-IDF project split across the ESP32-S3's two cores. Core 1 runs everything needed to keep the drone in the air: sensor reads, state estimation and the control loops. Core 0 runs the mission logic, communication and monitoring, alongside ESP-IDF's WiFi stack. Nothing on core 1 blocks on data from core 0, so if the mission side stalls, the flight side can still hold position and land.

### Flight side (core 1)

| Task | Rate | Priority | Responsibility |
|---|---|---|---|
| `flight_control` | 500 Hz | Highest | Read IMU, filter gyro, update orientation, run angle and rate PID, mix and output to motors |
| `nav` | 50 Hz | High | EKF for position and velocity; position and altitude controllers that produce attitude and thrust setpoints |
| `baro` | 50 Hz | Medium | Read pressure, compute altitude |
| `gps` | 5–10 Hz | Medium | Parse GPS fixes from UART |

### Mission side (core 0)

| Task | Rate | Priority | Responsibility |
|---|---|---|---|
| `mission` | 10 Hz + events | Medium | Delivery state machine, failsafes, position setpoints for `nav` |
| `command` | On message | Medium | Validate incoming commands, forward to `mission` |
| `telemetry` | 10 Hz | Low | Publish state over MQTT |
| `health` | 1 Hz | Low | Battery, watchdog, stack and CPU monitoring |

### Data between tasks

| From → to | Data | Mechanism |
|---|---|---|
| IMU interrupt → `flight_control` | New sample ready | Direct task notification |
| `flight_control` → `nav` | Orientation and averaged acceleration (50 Hz) | Queue |
| `baro`, `gps` → `nav` | Measurements | Queue |
| `nav` → `flight_control` | Attitude and thrust setpoint | Mailbox |
| `mission` → `nav` | Position setpoint, resent every cycle | Mailbox |
| `command` → `mission` | Validated commands | Queue |
| `health` → `mission` | Low battery, sensor faults | Event group |
| `nav`, `mission` → `telemetry` | Latest state | Mailbox |

A mailbox here is a one-item queue written with `xQueueOverwrite` and read with `xQueuePeek`, so the reader always gets the latest value without waiting.

## Mission state machine

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Preflight: job received
    Preflight --> Idle: checks failed
    Preflight --> Takeoff: checks passed
    Takeoff --> Cruise: target altitude reached
    Cruise --> Descend: over drop point
    Descend --> Release: at drop height
    Release --> RTH: payload released
    state "Return to home" as RTH
    RTH --> Land: over home
    Land --> Idle: landed

    Cruise --> RTH: link lost / low battery / geofence
    Descend --> RTH: abort
    Takeoff --> Land: abort
```

## Hardware

| Part | Role | Interface |
|---|---|---|
| ESP32-S3-DevKitC-1 | Flight computer, WiFi | — |
| ICM-42688-P breakout | 6-axis IMU | SPI + interrupt pin |
| BMP390 breakout | Barometer | I²C |
| u-blox M10 GPS module | Position | UART |
| Quadcopter frame, 4 brushless motors, 4-in-1 ESC | Airframe and propulsion | DShot (RMT) |
| LiPo battery | Power; voltage read for battery monitoring | ADC (voltage divider) |
| Micro servo (SG90 or similar) | Payload release | PWM (LEDC) |

## Repository layout

```text
superdrop/
├── firmware/                 # ESP-IDF project
│   ├── main/                 # app_main, task creation
│   ├── components/
│   │   ├── drivers/          # IMU, barometer, GPS, motors, servo
│   │   ├── fusion/           # orientation filter + EKF (hardware-independent)
│   │   ├── control/          # PID loops, motor mixing (hardware-independent)
│   │   ├── mission/          # delivery state machine (hardware-independent)
│   │   └── comms/            # WiFi, MQTT, OTA
│   └── test/host/            # unit tests that run on a PC
├── ground/                   # MQTT broker, dispatch service, dashboard
├── sim/                      # quadcopter physics model that runs the firmware logic on a PC
├── docs/                     # design notes, wiring, measurements
└── .github/workflows/        # CI/CD
```

## Getting started

### Prerequisites

- [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/get-started/) v5 or later
- Docker, for the ground stack
- Python 3.11+, for the simulator

### Build and flash the firmware

```sh
cd firmware
idf.py set-target esp32s3
idf.py menuconfig              # Superdrop → WiFi credentials, MQTT broker URI
idf.py build
idf.py -p <PORT> flash monitor # e.g. COM3 on Windows, /dev/ttyUSB0 on Linux
```

### Run the ground stack

```sh
cd ground
docker compose up
```

## Ground link (MQTT)

Payloads are JSON. `{id}` is the drone's ID, set in `menuconfig`.

| Topic | Direction | Content |
|---|---|---|
| `superdrop/{id}/telemetry` | Drone → ground | Position, orientation, battery, mission state (10 Hz) |
| `superdrop/{id}/status` | Drone → ground | `online` / `offline` (retained; `offline` set as last will) |
| `superdrop/{id}/cmd` | Ground → drone | Dispatch job, abort, return home |
| `superdrop/{id}/event` | Drone → ground | State transitions, failsafe triggers, errors |

## Design notes

- Flight tasks are pinned to core 1 and everything else to core 0. ESP-IDF runs the WiFi task on core 0 by default, so this keeps network activity from adding jitter to the control loop.
- Reading the IMU, updating the orientation filter, running the PID loops and writing the motor outputs all happen in `flight_control`, once per IMU sample. These steps always run back to back, so splitting them into separate tasks would only add a context switch and a queue handoff to every cycle.
- The IMU interrupt wakes `flight_control` with a direct task notification rather than a semaphore. Only one task ever waits on it, so a notification is enough and costs less.
- Setpoints and state go through mailboxes instead of mutex-protected structs. `flight_control` reads its setpoint with `xQueuePeek` and never waits, and there's no mutex for a lower-priority task to hold while it runs.
- `mission` resends the position setpoint every cycle. If `nav` goes 1 s without one, it holds position; after 5 s it starts a landing.
- The fusion, control and mission components don't call ESP-IDF directly, so they can be unit-tested on a PC and run inside the simulator.
- Flight tasks are created with `xTaskCreateStaticPinnedToCore`, so their stacks are allocated at build time rather than from the heap.
- MQTT is used instead of raw UDP mainly for retained messages and last-will, which give online/offline status without extra code, and QoS 1 for command delivery.

## Roadmap

- [ ] Phase 0: ESP-IDF project, WiFi connection
- [ ] Phase 1: IMU driver and orientation filter in `flight_control`, streamed to a laptop; `health` task
- [ ] Phase 2: PID loops and motor mixing, tested in the simulator, then tuned one axis at a time on a test rig; CI running the unit tests
- [ ] Phase 3: First flights on a brushed micro quad with attitude hold
- [ ] Phase 4: MQTT telemetry and commands, ground dashboard
- [ ] Phase 5: Barometer, GPS, EKF and position hold; outdoor flights on the full-size frame
- [ ] Phase 6: Mission state machine, payload release and full delivery runs
- [ ] Phase 7: OTA updates from GitHub Releases, hosted ground stack
