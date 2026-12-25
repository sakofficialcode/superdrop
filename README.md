# Superdrop

**FreeRTOS flight-computer firmware for autonomous package-delivery drones.**

![Status](https://img.shields.io/badge/status-in%20development-orange)
![Platform](https://img.shields.io/badge/platform-STM32G4-blue)
![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS-green)

Superdrop is flight-computer firmware for a small package-delivery drone, written in C++ on FreeRTOS. An STM32G474 on the flight board runs sensor fusion, control and the delivery logic. A second STM32 on the payload board holds and releases the package, and the two communicate over CAN.

A pilot's transmitter and a ground laptop share one ExpressLRS radio link to the drone. It carries stick inputs, telemetry and commands as MAVLink. A dispatch service on the laptop assigns delivery jobs and shows the drone's position on a map.

In active development. The sections below describe the target design, and the [roadmap](#roadmap) shows what is finished.

## Contents

- [Features](#features)
- [Architecture](#architecture)
- [Mission state machine](#mission-state-machine)
- [Hardware](#hardware)
- [CAN bus](#can-bus)
- [Ground link](#ground-link)
- [Repository layout](#repository-layout)
- [Running the tests](#running-the-tests)
- [Design notes](#design-notes)
- [Roadmap](#roadmap)

## Features

- Cascaded angle and rate PID control at 500 Hz, with motor mixing and DShot motor output
- State estimation with PX4's EKF2, which estimates attitude, velocity, position and sensor biases from IMU, barometer, compass, GPS and rangefinder data
- Position and altitude hold, with the drone holding position and then landing if the mission side stops sending setpoints
- Jerk-limited trajectories between waypoints, with the trajectory's velocity and acceleration fed forward into the position controller
- A delivery state machine (takeoff, cruise, descent, payload release, return), with return-to-home on link loss, low battery or leaving the geofence
- Manual flight from the transmitter that works without GPS, the position controller or the mission code
- A CAN payload board that confirms the package has left, and keeps it locked if it loses contact with the flight board
- Thrust feedforward at payload release, using the package mass from the delivery job, and a hover-thrust estimator that finds the new hover point after the drop
- Range checks that compare the energy a delivery needs with what the battery has left, before accepting a job and during the flight
- Flight logs on a microSD card, recorded at the full control rate
- Watchdog, battery monitoring, and per-task stack and CPU usage
- Software-in-the-loop testing that runs the control and mission code inside [gym-pybullet-drones](https://github.com/utiasDSL/gym-pybullet-drones)

## Architecture

The flight board runs everything on one core, so FreeRTOS priorities decide what gets the CPU. `flight_control` has the highest priority and preempts every other task. It never waits on data from them, so if the mission or telemetry code stalls, the drone can still hold its attitude and respond to the pilot.

### Flight board tasks

In order of priority, highest first:

| Task | Rate | Responsibility |
|---|---|---|
| `flight_control` | 500 Hz | Read IMU, filter gyro, propagate attitude between EKF updates, run angle and rate PID, mix and output to motors; apply the kill switch and flight mode |
| `link` | On receive | Parse MAVLink from the radio, write stick setpoints, forward commands, detect link loss |
| `nav` | 100 Hz | PX4's EKF2 for attitude, velocity, position and sensor biases; trajectory generation, hover-thrust estimation, and position and altitude controllers that produce attitude and thrust setpoints |
| `sensors` | 50 Hz | Read the barometer and compass |
| `gps` | 10 Hz | Parse position and velocity from the GPS receiver |
| `payload` | On receive | Exchange DroneCAN messages with the payload board and monitor that it is alive |
| `mission` | 10 Hz + events | Delivery state machine, failsafes, range checks, target waypoints for `nav` |
| `telemetry` | 10 Hz | Send state to the ground over MAVLink |
| `health` | 1 Hz | Battery, watchdog, stack and CPU monitoring |
| `logger` | Background | Write the flight log to the microSD card |

### Data between tasks

| From → to | Data | Mechanism |
|---|---|---|
| IMU interrupt → `flight_control` | New sample ready | Direct task notification |
| `link` → `flight_control` | Stick positions, arm, flight mode, kill | Mailbox |
| `flight_control` → `nav` | IMU samples as delta angles and delta velocities (500 Hz) | Queue |
| `sensors`, `gps`, `payload` → `nav` | Altitude, heading, position and height above ground | Queue |
| `nav` → `flight_control` | Attitude and thrust setpoint | Mailbox |
| `nav` → `flight_control` | Attitude estimate and gyro bias | Mailbox |
| `mission` → `nav` | Target waypoint and package mass on board, resent every cycle | Mailbox |
| `link` → `mission` | Delivery jobs and commands | Queue |
| `mission` ↔ `payload` | Release request, release result | Queue |
| `health`, `link`, `payload` → `mission` | Low battery, link loss, sensor and payload faults | Event group |
| `nav`, `mission` → `telemetry` | Latest state | Mailbox |
| `flight_control` → `logger` | Sensor samples and control outputs (500 Hz) | Stream buffer |

A mailbox here is a one-item queue written with `xQueueOverwrite` and read with `xQueuePeek`, so the reader always gets the latest value without waiting.

## Mission state machine

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Preflight: job received
    Preflight --> Idle: checks failed or out of range
    Preflight --> Takeoff: checks passed
    Takeoff --> Cruise: target altitude reached
    Cruise --> Descend: over drop point
    Descend --> Release: at drop height
    Release --> RTH: release confirmed or timed out
    state "Return to home" as RTH
    RTH --> Land: over home
    Land --> Idle: landed

    Cruise --> RTH: link lost / low battery / geofence
    Descend --> RTH: abort
    Takeoff --> Land: abort
```

The pilot can switch to manual flight or position hold from any state, which takes control away from the mission.

## Hardware

Development starts on a NUCLEO-F401RE, which has the same Cortex-M4F core but no CAN. The parts below are the target design.

The STM32G474 was chosen over an STM32F446, which has similar flash, RAM and clock speed. The G474's FDCAN controller supports CAN FD and is the same CAN peripheral as on the STM32H7 chips in current Pixhawk flight controllers, where the F446 has the older bxCAN. The G474 also has a DMAMUX, which lets any DMA channel serve any peripheral, so the IMU, DShot output and UARTs can all use DMA without competing for fixed channel assignments.

### Flight board

| Part | Role | Interface |
|---|---|---|
| STM32G474RET6 | Flight computer | — |
| ST LSM6DSV16X | Gyroscope and accelerometer | SPI3 + interrupt pin |
| Bosch BMP390 | Barometer | I2C1 |
| MEMSIC MMC5983MA, on a mast | Compass | I2C2 |
| u-blox MAX-M10S, with an active antenna on the mast | GPS | USART3 |
| RadioMaster RP3 V2 (ExpressLRS) | Radio receiver | USART1, 460800 baud |
| TI TCAN3413 | CAN transceiver | FDCAN1 |
| microSD card | Flight log | SPI2 |

### Payload board

| Part | Role | Interface |
|---|---|---|
| STM32G431KBT6 | Payload controller | — |
| TI TCAN3413 | CAN transceiver | FDCAN1 |
| MG90S servo | Package release | PWM (TIM3) |
| Omron D2F lever microswitch | Detects that the package has left | GPIO |
| Benewake TFmini Plus | Height above ground | USART1 |

### Power and airframe

| Part | Role |
|---|---|
| 500 mm quadcopter frame, 2216 920 KV motors, 10×4.5 in propellers, 20 A ESCs | Airframe and propulsion, driven with DShot (TIM3) |
| 4S2P lithium-ion pack, 9 Ah | Battery |
| Holybro PM02D power module (TI INA228) | 5.2 V supply, battery voltage and current over I2C2 |

The airframe is sized for a 500 g package and an estimated 18 minutes of hover while carrying it.

## CAN bus

The flight and payload boards exchange [DroneCAN](https://dronecan.github.io/) messages at 1 Mbit/s.

| Message | Direction | Rate |
|---|---|---|
| `protocol.NodeStatus` | Both | 1 Hz |
| `equipment.hardpoint.Command` | Flight → payload | While holding or releasing |
| `equipment.hardpoint.Status` | Payload → flight | 10 Hz, and as soon as the microswitch changes |
| `equipment.range_sensor.Measurement` | Payload → flight | 50 Hz |

`mission` leaves the Release state when the payload board reports that the package has left. If that report doesn't arrive in time, the drone returns home and flags the delivery as failed.

## Ground link

ExpressLRS runs in MAVLink mode, which carries the transmitter's stick channels and two-way MAVLink over the same 2.4 GHz link.

| Data | Direction | Rate |
|---|---|---|
| Stick channels, arm, flight mode, kill | Transmitter → drone | Continuous |
| Delivery job, as a MAVLink mission | Laptop → drone | Per job |
| Abort, return home | Laptop → drone | On demand |
| `ATTITUDE` | Drone → ground | 10 Hz |
| `GLOBAL_POSITION_INT` | Drone → ground | 5 Hz |
| `GPS_RAW_INT`, `SYS_STATUS`, `HEARTBEAT` | Drone → ground | 1 Hz |
| `STATUSTEXT` | Drone → ground | On state changes, failsafes and errors |

On the laptop, a gateway passes this data to the dispatch service and dashboard over MQTT.

## Repository layout

```text
superdrop/
├── CMakeLists.txt            # PC build: host tests and ground tools
├── firmware/
│   ├── components/
│   │   ├── hal/              # bus interfaces (I2C, later SPI, UART, CAN) that drivers are written against
│   │   ├── math/             # vectors and quaternions (hardware-independent)
│   │   ├── fusion/           # sensor adapters and settings for EKF2 (hardware-independent)
│   │   ├── control/          # PID loops, motor mixing, trajectory generation, hover-thrust estimator (hardware-independent)
│   │   ├── mission/          # delivery state machine, range checks (hardware-independent)
│   │   ├── comms/            # MAVLink link, DroneCAN messages, payload logic (hardware-independent)
│   │   └── drivers/          # IMU, barometer, compass, GPS, rangefinder, written against hal/ (hardware-independent)
│   ├── app/                  # FreeRTOS tasks for the flight and payload boards
│   ├── bsp/                  # startup code, clock and pin setup, and each board's hal/ implementations (I2C, FDCAN, DShot, servo PWM)
│   ├── third_party/px4/      # PX4's EKF2 and the libraries it needs, copied from PX4 v1.18.0
│   └── test/host/            # unit tests that run on a PC, with simulated buses and clocks in place of hardware
├── ground/                   # MAVLink gateway, MQTT broker, dispatch service, dashboard
├── sim/                      # gym-pybullet-drones bridge to the firmware code, SIL tests
└── docs/                     # design notes, wiring, measurements
```

## Running the tests

The hardware-independent components build and run on a PC with CMake and a C++17 compiler. The `CMakeLists.txt` at the repository root is the PC build:

```sh
cmake -S . -B build/host
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

With Visual Studio, add `--config Debug` to the build command and `-C Debug` to `ctest`.

## Design notes

- Reading the IMU, propagating the attitude, running the PID loops and writing the motor outputs all happen in `flight_control`, once per IMU sample. These steps always run back to back, so splitting them into separate tasks would only add a context switch and a queue handoff to every cycle.
- The IMU interrupt wakes `flight_control` with a direct task notification rather than a semaphore. Only one task ever waits on it, so a notification is enough and costs less.
- Setpoints and state go through mailboxes instead of mutex-protected structs. `flight_control` reads its setpoint with `xQueuePeek` and never waits, and there's no mutex for a lower-priority task to hold while it runs.
- The estimator is PX4's EKF2, copied unchanged from PX4 v1.18.0 under its BSD licence. It is built with only its barometer, GPS, magnetometer and rangefinder features, and small local headers replace the three message structs it normally gets from PX4's uORB middleware.
- `nav` runs the EKF rather than `flight_control`, so the filter's 100 Hz update never delays the 500 Hz loop. Between EKF updates, `flight_control` rotates the latest EKF attitude forward using the gyro readings minus the EKF's bias estimate.
- Stick inputs go from `link` straight to `flight_control`, which checks the flight mode and kill switch itself. Manual flight keeps working if `nav` or `mission` fails.
- `mission` resends the target waypoint every cycle. If `nav` goes 1 s without one, it holds position; after 5 s it starts a landing.
- `nav` plans a jerk-limited trajectory from its current position and velocity to each target waypoint, within speed, acceleration and jerk limits, and samples it every cycle. The sampled velocity and acceleration are fed forward into the position and velocity controllers, so their feedback terms only correct the tracking error. If `nav` used the waypoint directly as a position setpoint, each new waypoint would be a step change, and the drone would pitch hard toward it at full speed.
- No code under `components/`, including the drivers, uses STM32 or FreeRTOS headers, so all of it can be unit-tested on a PC and the control code can run inside the simulator. Drivers reach their chips through small bus interfaces in `hal/`, and each board's `bsp/` implements those interfaces with ST's HAL. In the tests, a simulated I2C bus holds an array of registers, records every write, and can be made to fail a transfer, and delays go through a clock interface so a test that waits 10 ms finishes immediately. CAN frames pass through the same kind of send/receive interface, and the tests replace it with a simulated bus that can drop, delay and reorder them.
- Tasks are created with `xTaskCreateStatic`, so their stacks are allocated at build time rather than from the heap.
- The payload board is separate because the release mechanism sits under the airframe at the end of a cable, next to a servo that causes electrical noise. CAN's differential signalling tolerates that noise. The laser is on the same board because it also has to face the ground.
- The compass is on a mast with the GPS antenna because the motor and battery currents near the flight board would distort its readings. It connects over I2C rather than SPI because I2C needs fewer wires up the mast, and a 50 Hz compass needs very little bandwidth. It shares I2C2 with the power module.
- Sharing one radio link between the sticks and telemetry means both are lost together. `link` runs its own timeout on stick messages, and the response depends on the flight mode: an autonomous flight returns home, and a manual flight holds position and lands.
- Physics comes from gym-pybullet-drones rather than a custom model. The `control` and `fusion` components are compiled into a shared library and called from Python, so the software-in-the-loop tests run the same code that flies the drone. The bridge adds what the drone sees and the stock simulator doesn't: IMU noise and bias, sensor latency, battery sag and the 500 Hz / 100 Hz loop rates. The vehicle model uses the quad's measured mass and inertia, test runs can randomize mass, inertia, motor constants and latency, and payload release changes the mass mid-flight.
- When the package leaves, the drone has more thrust than it needs to hover, and without a correction it climbs until the vertical velocity controller's integrator winds down. The payload board sends `equipment.hardpoint.Status` as soon as its microswitch changes rather than waiting for the next 10 Hz message, and `mission` then sets the package mass it sends to `nav` to zero. In that cycle `nav` scales its hover thrust by the drone's mass without the package divided by its mass with it. A hover-thrust estimator, a one-state Kalman filter on commanded thrust and measured vertical acceleration, then corrects what the feedforward got wrong, along with the slow change in hover thrust as the battery voltage drops.

## Roadmap

- [x] Phase 1: Vector and quaternion math as a C++ library, with unit tests
- [ ] Phase 2: Bus interfaces and drivers for the compass, barometer, IMU, GPS receiver and rangefinder, tested on a PC against simulated buses
  - [x] I2C and SPI bus interfaces, with simulated versions for the tests
  - [x] MMC5983MA compass
  - [x] LSM6DSV16X gyroscope and accelerometer
  - [ ] BMP390 barometer
  - [ ] MAX-M10S GPS receiver
  - [ ] TFmini Plus rangefinder
- [ ] Phase 3: PID loops, the quaternion attitude controller and X-quad motor mixing as a C++ library, with a closed-loop test against a simple rigid-body model of the quad
- [ ] Phase 4: FreeRTOS on the NUCLEO-F401RE, with ST HAL versions of the bus interfaces and a 500 Hz `flight_control` task whose jitter and execution time are measured
- [ ] Phase 5: DroneCAN messages and payload release logic, tested on a PC over a simulated bus
- [ ] Phase 6: PX4's EKF2 built on a PC and fed simulated sensor data with known ground truth; flash, RAM and CPU use measured for a Cortex-M4 build
- [ ] Phase 7: STM32G474 and STM32G431 boards, with the drivers running on real sensors, DroneCAN between the two boards with bus fault tests, and microSD logging
- [ ] Phase 8: Firmware bridge into gym-pybullet-drones, with the controller gains tuned in simulation; position hold and the mission state machine flying full deliveries in simulation, with the EKF in the loop
- [ ] Phase 8b: Trajectory generation along the delivery route, the payload-release feedforward and the hover-thrust estimator; altitude change at release measured in simulation with and without the feedforward, across randomized vehicle parameters
- [ ] Phase 9: DShot output and ExpressLRS link, PID tuning one axis at a time on a test rig, then first manual flights
- [ ] Phase 10: EKF and position hold on real sensors, outdoor flights, MAVLink telemetry and the ground dashboard
- [ ] Phase 10b: System identification from flight logs, replaying real flights in the simulator
- [ ] Phase 11: Payload release and full delivery runs, with the altitude change at release compared against the simulator
- [ ] Phase 12: Custom payload and flight PCBs
- [ ] Phase 13: LTE link for flights beyond radio range
