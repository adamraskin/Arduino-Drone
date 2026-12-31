# 0001. Project baseline

Date: 2026-12-31
Status: Proposed. Adam must read and accept this ADR before the build continues. Change the status to "Accepted" when he does.

This ADR is the baseline of the project: what it must do, the main decisions, the system design, and the stack and host. A later decision that changes it gets a new ADR that supersedes the part it changes.

## Requirements

- A quadcopter with a safe arm, a failsafe and a fast control loop. Maximum tilt 20 degrees.
- A sensor fault for 100 ms disarms the drone.

## Decisions

- The design approved on 2026-10-17 (`docs/flight-control-design.md`) and the decisions in `docs/STATUS.md`.

## System design

- Flight controller (`firmware/receiver`): IMU, control, safety, radio, altitude, payload.
- Radio controller (`firmware/controller`). Packet format: `docs/protocol.md`. Wiring: `docs/wiring.md`.

## Stack and host

- Arduino Mega 2560 flight controller with an Adafruit 10DOF IMU (L3GD20 gyro, LSM303 accel). Arduino Uno radio controller. nRF24 radio: no auto-ack, 10-byte payload, `RF24_PA_MIN`.
- No host tests (no host C++ compiler). CI compiles both sketches. Bench checks are the tests (`docs/flying.md`).

## Open items (Adam must answer these before he accepts this ADR)

- The bench check results (B1 to B7).
- Right stick wiring (not wired now).

## Sources

`docs/STATUS.md`, `docs/flight-control-design.md`, `docs/flying.md`, `docs/protocol.md`, `docs/wiring.md`.
