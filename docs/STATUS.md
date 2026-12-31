# Arduino drone: status and goals

Last updated: 2026-12-30 (format only; the last work was on 2026-10-17). Read this first. Hardware side project, no deadline.

## Goal

A quadcopter with an Arduino Mega flight controller (`firmware/receiver`) and an Arduino Uno radio controller (`firmware/controller`), with a safe arm, a failsafe and a fast control loop. The design: [flight-control-design.md](flight-control-design.md).

## Status

- The code for both boards is written (2026-10-17). Both sketches compile with no errors and no warnings. CI (`.github/workflows/compile.yml`) compiles both.
- Docs: [wiring.md](wiring.md), [flying.md](flying.md), [protocol.md](protocol.md), the README.
- Next step: the bench checks with the propellers removed, done by Adam ([flying.md](flying.md) parts A and B).

## Decisions made while coding (2026-10-17)

These are in the design. Read them before the bench checks.

- The gyro and the accel use own I2C reads with a 3 ms timeout. The library gyro read tries again for ever when the bus fails. A sensor fault for 100 ms disarms the drone.
- Radio: no auto-ack, payload size 10 bytes, `RF24_PA_MIN` as in the old code.
- Without the right stick, bit 7 of `buttons` is set and the left stick alone arms.
- At throttle 0 the motors idle with no PID.
- Maximum tilt 20 degrees ([notes.md](notes.md)).

## Next steps

1. Adam: [flying.md](flying.md) part A (upload, Serial Monitor shows `ready, disarmed`).
2. Adam: bench check B1 (tilt the nose down, tilt the right side down, turn right). Paste the Serial Monitor lines to Claude.
3. Claude: set the axis maps, invert flags and yaw signs from that output.
4. Adam: bench checks B2 to B7. Tell Claude which ones fail.

## Open items

| # | Item | State |
|---|---|---|
| 1 | IMU board model | Closed: Adafruit 10DOF. The old code never read the gyro, so bench check A6 must show that the gyro answers. |
| 2 | Motor spin directions | Not in the old code. The default X layout is used. Bench check B5 confirms it. |
| 3 | IMU orientation | Adam thinks 90 degrees. The default maps use 90 degrees. Bench check B1 sets them. |
| 4 | Right stick wiring | Not wired. `RIGHT_STICK_WIRED` is 0 in `controller.ino`. The drone arms with the left stick only and holds level. |

## Tools on this PC

- `arduino-cli` comes with the Arduino IDE: `C:\Users\Adam\AppData\Local\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe`
- The AVR core and the libraries are installed (`Documents\Arduino\libraries`).
- There is no host C++ compiler (`g++`). Logic tests on the PC are not possible. Use compile checks and bench checks.

## Working rules

- Adam does the git work. Do not run git commands unless Adam asks. When Adam allows git in a session, you can use it until the session ends.
- Never add Claude as a co-author.
- Keep all plans, specs and status in plain `.md` files in `docs/`. Do not use the superpowers skills or their folders.
- At the end of a session, update this file: status, next steps, open items, date.
