# Project Status

Last update: 2026-10-17

Read this file first when you start work again.

## Where the work stopped

| Step | Status |
|---|---|
| 1. Read the old code and find problems | Done |
| 2. Design flight control, failsafe, fast loop | Done. Approved in chat. |
| 3. Restructure the repo | Done |
| 4. Write the design spec | Done: [flight-control-design.md](flight-control-design.md) |
| 5. User reviews the spec | Done (2026-10-17): "spec looks fine" |
| 6. Add a task list to the spec | Done: spec section 15 |
| 7. Write the code (controller and receiver) | Done (2026-10-17) |
| 8. Compile both sketches | Done. No errors, no warnings in the sketch code. |
| 9. Write `docs/wiring.md`, `docs/flying.md`, `docs/protocol.md`, full README | Done |
| 10. Bench checks (propellers removed) | **Next step.** User does this: [flying.md](flying.md) part B. |

## Open items for the user

| # | Item | State |
|---|---|---|
| 1 | IMU board model | Closed: Adafruit 10DOF. The old code never read the gyro, so bench check A6 must show that the gyro answers. |
| 2 | Motor spin directions | Not in the old code. The default X layout is used. Bench check B5 confirms it. |
| 3 | IMU orientation | The user thinks 90 degrees. The default maps use 90 degrees. Bench check B1 sets them. The user can paste the Serial Monitor output. |
| 4 | Right stick wiring | Not wired. `RIGHT_STICK_WIRED` is 0 in `controller.ino`. The drone arms with the left stick only and holds level. |

## Decisions made while coding (2026-10-17)

These are in the spec. Read them before the bench checks.

- The gyro and the accel use own I2C reads with a 3 ms timeout. The library gyro read tries again for ever when the bus fails. A sensor fault for 100 ms disarms the drone.
- Radio: no auto-ack, payload size 10 bytes, `RF24_PA_MIN` as in the old code.
- Without the right stick, bit 7 of `buttons` is set and the left stick alone arms.
- At throttle 0 the motors idle with no PID.

## Work method

- Do not use the superpowers skills or their folders (`docs/superpowers/`). Keep all plans, specs, and status in plain `.md` files in `docs/`.
- Do not run git commands. The user does all git operations.

## Tools on this PC

- `arduino-cli` comes with the Arduino IDE:
  `C:\Users\Adam\AppData\Local\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe`
- The AVR core and the necessary libraries are installed (`Documents\Arduino\libraries`).
- There is no host C++ compiler (`g++`). Logic tests on the PC are not possible. Compile checks and bench checks are used.
