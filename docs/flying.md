# Bench Checks and First Flight

WARNING: REMOVE ALL PROPELLERS FOR PART A AND PART B. THE MOTORS CAN START WITHOUT A WARNING.

Do the steps in sequence. Do not go to the next step if a step fails.

## Part A: upload

1. Install the libraries (see the README).
2. Upload `firmware/controller` to the controller board.
3. Upload `firmware/receiver` to the Mega.
4. Open the Serial Monitor for the Mega: 115200 baud, line ending "Newline".
5. Put the drone on a flat surface. Do not move it during start.
6. Make sure that you see `ready, disarmed`. If you see `no L3GD20 gyro found` or `no LSM303 accel found`, check the I2C wires. The drone cannot arm with a sensor fault.

The debug line (5 times each second) shows:

`dis ok t0 p0.3 r-0.2 yr0 h12 lost0 ovr0 max2100`

| Field | Meaning |
|---|---|
| `dis` / `ARM` | Disarmed or armed |
| `ok` / `nolink` / `FS` | Radio link good, no link, failsafe |
| `SENSOR` | Sensor fault |
| `t` | Throttle 0 .. 1000 |
| `p`, `r` | Pitch and roll, degrees |
| `yr` | Yaw rate, degrees per second |
| `h` | Ultrasonic height, cm (-1 = no reading) |
| `lost` | Lost radio packets |
| `ovr` | Loop overruns (must stay 0) |
| `max` | Longest loop work in the last 0.2 s, microseconds (must be less than 4000) |

## Part B: bench checks (propellers removed)

### B1. IMU axis signs

1. Tilt the nose down. `p` must become negative.
2. Tilt the right side down. `r` must become positive.
3. Turn the nose to the right (clockwise, seen from above). `yr` must become positive while it turns.
4. If a sign or an axis is wrong, change `ACC_MAP` (for `p` and `r` at rest) and `GYRO_MAP` (for the rates) at the top of `imu.ino`. Each line is `{sensor axis, sign}` for forward, left and up. Upload again and repeat B1.
5. Check the filter: tilt the drone, hold it, and look at `p` or `r`. The value must follow the tilt quickly and stay stable. If the value moves fast but then slowly returns to a different value, the gyro map and the accel map do not agree.

You can paste the Serial Monitor output to Claude. Do tests 1-3, one at a time.

### B2. Controller signs

1. Open the Serial Monitor for the controller (115200 baud).
2. Push the left stick up. `t` must become positive. Push it right. `y` must become positive.
3. If a sign is wrong, change `INVERT_THROTTLE` or `INVERT_YAW` in `controller.ino`.
4. When the right stick is wired: set `RIGHT_STICK_WIRED` to 1. Forward = `p` positive, right = `r` positive.

### B3. Arm and disarm

1. Arm: left stick down and right, held for 1 s. (When the right stick is wired: right stick down and left at the same time.)
2. Make sure that you see `ARMED`, and that all motors turn slowly (idle).
3. Tilt the drone more than 10 degrees and try to arm. You must see `arm refused: drone not level`.
4. Disarm with the same stick command. The motors must stop.

### B4. Failsafe

1. Arm. Push the throttle a little.
2. Switch off the controller.
3. Make sure that you see `FAILSAFE: link lost`, that the motors slow down, and that the drone disarms after 3 s.
4. Hold the drone with the ultrasonic sensor less than 20 cm from the table and do steps 1-2 again. The drone must disarm immediately.

### B5. Motor order and spin direction

1. Arm. Push the throttle a little.
2. Tilt the nose down by hand. The two front motors (FL, FR) must speed up.
3. Tilt the right side down. The two right motors (FR, RR) must speed up.
4. Look at the spin of each motor. Make sure that FL and RR turn clockwise, and FR and RL turn counterclockwise (seen from above). If all four are opposite, change the signs of `MIX_YAW` in `control.ino`.
5. If a wrong motor speeds up, the motor wires or the pin constants are wrong. See `docs/wiring.md`.

### B6. Drop arm

1. Push button 3 one time. The arm moves down.
2. Push it again. The arm moves up.

### B7. Loop time

1. Arm and move the sticks for 1 minute.
2. `ovr` must stay 0, and `max` must stay less than 4000.

## Part C: first hover

Do this outside, in an open area, with nobody near the drone.

1. Install the propellers. Check the direction of each propeller against the motor spin.
2. Start with the gains in `control.ino` (`kp 1.0`, `ki 0`, `kd 0.3`, `ykp 1.0`). Keep a USB cable or a Bluetooth serial link ready, if you can, for the tuning commands.
3. Arm. Increase the throttle slowly until the drone is light on its feet. Do not take off yet.
4. If the drone tips over on one side at low throttle, disarm. Do the B5 checks again.
5. Increase `kp` in small steps (for example 0.5) until the drone stays level near the ground. If it starts to shake fast, decrease `kp` by one step and increase `kd` a little.
6. Add a little `ki` (for example 0.5) if the drone slowly drifts to one side.
7. Write the good values into `control.ino`. The tuning commands do not save them.

Tuning commands (Serial Monitor, Newline): `kp 2.5`, `ki 0.5`, `kd 0.4`, `ykp 1.5`, `yki 0`, `gains`.
