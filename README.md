# Arduino-Drone

A quadcopter drone built on the Arduino platform. A handheld controller sends stick and button data to the drone with nRF24L01 radios. An Arduino Mega on the drone reads the sensors and controls the four motors.

**Status:** The flight code (self-level mode, radio failsafe, 250 Hz loop) is written and compiles. The bench checks are not done yet. It has not flown. See [docs/STATUS.md](docs/STATUS.md).

## Repository layout

| Folder | Contents |
|---|---|
| [firmware/controller/](firmware/controller/) | Sketch for the handheld controller |
| [firmware/receiver/](firmware/receiver/) | Sketch for the drone (Arduino Mega) |
| [bench-tests/](bench-tests/) | Small test sketches for each sensor, and ESC calibration |
| [hardware/stl/](hardware/stl/) | 3D-print files for the body, brackets, and covers |
| [hardware/datasheets/](hardware/datasheets/) | nRF24L01+ datasheet |
| [libraries/](libraries/) | Arduino library zips used by the sketches |
| [docs/](docs/) | Project status, design spec, and notes |

## Hardware

- Arduino Mega 2560 (drone)
- Arduino Uno-class board (controller)
- 2 x nRF24L01 radio modules
- Adafruit 10DOF IMU (accelerometer, magnetometer, gyro, barometer)
- HC-SR04 ultrasonic sensor (height near the ground)
- 4 x brushless motors with ESCs
- 1 x servo for the drop arm (drops objects)
- 2 x joysticks and 3 buttons on the controller

## Libraries

Install each zip in [libraries/](libraries/) that the sketches need. In the Arduino IDE, select **Sketch > Include Library > Add .ZIP Library**.

| Zip | Used by |
|---|---|
| `RF24-master.zip` | Controller, receiver |
| `Adafruit_Sensor-master.zip` | Receiver, bench tests |
| `Adafruit_10DOF-master.zip` | `imu-10dof` test only |
| `Adafruit_LSM303DLHC-master.zip` | Receiver, `accel` and `imu-10dof` tests |
| `Adafruit_L3GD20_U-master.zip` | Receiver, `imu-10dof` test |
| `Adafruit_BMP085_Unified-master.zip` | Receiver, `imu-10dof` test |
| `i2cdevlib-master.zip`, `MPU6050.zip` | `mpu6050-dmp` test only |
| `ESC-calibration-master.zip`, `Gy521-Dev-Kit-master.zip`, `IMU.zip`, `RC_ESC-master.zip` | Not used. Kept for reference. |

## Quick start

1. Install the libraries (above).
2. Connect the parts as in [docs/wiring.md](docs/wiring.md).
3. Upload `firmware/controller` (board: Arduino Uno) and `firmware/receiver` (board: Arduino Mega 2560).
4. Do the bench checks in [docs/flying.md](docs/flying.md), with the propellers removed.

Controls (Mode 2): left stick = throttle and yaw, right stick = pitch and roll. The throttle stick goes back to center: center to top = throttle 0 to full. Arm and disarm: both sticks down and inward for 1 s. Button 3 moves the drop arm down and up.

## Safety

WARNING: REMOVE THE PROPELLERS BEFORE YOU DO WORK ON THE DRONE ON THE BENCH. THE MOTORS CAN START WITHOUT A WARNING.

## More information

- [docs/STATUS.md](docs/STATUS.md): where the work stopped and how to start again
- [Flight control design](docs/flight-control-design.md) (includes the task list)
- [Wiring](docs/wiring.md)
- [Bench checks and first flight](docs/flying.md)
- [Radio protocol](docs/protocol.md)
- [ESC calibration](bench-tests/esc-calibration/README.md)

## License

MIT. See [LICENSE](LICENSE).
