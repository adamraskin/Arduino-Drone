# Wiring

The pin numbers are named constants at the top of each sketch. If you change a wire, change the constant.

## Drone (Arduino Mega 2560)

| Function | Mega pin | Notes |
|---|---|---|
| Motor FL (front left) ESC signal | 10 | |
| Motor FR (front right) ESC signal | 7 | |
| Motor RL (rear left) ESC signal | 9 | |
| Motor RR (rear right) ESC signal | 8 | |
| Drop arm servo signal | 6 | |
| Ultrasonic HC-SR04 trigger | 11 | |
| Ultrasonic HC-SR04 echo | 12 | Pin-change interrupt PCINT6. Do not move it to a pin without PCINT. |
| IMU SDA | 20 | Adafruit 10DOF, I2C 400 kHz |
| IMU SCL | 21 | |
| nRF24 CE | 48 | |
| nRF24 CSN | 49 | |
| nRF24 SCK / MOSI / MISO | 52 / 51 / 50 | Mega hardware SPI |
| nRF24 VCC | 3.3 V | Not 5 V. Put a 10 uF capacitor across VCC and GND at the module. |

Connect all grounds together: Mega, ESCs, servo, sensors, radio.

Motor positions are seen from above, with the nose to the front. The default spin directions are FL clockwise, FR counterclockwise, RL counterclockwise, RR clockwise. If your motors turn the other way, change the `MIX_YAW` column in `control.ino` (all four signs), or swap two motor wires on each motor.

## Controller (Arduino Uno-class board)

| Function | Pin | Notes |
|---|---|---|
| Left stick, throttle axis | A0 | Up = more |
| Left stick, yaw axis | A1 | |
| Right stick, pitch axis | A2 | Not wired yet. Set `RIGHT_STICK_WIRED` to 1 when it is. |
| Right stick, roll axis | A3 | Not wired yet |
| Left stick push button | 6 | `INPUT_PULLUP`, pressed = LOW |
| Button 1 | 3 | `INPUT_PULLUP` |
| Button 2 | 4 | `INPUT_PULLUP` |
| Button 3 (drop arm) | 5 | `INPUT_PULLUP` |
| nRF24 CE / CSN | 7 / 8 | |
| nRF24 SCK / MOSI / MISO | 13 / 11 / 12 | Uno hardware SPI |
| nRF24 VCC | 3.3 V | Capacitor as on the drone |

Each button connects its pin to GND when you push it.
