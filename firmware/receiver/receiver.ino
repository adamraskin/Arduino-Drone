// Drone flight controller (Arduino Mega 2560).
// Design: docs/flight-control-design.md. Wiring: docs/wiring.md.
//
// The Arduino IDE joins all .ino tabs in this folder into one sketch.
// This tab comes first. It holds the switches, pins, shared types and
// shared state, so that the other tabs can use them.
//
// Tabs:
//   receiver.ino  switches, pins, setup(), loop timing
//   altitude.ino  ultrasonic (interrupt), barometer, magnetometer
//   control.ino   targets, PIDs, mixer, writeMotors()
//   imu.ino       sensor read, gyro offset, axis mapping, filter
//   payload.ino   drop arm
//   radio.ino     packet receive, link state
//   safety.ino    arming, failsafe

#include <Servo.h>
#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_LSM303_U.h>
#include <Adafruit_BMP085_U.h>
#include <Adafruit_L3GD20_U.h>

// ---------------------------------------------------------------------------
// Compile-time switches. Set a switch to 0 to remove that code.
// ---------------------------------------------------------------------------
#define DEBUG_PRINT   1  // 0 = no debug text. The code is not compiled.
#define SERIAL_TUNING 1  // 0 = no tuning commands. The code is not compiled.

// ---------------------------------------------------------------------------
// Pins
// ---------------------------------------------------------------------------
const uint8_t PIN_RADIO_CE  = 48;
const uint8_t PIN_RADIO_CSN = 49;
const uint8_t PIN_MOTOR_FL  = 10;
const uint8_t PIN_MOTOR_FR  = 7;
const uint8_t PIN_MOTOR_RL  = 9;
const uint8_t PIN_MOTOR_RR  = 8;
const uint8_t PIN_DROP_ARM  = 6;
const uint8_t PIN_US_TRIG   = 11;
const uint8_t PIN_US_ECHO   = 12;  // PB6, pin-change interrupt PCINT6.

// ---------------------------------------------------------------------------
// Radio protocol. Keep this block the same as in controller.ino.
// If you change the struct, increase PROTOCOL_VERSION in both sketches.
// ---------------------------------------------------------------------------
const uint8_t PROTOCOL_VERSION = 1;
const byte RADIO_ADDRESS[6] = "00001";

struct __attribute__((packed)) ControlPacket {
  uint8_t version;   // PROTOCOL_VERSION. The receiver discards other values.
  uint8_t seq;       // Increases by 1 for each packet.
  int16_t throttle;  // Raw stick, -500 .. +500. Center = 0. Up = +.
  int16_t yaw;       // -500 .. +500. Right = +.
  int16_t pitch;     // -500 .. +500. Forward (up) = +.
  int16_t roll;      // -500 .. +500. Right = +.
  uint8_t buttons;   // Bit 0 = stick push, bit 1..3 = button 1..3. 1 = pressed.
                     // Bit 7 = the controller has no right stick (see BTN_NO_RIGHT_STICK).
};

const uint8_t BTN_STICK          = 0x01;
const uint8_t BTN_1              = 0x02;
const uint8_t BTN_2              = 0x04;
const uint8_t BTN_3              = 0x08;
const uint8_t BTN_NO_RIGHT_STICK = 0x80;

// One drone axis takes one sensor axis (0 = X, 1 = Y, 2 = Z) and a sign.
// The maps are in imu.ino.
struct AxisMap { uint8_t axis; int8_t sign; };

// ---------------------------------------------------------------------------
// Loop timing
// ---------------------------------------------------------------------------
const uint32_t LOOP_US = 4000;  // 250 Hz

// ---------------------------------------------------------------------------
// Shared state
// ---------------------------------------------------------------------------
RF24 radio(PIN_RADIO_CE, PIN_RADIO_CSN);

ControlPacket pkt;            // Newest good packet.
bool          havePacket = false;
uint32_t      lastPacketMs = 0;
bool          linkGood = false;
uint16_t      packetsLost = 0;  // Counted from gaps in seq.

// Attitude in drone axes. See imu.ino for the sign conventions.
float pitchDeg = 0, rollDeg = 0;            // Angles, degrees.
float pitchRate = 0, rollRate = 0, yawRate = 0;  // Degrees per second.
bool  sensorFault = false;                  // Gyro or accel does not answer.

// Flight state.
bool  armed = false;
bool  failsafe = false;
int   throttleCmd = 0;      // 0 .. 1000, after the failsafe ramp.
float dtSec = LOOP_US / 1e6;

// Altitude (read only in this work).
volatile uint32_t usEchoStart = 0;
volatile uint32_t usEchoWidth = 0;
volatile bool     usEchoNew = false;
float    usHeightCm = -1;   // -1 = no valid reading.
uint32_t usHeightMs = 0;    // Time of the last valid reading.
float    baroAltM = 0;
float    headingDeg = 0;

// Debug.
uint16_t overruns = 0;
uint32_t maxCycleUs = 0;

Servo motorFL, motorFR, motorRL, motorRR;
Servo dropArm;

// ---------------------------------------------------------------------------
// setup() and loop()
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  // Motors first, so that the ESCs see the minimum pulse immediately.
  motorFL.attach(PIN_MOTOR_FL);
  motorFR.attach(PIN_MOTOR_FR);
  motorRL.attach(PIN_MOTOR_RL);
  motorRR.attach(PIN_MOTOR_RR);
  writeMotorsOff();

  payloadBegin();
  radioBegin();
  imuBegin();        // Starts the accel and the gyro.
  altitudeBegin();   // Starts the baro, the mag and the ultrasonic.
  i2cConfigure();    // 400 kHz, bus timeout, fast data rates.
  imuCalibrate();    // Keep the drone still for 2 s (gyro offset).

  Serial.println(F("ready, disarmed"));
}

void loop() {
  static uint32_t lastCycleUs = micros();
  static bool firstCycle = true;

  // Wait for the start of the next cycle. Do not use delay().
  uint32_t now = micros();
  while ((uint32_t)(now - lastCycleUs) < LOOP_US) {
    now = micros();
  }
  uint32_t elapsed = now - lastCycleUs;
  lastCycleUs = now;
  // Use the measured cycle time. Limit it, so that one long cycle
  // (for example a barometer read) does not make a large filter step.
  dtSec = firstCycle ? LOOP_US / 1e6 : min(elapsed, 3UL * LOOP_US) / 1e6;
  firstCycle = false;

  // Fast tasks.
  radioUpdate();
  imuUpdate();
  safetyUpdate();
  payloadUpdate();
  controlUpdate();

  // Slow tasks. Each task returns true if it did a blocking read.
  bool slowBlocking = altitudeUpdate();

#if SERIAL_TUNING
  tuningUpdate();
#endif
#if DEBUG_PRINT
  debugUpdate();
#endif

  uint32_t workUs = micros() - now;
  if (workUs > maxCycleUs) maxCycleUs = workUs;
  // The barometer read blocks for about 30 ms. It runs only when disarmed,
  // so do not count it as an overrun.
  if (workUs > LOOP_US && !slowBlocking) overruns++;
}

#if DEBUG_PRINT
// One short line at 5 Hz.
void debugUpdate() {
  static uint32_t lastMs = 0;
  uint32_t ms = millis();
  if (ms - lastMs < 200) return;
  lastMs = ms;
  Serial.print(armed ? F("ARM ") : F("dis "));
  Serial.print(failsafe ? F("FS ") : (linkGood ? F("ok ") : F("nolink ")));
  if (sensorFault) Serial.print(F("SENSOR "));
  Serial.print(F("t")); Serial.print(throttleCmd);
  Serial.print(F(" p")); Serial.print(pitchDeg, 1);
  Serial.print(F(" r")); Serial.print(rollDeg, 1);
  Serial.print(F(" yr")); Serial.print(yawRate, 0);
  Serial.print(F(" h")); Serial.print(usHeightCm, 0);
  Serial.print(F(" lost")); Serial.print(packetsLost);
  Serial.print(F(" ovr")); Serial.print(overruns);
  Serial.print(F(" max")); Serial.println(maxCycleUs);
  maxCycleUs = 0;
}
#endif
