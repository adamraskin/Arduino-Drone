// Altitude sensors (read only in this work) and the magnetometer.
//   Ultrasonic HC-SR04: 20 Hz. A pin-change interrupt measures the echo.
//   Magnetometer: 10 Hz, heading for debug only.
//   Barometer BMP180: 2 Hz, disarmed only. Its read blocks for about 30 ms.

const float    US_CM_PER_US = 0.0343f / 2;  // Speed of sound, out and back.
const uint32_t US_MAX_ECHO_US = 25000;      // About 4 m. Longer = no echo.
const uint32_t US_VALID_MS = 200;           // A reading older than this is not used.

Adafruit_LSM303_Mag_Unified magLib(30302);
Adafruit_BMP085_Unified     bmpLib(18001);
bool baroOk = false, magOk = false;

// Pin 12 is PB6. PCINT0_vect serves all of port B, but only PCINT6 is enabled.
ISR(PCINT0_vect) {
  uint32_t t = micros();
  if (PINB & _BV(PB6)) {
    usEchoStart = t;
  } else {
    usEchoWidth = t - usEchoStart;
    usEchoNew = true;
  }
}

void altitudeBegin() {
  pinMode(PIN_US_TRIG, OUTPUT);
  digitalWrite(PIN_US_TRIG, LOW);
  pinMode(PIN_US_ECHO, INPUT);
  PCMSK0 |= _BV(PCINT6);
  PCICR  |= _BV(PCIE0);

  magOk = magLib.begin();
  if (!magOk) Serial.println(F("alt: no LSM303 mag found"));
  baroOk = bmpLib.begin();
  if (!baroOk) Serial.println(F("alt: no BMP180 found"));
}

// Returns true if this call did a blocking read (the barometer).
bool altitudeUpdate() {
  uint32_t ms = millis();

  // Ultrasonic result from the interrupt.
  if (usEchoNew) {
    noInterrupts();
    uint32_t w = usEchoWidth;
    usEchoNew = false;
    interrupts();
    if (w < US_MAX_ECHO_US) {
      usHeightCm = w * US_CM_PER_US;
      usHeightMs = ms;
    }
  }
  if (ms - usHeightMs > US_VALID_MS) usHeightCm = -1;

  // Ultrasonic trigger, 20 Hz.
  static uint32_t lastTrigMs = 0;
  if (ms - lastTrigMs >= 50) {
    lastTrigMs = ms;
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_US_TRIG, LOW);
  }

  // Magnetometer, 10 Hz. getEvent() returns false if no new data is ready.
  static uint32_t lastMagMs = 0;
  if (magOk && ms - lastMagMs >= 100) {
    lastMagMs = ms;
    sensors_event_t e;
    if (magLib.getEvent(&e)) {
      float h = degrees(atan2(e.magnetic.y, e.magnetic.x));
      headingDeg = h < 0 ? h + 360 : h;
    }
  }

  // Barometer, 2 Hz, disarmed only.
  static uint32_t lastBaroMs = 0;
  if (baroOk && !armed && ms - lastBaroMs >= 500) {
    lastBaroMs = ms;
    sensors_event_t e;
    bmpLib.getEvent(&e);
    if (e.pressure) {
      float tempC;
      bmpLib.getTemperature(&tempC);
      baroAltM = bmpLib.pressureToAltitude(SENSORS_PRESSURE_SEALEVELHPA, e.pressure, tempC);
    }
    return true;
  }
  return false;
}

// True if the ultrasonic gives a recent height below the limit.
bool usBelowCm(float limitCm) {
  return usHeightCm >= 0 && usHeightCm < limitCm;
}
