// Safety: arming, disarming, failsafe. Design sections 5 and 6.

const int16_t  ARM_STICK_LIMIT = 400;     // Stick value for the arm command.
const uint32_t ARM_HOLD_MS = 1000;
const float    ARM_MAX_TILT_DEG = 10;
const uint32_t FAILSAFE_RAMP_MS = 3000;   // Throttle to 0 in this time.
const float    FAILSAFE_GROUND_CM = 20;   // Disarm now below this height.

// True while both sticks are down and inward.
// If the controller has no right stick, the left stick alone is the command.
bool armCommandHeld() {
  if (!linkGood) return false;
  bool left = pkt.throttle < -ARM_STICK_LIMIT && pkt.yaw > ARM_STICK_LIMIT;
  if (pkt.buttons & BTN_NO_RIGHT_STICK) return left;
  bool right = pkt.pitch < -ARM_STICK_LIMIT && pkt.roll < -ARM_STICK_LIMIT;
  return left && right;
}

// Pilot throttle: stick center to top = 0 .. 1000. Below center = 0.
int pilotThrottle() {
  if (pkt.throttle <= 0) return 0;
  return constrain((long)pkt.throttle * 1000 / 500, 0, 1000);
}

void disarm(const __FlashStringHelper *why) {
  if (armed) {
    Serial.print(F("DISARM: "));
    Serial.println(why);
  }
  armed = false;
  failsafe = false;
  throttleCmd = 0;
}

void safetyUpdate() {
  static uint32_t cmdStartMs = 0;
  static bool cmdLatched = false;     // Release the sticks before the next command.
  static uint32_t fsStartMs = 0;
  static int fsStartThrottle = 0;
  uint32_t ms = millis();

  // A sensor fault stops all control.
  if (sensorFault) {
    disarm(F("sensor fault"));
    return;
  }

  // Arm and disarm command.
  bool held = armCommandHeld();
  if (!held) {
    cmdLatched = false;
    cmdStartMs = ms;
  } else if (!cmdLatched && ms - cmdStartMs >= ARM_HOLD_MS) {
    cmdLatched = true;
    if (armed) {
      disarm(F("stick command"));
    } else if (fabs(pitchDeg) < ARM_MAX_TILT_DEG && fabs(rollDeg) < ARM_MAX_TILT_DEG) {
      armed = true;
      failsafe = false;
      resetIntegrals();
      Serial.println(F("ARMED"));
    } else {
      Serial.println(F("arm refused: drone not level"));
    }
  }

  if (!armed) {
    throttleCmd = 0;
    return;
  }

  // Failsafe.
  if (!linkGood) {
    if (!failsafe) {
      failsafe = true;
      fsStartMs = ms;
      fsStartThrottle = throttleCmd;
      Serial.println(F("FAILSAFE: link lost"));
    }
    if (usBelowCm(FAILSAFE_GROUND_CM)) {
      disarm(F("failsafe, near the ground"));
      return;
    }
    uint32_t t = ms - fsStartMs;
    if (t >= FAILSAFE_RAMP_MS) {
      disarm(F("failsafe ramp done"));
      return;
    }
    throttleCmd = fsStartThrottle - (long)fsStartThrottle * t / FAILSAFE_RAMP_MS;
    return;
  }

  // Link is good. Give control back to the pilot immediately.
  failsafe = false;
  throttleCmd = pilotThrottle();
}
