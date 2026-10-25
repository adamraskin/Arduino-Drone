// Control: targets, PIDs, motor mixer, writeMotors(). Design section 9.

// ---------------------------------------------------------------------------
// Motor mixer, X frame. Spin directions: FL clockwise, FR counterclockwise,
// RL counterclockwise, RR clockwise. If a bench check shows other directions,
// change the yaw column. Motor order: FL, FR, RL, RR.
// ---------------------------------------------------------------------------
const int8_t MIX_PITCH[4] = { +1, +1, -1, -1 };
const int8_t MIX_ROLL[4]  = { +1, -1, +1, -1 };
const int8_t MIX_YAW[4]   = { -1, +1, +1, -1 };

const int PULSE_OFF  = 1000;  // Disarmed.
const int PULSE_IDLE = 1100;  // Armed, throttle 0. The propellers turn.
const int PULSE_BASE_MAX = 1800;
const int PULSE_MAX  = 2000;

const float MAX_TILT_DEG = 20;     // From docs/notes.md.
const float MAX_YAW_DPS = 120;
const float PID_OUT_LIMIT = 200;   // Microseconds.
const float I_LIMIT = 100;         // Microseconds.

// Gains. Start low. docs/flying.md gives the tuning procedure.
// The serial tuning commands change these values until power off.
float kp = 1.0, ki = 0.0, kd = 0.3;   // Pitch and roll (angle mode).
float ykp = 1.0, yki = 0.0;           // Yaw (rate mode).

float iPitch = 0, iRoll = 0, iYaw = 0;
int motorUs[4] = { PULSE_OFF, PULSE_OFF, PULSE_OFF, PULSE_OFF };

void resetIntegrals() {
  iPitch = iRoll = iYaw = 0;
}

// The only function that writes the ESC pulses. A change to fast PWM
// changes only this function.
void writeMotors(const int us[4]) {
  motorFL.writeMicroseconds(us[0]);
  motorFR.writeMicroseconds(us[1]);
  motorRL.writeMicroseconds(us[2]);
  motorRR.writeMicroseconds(us[3]);
}

void writeMotorsOff() {
  for (uint8_t i = 0; i < 4; i++) motorUs[i] = PULSE_OFF;
  writeMotors(motorUs);
}

float anglePid(float target, float angle, float rate, float &iTerm) {
  float error = target - angle;
  iTerm = constrain(iTerm + ki * error * dtSec, -I_LIMIT, I_LIMIT);
  return constrain(kp * error + iTerm - kd * rate, -PID_OUT_LIMIT, PID_OUT_LIMIT);
}

void controlUpdate() {
  if (!armed) {
    resetIntegrals();
    writeMotorsOff();
    return;
  }

  // Throttle 0: all motors at idle, no PID. Then the drone does not push
  // against the ground before take-off.
  if (throttleCmd <= 0) {
    resetIntegrals();
    for (uint8_t i = 0; i < 4; i++) motorUs[i] = PULSE_IDLE;
    writeMotors(motorUs);
    return;
  }

  // Targets. In failsafe (no link) the targets are level and no yaw.
  float tPitch = 0, tRoll = 0, tYaw = 0;
  if (linkGood) {
    tPitch = -pkt.pitch / 500.0f * MAX_TILT_DEG;  // Stick forward = nose down.
    tRoll  =  pkt.roll  / 500.0f * MAX_TILT_DEG;
    tYaw   =  pkt.yaw   / 500.0f * MAX_YAW_DPS;
  }

  float outPitch = anglePid(tPitch, pitchDeg, pitchRate, iPitch);
  float outRoll  = anglePid(tRoll, rollDeg, rollRate, iRoll);
  float yawError = tYaw - yawRate;
  iYaw = constrain(iYaw + yki * yawError * dtSec, -I_LIMIT, I_LIMIT);
  float outYaw = constrain(ykp * yawError + iYaw, -PID_OUT_LIMIT, PID_OUT_LIMIT);

  int base = map(throttleCmd, 0, 1000, PULSE_IDLE, PULSE_BASE_MAX);
  for (uint8_t i = 0; i < 4; i++) {
    float m = base + MIX_PITCH[i] * outPitch + MIX_ROLL[i] * outRoll + MIX_YAW[i] * outYaw;
    motorUs[i] = constrain((int)m, PULSE_IDLE, PULSE_MAX);
  }
  writeMotors(motorUs);
}

#if SERIAL_TUNING
// Commands: kp, ki, kd, ykp, yki <value>; gains. Newline line ending.
void printGains() {
  Serial.print(F("kp ")); Serial.print(kp, 4);
  Serial.print(F(" ki ")); Serial.print(ki, 4);
  Serial.print(F(" kd ")); Serial.print(kd, 4);
  Serial.print(F(" ykp ")); Serial.print(ykp, 4);
  Serial.print(F(" yki ")); Serial.println(yki, 4);
}

void tuningUpdate() {
  static char line[24];
  static uint8_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (len < sizeof(line) - 1) line[len++] = c;
      continue;
    }
    line[len] = 0;
    len = 0;
    char *space = strchr(line, ' ');
    float v = space ? atof(space + 1) : 0;
    if (space) *space = 0;
    if (!strcmp(line, "kp") && space) kp = v;
    else if (!strcmp(line, "ki") && space) ki = v;
    else if (!strcmp(line, "kd") && space) kd = v;
    else if (!strcmp(line, "ykp") && space) ykp = v;
    else if (!strcmp(line, "yki") && space) yki = v;
    else if (strcmp(line, "gains")) { Serial.println(F("unknown command")); continue; }
    printGains();
  }
}
#endif
