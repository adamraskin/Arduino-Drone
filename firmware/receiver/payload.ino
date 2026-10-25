// Payload: drop arm. Design section 9.4.
// Each press of button 3 changes the position. Works armed or disarmed.

const int DROP_ARM_DOWN = 180;
const int DROP_ARM_UP = 0;
const uint32_t DROP_ARM_DEBOUNCE_MS = 50;

bool dropArmDown = false;

void payloadBegin() {
  dropArm.attach(PIN_DROP_ARM);
  dropArm.write(DROP_ARM_UP);
}

void payloadUpdate() {
  static bool wasPressed = false;
  static uint32_t lastEdgeMs = 0;
  bool pressed = linkGood && (pkt.buttons & BTN_3);
  uint32_t ms = millis();
  if (pressed && !wasPressed && ms - lastEdgeMs >= DROP_ARM_DEBOUNCE_MS) {
    lastEdgeMs = ms;
    dropArmDown = !dropArmDown;
    dropArm.write(dropArmDown ? DROP_ARM_DOWN : DROP_ARM_UP);
  }
  wasPressed = pressed;
}
