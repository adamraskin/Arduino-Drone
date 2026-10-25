// Hand controller (Arduino Uno-class board).
// Design: docs/flight-control-design.md section 4. Protocol: docs/protocol.md.
// Sends one ControlPacket every 20 ms (50 Hz).

#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

#define DEBUG_PRINT 1  // 0 = no debug text. The code is not compiled.

// Set to 1 when the right stick is wired to A2 (pitch) and A3 (roll).
// While it is 0, the controller sends pitch and roll 0 and sets the
// BTN_NO_RIGHT_STICK bit. The drone then arms with the left stick only.
#define RIGHT_STICK_WIRED 0

// ---------------------------------------------------------------------------
// Pins
// ---------------------------------------------------------------------------
const uint8_t PIN_RADIO_CE  = 7;
const uint8_t PIN_RADIO_CSN = 8;
const uint8_t PIN_THROTTLE  = A0;  // Left stick
const uint8_t PIN_YAW       = A1;  // Left stick
const uint8_t PIN_PITCH     = A2;  // Right stick
const uint8_t PIN_ROLL      = A3;  // Right stick
const uint8_t PIN_STICK_BTN = 6;   // Left stick push
const uint8_t PIN_BTN_1     = 3;
const uint8_t PIN_BTN_2     = 4;
const uint8_t PIN_BTN_3     = 5;   // Drop arm

// Invert flags. Set them so that: throttle up = +, yaw right = +,
// pitch forward = +, roll right = +. The bench check in docs/flying.md sets them.
const bool INVERT_THROTTLE = false;
const bool INVERT_YAW      = false;
const bool INVERT_PITCH    = false;
const bool INVERT_ROLL     = false;

const int16_t DEADBAND = 20;
const uint32_t SEND_INTERVAL_MS = 20;

// ---------------------------------------------------------------------------
// Radio protocol. Keep this block the same as in receiver.ino.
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

RF24 radio(PIN_RADIO_CE, PIN_RADIO_CSN);
ControlPacket pkt;
int centerThrottle, centerYaw, centerPitch, centerRoll;

// Mean of 32 reads. Used for the center values at start.
int readCenter(uint8_t pin) {
  long sum = 0;
  for (uint8_t i = 0; i < 32; i++) sum += analogRead(pin);
  return sum / 32;
}

// Scales one axis to -500 .. +500 around its center, with a deadband.
int16_t readAxis(uint8_t pin, int center, bool invert) {
  int raw = analogRead(pin);
  long v;
  if (raw >= center) v = (long)(raw - center) * 500 / max(1, 1023 - center);
  else               v = (long)(raw - center) * 500 / max(1, center);
  v = constrain(v, -500, 500);
  if (abs(v) < DEADBAND) v = 0;
  return invert ? -v : v;
}

void setup() {
#if DEBUG_PRINT
  Serial.begin(115200);
#endif
  pinMode(PIN_STICK_BTN, INPUT_PULLUP);
  pinMode(PIN_BTN_1, INPUT_PULLUP);
  pinMode(PIN_BTN_2, INPUT_PULLUP);
  pinMode(PIN_BTN_3, INPUT_PULLUP);

  // Do not touch the sticks during start. Their positions now are the centers.
  centerThrottle = readCenter(PIN_THROTTLE);
  centerYaw      = readCenter(PIN_YAW);
#if RIGHT_STICK_WIRED
  centerPitch    = readCenter(PIN_PITCH);
  centerRoll     = readCenter(PIN_ROLL);
#endif

  if (!radio.begin()) {
#if DEBUG_PRINT
    Serial.println(F("radio: no nRF24 found. Check the wiring."));
#endif
  }
  radio.setPALevel(RF24_PA_MIN);
  radio.setPayloadSize(sizeof(ControlPacket));
  radio.setAutoAck(false);  // Must agree with the receiver.
  radio.openWritingPipe(RADIO_ADDRESS);
  radio.stopListening();

  pkt.version = PROTOCOL_VERSION;
  pkt.seq = 0;
#if DEBUG_PRINT
  Serial.println(F("ready"));
#endif
}

void loop() {
  static uint32_t lastSendMs = 0;
  uint32_t ms = millis();
  if (ms - lastSendMs < SEND_INTERVAL_MS) return;
  lastSendMs = ms;

  pkt.throttle = readAxis(PIN_THROTTLE, centerThrottle, INVERT_THROTTLE);
  pkt.yaw      = readAxis(PIN_YAW, centerYaw, INVERT_YAW);
#if RIGHT_STICK_WIRED
  pkt.pitch    = readAxis(PIN_PITCH, centerPitch, INVERT_PITCH);
  pkt.roll     = readAxis(PIN_ROLL, centerRoll, INVERT_ROLL);
  uint8_t b = 0;
#else
  pkt.pitch = 0;
  pkt.roll = 0;
  uint8_t b = BTN_NO_RIGHT_STICK;
#endif
  // A pressed button reads LOW.
  if (digitalRead(PIN_STICK_BTN) == LOW) b |= BTN_STICK;
  if (digitalRead(PIN_BTN_1) == LOW) b |= BTN_1;
  if (digitalRead(PIN_BTN_2) == LOW) b |= BTN_2;
  if (digitalRead(PIN_BTN_3) == LOW) b |= BTN_3;
  pkt.buttons = b;

  radio.write(&pkt, sizeof(pkt));
  pkt.seq++;

#if DEBUG_PRINT
  static uint32_t lastPrintMs = 0;
  if (ms - lastPrintMs >= 500) {  // 2 Hz maximum.
    lastPrintMs = ms;
    Serial.print(F("t")); Serial.print(pkt.throttle);
    Serial.print(F(" y")); Serial.print(pkt.yaw);
    Serial.print(F(" p")); Serial.print(pkt.pitch);
    Serial.print(F(" r")); Serial.print(pkt.roll);
    Serial.print(F(" b")); Serial.println(pkt.buttons, BIN);
  }
#endif
}
