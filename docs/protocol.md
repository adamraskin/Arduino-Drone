# Radio Protocol

The controller sends one packet every 20 ms (50 Hz) on an nRF24L01. The drone uses only the newest packet. The design is in [flight-control-design.md](flight-control-design.md), section 4.

## Radio settings

These settings must be the same on both boards.

| Setting | Value |
|---|---|
| Address | `"00001"` (pipe 0 on the drone) |
| Payload size | `sizeof(ControlPacket)` = 10 bytes |
| Auto-ack | Off |
| Power level | `RF24_PA_MIN` |
| Data rate, channel | Library defaults (1 Mbps, channel 76) |

## Packet

```cpp
struct __attribute__((packed)) ControlPacket {
  uint8_t version;   // PROTOCOL_VERSION (now 1)
  uint8_t seq;       // +1 for each packet, wraps at 255
  int16_t throttle;  // -500 .. +500, center 0, up = +
  int16_t yaw;       // -500 .. +500, right = +
  int16_t pitch;     // -500 .. +500, forward = +
  int16_t roll;      // -500 .. +500, right = +
  uint8_t buttons;   // bit flags, 1 = pressed
};
```

| `buttons` bit | Meaning |
|---|---|
| 0 | Left stick push (pin 6) |
| 1 | Button 1 (pin 3) |
| 2 | Button 2 (pin 4) |
| 3 | Button 3 (pin 5): drop arm |
| 7 | The controller has no right stick. Pitch and roll are 0. The left stick alone is the arm command. |

The stick values have a deadband of 20 around the center. Inside the deadband, the value is 0.

## Receiver rules

1. Read all packets that are available. Keep only the newest.
2. Discard a packet if `version` is not `PROTOCOL_VERSION`.
3. A gap in `seq` counts as lost packets (debug output `lost`).
4. The link is lost when no good packet arrives for 250 ms. Then the failsafe starts (design section 6).

## Change the packet

1. Change the struct in `firmware/controller/controller.ino` and in `firmware/receiver/receiver.ino`. The two copies must be the same.
2. Increase `PROTOCOL_VERSION` in both sketches.
3. Upload both sketches. A drone with the old version discards the new packets, so it stays disarmed or goes to failsafe.
