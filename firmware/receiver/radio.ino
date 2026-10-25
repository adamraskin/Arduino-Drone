// Radio: packet receive and link state. Protocol: docs/protocol.md.

const uint32_t LINK_TIMEOUT_MS = 250;

void radioBegin() {
  if (!radio.begin()) {
    Serial.println(F("radio: no nRF24 found. Check the wiring."));
  }
  radio.setPALevel(RF24_PA_MIN);
  radio.setPayloadSize(sizeof(ControlPacket));
  // No auto-ack. The controller sends at 50 Hz and the newest packet is
  // the only one we use. Without acks, the controller write does not block.
  radio.setAutoAck(false);
  radio.openReadingPipe(0, RADIO_ADDRESS);
  radio.startListening();
}

// Reads all packets that are available. Keeps only the newest good packet.
void radioUpdate() {
  ControlPacket in;
  while (radio.available()) {
    radio.read(&in, sizeof(in));
    if (in.version != PROTOCOL_VERSION) continue;
    if (havePacket) {
      uint8_t gap = (uint8_t)(in.seq - pkt.seq);
      if (gap > 1) packetsLost += gap - 1;
    }
    pkt = in;
    havePacket = true;
    lastPacketMs = millis();
  }
  linkGood = havePacket && (millis() - lastPacketMs < LINK_TIMEOUT_MS);
}
