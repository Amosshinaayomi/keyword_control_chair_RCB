// communications.h
#pragma once

#include "comm_protocol.h"

#define commSerial Serial2

// ---- Checksum ----
inline byte compute_checksum(byte* data, int len) {
    byte sum = 0;
    for (int i = 0; i < len; i++) sum ^= data[i];
    return sum;
}

// ---- Sending a simple 1-byte payload command ----
inline void sendSimplePacket(uint8_t type, uint8_t payload) {
    uint8_t packet[5]; // 3 header + 1 payload + 1 checksum
    packet[0] = PKT_START_BYTE;
    packet[1] = type;
    packet[2] = 1;            // payload length = 1
    packet[3] = payload;
    packet[4] = compute_checksum(packet, 4);
    commSerial.write(packet, 5);
}

// ---- S3 -> F4: send AI inference result ----
inline void sendAICommand(uint8_t aiCmd) {
    sendSimplePacket(PKT_TYPE_AI_CMD, aiCmd);
}

// ---- F4 -> S3: send obstacle detected (side) ----
inline void sendObstacle(uint8_t obstacleSide) {
    sendSimplePacket(PKT_TYPE_OBSTACLE, obstacleSide);
}