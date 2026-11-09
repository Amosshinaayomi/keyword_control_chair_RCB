// comm_protocol.h
#pragma once

#include <stdint.h>

// Packet framing constants
#define PKT_START_BYTE      0xAA

// Packet types (only the ones we need)
#define PKT_TYPE_AI_CMD     0x10   // S3 -> F4: AI inference command
#define PKT_TYPE_OBSTACLE   0x11   // F4 -> S3: obstacle detected

// AI Commands (payload for PKT_TYPE_AI_CMD)
#define AI_CMD_FORWARD      0x01
#define AI_CMD_BACKWARD     0x02
#define AI_CMD_START        0x03
#define AI_CMD_STOP         0x04
#define AI_CMD_TURN_LEFT    0x05
#define AI_CMD_TURN_RIGHT   0x06

// Obstacle Sides (payload for PKT_TYPE_OBSTACLE)
#define OBSTACLE_FRONT      0x01
#define OBSTACLE_LEFT       0x02
#define OBSTACLE_RIGHT      0x03
#define OBSTACLE_BACK       0x04

// State machine states for receiving packets
enum commState {
    WAIT_START,
    WAIT_TYPE,
    WAIT_LEN,
    WAIT_PAYLOAD,
    WAIT_CHECKSUM
};