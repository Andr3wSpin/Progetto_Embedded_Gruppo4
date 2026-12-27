#ifndef ROVER_HEARTBEAT_CODEC_H
#define ROVER_HEARTBEAT_CODEC_H

#include <stddef.h>
#include <stdint.h>
#include "HeartbeatPayload.h"
#include "SupervisorId.h"
#include "SequenceCounter.h"
#include "LamportClock.h"

/* ICD01: logical UART message, before any transport framing. */
enum {
    ROVER_MESSAGE_HEARTBEAT = 0x01,
    ROVER_HEARTBEAT_HEADER_SIZE = 8,
    ROVER_HEARTBEAT_PAYLOAD_SIZE = 8,
    ROVER_HEARTBEAT_MESSAGE_SIZE = 16
};

typedef struct {
    SupervisorId source;
    SequenceCounter sequence;
    LamportClock lamportClock;
    HeartbeatPayload payload;
} RoverHeartbeatMessage;

typedef enum {
    ROVER_HB_OK = 0,
    ROVER_HB_INVALID_ARGUMENT,
    ROVER_HB_INVALID_LENGTH,
    ROVER_HB_INVALID_TYPE,
    ROVER_HB_INVALID_SOURCE,
    ROVER_HB_INVALID_PAYLOAD
} RoverHeartbeatCodecStatus;

/* On failure no output is modified. On success writes exactly 16 bytes.
 * Capacity may exceed 16; trailing bytes are left untouched. */
RoverHeartbeatCodecStatus RoverHeartbeat_Encode(
    const RoverHeartbeatMessage *message, uint8_t *bytes, size_t capacity);

/* Precisely one complete logical message must be supplied.
 * expectedSource must be configured to H7 or G4 (the remote board).
 * Success is structural/semantic validation, NOT sequence acceptance,
 * integrity verification, authentication or permission to actuate. */
RoverHeartbeatCodecStatus RoverHeartbeat_Decode(
    const uint8_t *bytes, size_t length, SupervisorId expectedSource,
    RoverHeartbeatMessage *message);

#endif
