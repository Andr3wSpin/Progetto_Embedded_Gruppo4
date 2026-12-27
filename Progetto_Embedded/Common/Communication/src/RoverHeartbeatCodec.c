#include "RoverHeartbeatCodec.h"
#include <limits.h>

_Static_assert(CHAR_BIT == 8, "ICD requires 8-bit bytes");
_Static_assert(sizeof(SupervisorId) == 1, "SupervisorId width changed");
_Static_assert(sizeof(SequenceCounter) == 1, "SequenceCounter width changed");
_Static_assert(sizeof(LamportClock) == 4, "LamportClock width changed");
_Static_assert(sizeof(SystemMode) == 1, "SystemMode width changed");
_Static_assert(sizeof(PeerReportedHealth) == 1, "PeerReportedHealth width changed");
_Static_assert(sizeof(FaultFlags) == 2, "FaultFlags width changed");

#define KNOWN_FAULT_FLAGS (FAULT_SINGLE_BOARD | FAULT_DOUBLE_BOARD | \
    FAULT_SINGLE_ACTUATOR | FAULT_DOUBLE_ACTUATOR | FAULT_ODOMETRY | \
    FAULT_IMU | FAULT_REMOTE_CONTROL | FAULT_MOTOR_STALL | FAULT_THERMAL)

static int validSource(SupervisorId value)
{
    return value == SupervisorId_H7 || value == SupervisorId_G4;
}

static int validMode(SystemMode value)
{
    switch (value) {
    case SystemMode_UNKNOWN: case SystemMode_INITIALIZING:
    case SystemMode_NOMINAL: case SystemMode_DEGRADED:
    case SystemMode_SAFE_STOP: return 1;
    default: return 0;
    }
}

static int validHealth(PeerReportedHealth value)
{
    switch (value) {
    case PeerReportedHealth_UNKNOWN: case PeerReportedHealth_HEALTHY:
    case PeerReportedHealth_DEGRADED: case PeerReportedHealth_FAILED: return 1;
    default: return 0;
    }
}

static int validPayload(const HeartbeatPayload *p)
{
    const uint32_t assessed = (uint32_t)p->assessedFaults;
    const uint32_t suspected = (uint32_t)p->suspectedFaults;
    const uint32_t confirmed = (uint32_t)p->confirmedFaults;
    const uint32_t board = FAULT_SINGLE_BOARD | FAULT_DOUBLE_BOARD;
    const uint32_t actuator = FAULT_SINGLE_ACTUATOR | FAULT_DOUBLE_ACTUATOR;

    return validMode(p->reportedMode) && validHealth(p->reportedHealth)
        && ((assessed | suspected | confirmed) & ~(uint32_t)KNOWN_FAULT_FLAGS) == 0U
        && ((suspected | confirmed) & ~assessed) == 0U
        && (suspected & confirmed) == 0U
        && (confirmed & board) != board
        && (confirmed & actuator) != actuator;
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
        ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

RoverHeartbeatCodecStatus RoverHeartbeat_Encode(
    const RoverHeartbeatMessage *message, uint8_t *bytes, size_t capacity)
{
    if (message == NULL || bytes == NULL) return ROVER_HB_INVALID_ARGUMENT;
    if (capacity < ROVER_HEARTBEAT_MESSAGE_SIZE) return ROVER_HB_INVALID_LENGTH;

    /* Stage fields before writing to caller memory. */
    const RoverHeartbeatMessage m = *message;
    if (!validSource(m.source)) return ROVER_HB_INVALID_SOURCE;
    if (!validPayload(&m.payload)) return ROVER_HB_INVALID_PAYLOAD;

    bytes[0] = ROVER_MESSAGE_HEARTBEAT;
    bytes[1] = (uint8_t)m.source;
    bytes[2] = (uint8_t)m.sequence;
    bytes[3] = ROVER_HEARTBEAT_PAYLOAD_SIZE;
    put32(bytes + 4, (uint32_t)m.lamportClock);
    bytes[8] = (uint8_t)m.payload.reportedMode;
    bytes[9] = (uint8_t)m.payload.reportedHealth;
    put16(bytes + 10, (uint16_t)m.payload.assessedFaults);
    put16(bytes + 12, (uint16_t)m.payload.suspectedFaults);
    put16(bytes + 14, (uint16_t)m.payload.confirmedFaults);
    return ROVER_HB_OK;
}

RoverHeartbeatCodecStatus RoverHeartbeat_Decode(
    const uint8_t *bytes, size_t length, SupervisorId expectedSource,
    RoverHeartbeatMessage *message)
{
    if (message == NULL || bytes == NULL) return ROVER_HB_INVALID_ARGUMENT;
    if (!validSource(expectedSource)) return ROVER_HB_INVALID_ARGUMENT;
    if (length != ROVER_HEARTBEAT_MESSAGE_SIZE) return ROVER_HB_INVALID_LENGTH;
    if (bytes[0] != ROVER_MESSAGE_HEARTBEAT) return ROVER_HB_INVALID_TYPE;
    if (bytes[1] != (uint8_t)expectedSource) return ROVER_HB_INVALID_SOURCE;
    if (bytes[3] != ROVER_HEARTBEAT_PAYLOAD_SIZE) return ROVER_HB_INVALID_LENGTH;

    RoverHeartbeatMessage candidate = {0};
    candidate.source = (SupervisorId)bytes[1];
    candidate.sequence = (SequenceCounter)bytes[2];
    candidate.lamportClock = (LamportClock)get32(bytes + 4);
    candidate.payload.reportedMode = (SystemMode)bytes[8];
    candidate.payload.reportedHealth = (PeerReportedHealth)bytes[9];
    candidate.payload.assessedFaults = (FaultFlags)get16(bytes + 10);
    candidate.payload.suspectedFaults = (FaultFlags)get16(bytes + 12);
    candidate.payload.confirmedFaults = (FaultFlags)get16(bytes + 14);
    if (!validPayload(&candidate.payload)) return ROVER_HB_INVALID_PAYLOAD;

    *message = candidate;
    return ROVER_HB_OK;
}
