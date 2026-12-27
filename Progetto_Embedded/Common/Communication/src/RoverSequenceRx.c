#include "RoverSequenceRx.h"
#include <limits.h>
#include <stddef.h>

_Static_assert(CHAR_BIT == 8, "Sequence ICD requires 8-bit bytes");
_Static_assert(sizeof(SequenceCounter) == 1, "SequenceCounter width changed");

void RoverSequenceRx_Init(RoverSequenceRx *rx)
{
    if (rx != NULL) {
        rx->state = ROVER_SEQ_UNSYNCHRONIZED;
        rx->lastAccepted = 0U;
    }
}

void RoverSequenceRx_Invalidate(RoverSequenceRx *rx)
{
    if (rx != NULL) {
        rx->state = ROVER_SEQ_UNSYNCHRONIZED;
    }
}

bool RoverSequenceRx_StartSynchronized(RoverSequenceRx *rx)
{
    if (rx == NULL || rx->state != ROVER_SEQ_UNSYNCHRONIZED) return false;
    rx->state = ROVER_SEQ_WAIT_FIRST;
    return true;
}

static RoverSequenceRxDecision decision(RoverSequenceRxStatus status, uint8_t gap)
{
    const RoverSequenceRxDecision d = { status, gap };
    return d;
}

bool RoverSequenceRx_IsAccepted(RoverSequenceRxDecision d)
{
    return d.status == ROVER_SEQ_FIRST || d.status == ROVER_SEQ_NEW;
}

RoverSequenceRxDecision RoverSequenceRx_Check(
    const RoverSequenceRx *rx, SequenceCounter received, bool windowKnown)
{
    if (rx == NULL) return decision(ROVER_SEQ_INVALID_ARGUMENT, 0U);
    if (rx->state != ROVER_SEQ_UNSYNCHRONIZED &&
        rx->state != ROVER_SEQ_WAIT_FIRST &&
        rx->state != ROVER_SEQ_TRACKING)
        return decision(ROVER_SEQ_INVALID_ARGUMENT, 0U);

    if (rx->state == ROVER_SEQ_UNSYNCHRONIZED || !windowKnown)
        return decision(ROVER_SEQ_RESYNC_REQUIRED, 0U);

    if (rx->state == ROVER_SEQ_WAIT_FIRST)
        return decision(ROVER_SEQ_FIRST, 0U);

    const uint8_t delta = (uint8_t)((uint32_t)received + 256U -
                                    (uint32_t)rx->lastAccepted);
    if (delta == 0U) return decision(ROVER_SEQ_DUPLICATE, 0U);
    if (delta < 128U) return decision(ROVER_SEQ_NEW, (uint8_t)(delta - 1U));
    if (delta == 128U) return decision(ROVER_SEQ_AMBIGUOUS, 0U);
    return decision(ROVER_SEQ_OLD, 0U);
}

RoverSequenceRxDecision RoverSequenceRx_Commit(
    RoverSequenceRx *rx, SequenceCounter received, bool windowKnown)
{
    const RoverSequenceRxDecision d = RoverSequenceRx_Check(rx, received, windowKnown);
    if (RoverSequenceRx_IsAccepted(d)) {
        rx->lastAccepted = received;
        rx->state = ROVER_SEQ_TRACKING;
    } else if (d.status == ROVER_SEQ_AMBIGUOUS ||
               d.status == ROVER_SEQ_RESYNC_REQUIRED) {
        RoverSequenceRx_Invalidate(rx);
    }
    return d;
}
