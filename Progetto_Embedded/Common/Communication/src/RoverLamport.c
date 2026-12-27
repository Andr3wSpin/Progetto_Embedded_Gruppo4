#include "RoverLamport.h"
#include <limits.h>
#include <stddef.h>

_Static_assert(CHAR_BIT == 8, "ICD requires 8-bit bytes");
_Static_assert(sizeof(LamportClock) == 4, "LamportClock width changed");
_Static_assert((LamportClock)UINT32_MAX > (LamportClock)0, "Unsigned clock required");

void RoverLamport_Init(RoverLamport *clock)
{
    if (clock != NULL) {
        clock->value = 0U;
        clock->state = ROVER_LC_UNINITIALIZED;
    }
}

RoverLamportStatus RoverLamport_Start(RoverLamport *clock, LamportClock seed)
{
    if (clock == NULL) return ROVER_LC_INVALID_ARGUMENT;
    if (clock->state != ROVER_LC_UNINITIALIZED) return ROVER_LC_INVALID_STATE;
    clock->value = seed;
    if (seed == UINT32_MAX) {
        clock->state = ROVER_LC_EXHAUSTED;
        return ROVER_LC_OVERFLOW;
    }
    clock->state = ROVER_LC_READY;
    return ROVER_LC_OK;
}

static RoverLamportResult result(RoverLamportStatus status, LamportClock value)
{
    const RoverLamportResult r = {status,value};
    return r;
}

RoverLamportResult RoverLamport_Check(
    const RoverLamport *clock, RoverLamportEvent event, LamportClock remote)
{
    if (clock == NULL) return result(ROVER_LC_INVALID_ARGUMENT,0U);
    if (event != ROVER_LC_LOCAL && event != ROVER_LC_SEND && event != ROVER_LC_RECEIVE)
        return result(ROVER_LC_INVALID_ARGUMENT,0U);
    if (clock->state == ROVER_LC_UNINITIALIZED) return result(ROVER_LC_NOT_READY,0U);
    if (clock->state == ROVER_LC_EXHAUSTED) return result(ROVER_LC_OVERFLOW,0U);
    if (clock->state != ROVER_LC_READY) return result(ROVER_LC_INVALID_STATE,0U);

    LamportClock base = clock->value;
    if (event == ROVER_LC_RECEIVE && remote > base) base = remote;

    if (base == UINT32_MAX ||
        (event == ROVER_LC_SEND && base == UINT32_MAX - 1U))
        return result(ROVER_LC_OVERFLOW,0U);

    return result(ROVER_LC_OK,(LamportClock)(base + 1U));
}

RoverLamportResult RoverLamport_Commit(
    RoverLamport *clock, RoverLamportEvent event, LamportClock remote)
{
    const RoverLamportResult r = RoverLamport_Check(clock,event,remote);
    if (r.status == ROVER_LC_OK) {
        clock->value = r.value;
        if (r.value == UINT32_MAX) clock->state = ROVER_LC_EXHAUSTED;
    } else if (r.status == ROVER_LC_OVERFLOW) {
        clock->state = ROVER_LC_EXHAUSTED;
    }
    return r;
}
