#ifndef ROVER_LAMPORT_H
#define ROVER_LAMPORT_H

#include <stdint.h>
#include "LamportClock.h"

/* One clock for all logical streams and local events on one board.
 * Single owner or externally serialized access; no RTOS or ISR coupling. */
typedef enum {
    ROVER_LC_UNINITIALIZED = 0,
    ROVER_LC_READY,
    ROVER_LC_EXHAUSTED
} RoverLamportState;

typedef struct {
    LamportClock value;
    RoverLamportState state;
} RoverLamport;

typedef enum {
    ROVER_LC_LOCAL = 0,
    ROVER_LC_SEND,
    ROVER_LC_RECEIVE
} RoverLamportEvent;

typedef enum {
    ROVER_LC_NOT_READY = 0, /* conservative zero-initialized result */
    ROVER_LC_OK,
    ROVER_LC_OVERFLOW,
    ROVER_LC_INVALID_ARGUMENT,
    ROVER_LC_INVALID_STATE
} RoverLamportStatus;

typedef struct {
    RoverLamportStatus status;
    LamportClock value; /* event stamp only if status == OK */
} RoverLamportResult;

/* Init is for a newly created context, NOT ordinary peer loss/recovery.
 * Reinitializing a live clock could break causal ordering. */
void RoverLamport_Init(RoverLamport *clock);

/* Start only from UNINITIALIZED. The owner establishes a valid context
 * and lower-bound seed first (e.g. coordinated startup / resync watermark).
 * Does not perform any wire resynchronization.
 * Starting with UINT32_MAX leaves the context exhausted. */
RoverLamportStatus RoverLamport_Start(RoverLamport *clock, LamportClock seed);

/* Pure preflight: LOCAL/SEND = local+1; RECEIVE = max(local,remote)+1.
 * Remote is ignored for LOCAL/SEND. No wrap. SEND must not emit UINT32_MAX
 * because a receiver cannot advance strictly beyond it. */
RoverLamportResult RoverLamport_Check(
    const RoverLamport *clock, RoverLamportEvent event, LamportClock remote);

/* Single owner commits exactly once for a NEW logical event.
 * RX requires all structural, source, sequence, context, other checks
 * and publication capacity first. Duplicates/retries do not call Commit.
 * A pending overflow on an otherwise eligible event is latched here;
 * it retains the last valid value. Last representable local/receive
 * event may reach UINT32_MAX successfully, then state is EXHAUSTED.
 * Recovery from exhaustion requires an external coordinated policy. */
RoverLamportResult RoverLamport_Commit(
    RoverLamport *clock, RoverLamportEvent event, LamportClock remote);

#endif
