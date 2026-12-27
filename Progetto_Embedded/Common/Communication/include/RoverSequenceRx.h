#ifndef ROVER_SEQUENCE_RX_H
#define ROVER_SEQUENCE_RX_H

#include <stdbool.h>
#include <stdint.h>
#include "SequenceCounter.h"

/* One instance per source and logical message stream, single owner.
 * The state does not establish a session or prove link freshness itself. */
typedef enum {
    ROVER_SEQ_UNSYNCHRONIZED = 0,
    ROVER_SEQ_WAIT_FIRST,
    ROVER_SEQ_TRACKING
} RoverSequenceRxState;

typedef struct {
    RoverSequenceRxState state;
    SequenceCounter lastAccepted; /* meaningful for ordering only in TRACKING */
} RoverSequenceRx;

typedef enum {
    ROVER_SEQ_RESYNC_REQUIRED = 0, /* conservative zero value */
    ROVER_SEQ_FIRST,
    ROVER_SEQ_NEW,
    ROVER_SEQ_DUPLICATE,
    ROVER_SEQ_OLD,
    ROVER_SEQ_AMBIGUOUS,
    ROVER_SEQ_INVALID_ARGUMENT
} RoverSequenceRxStatus;

typedef struct {
    RoverSequenceRxStatus status;
    uint8_t sequenceGap; /* only meaningful for FIRST/NEW */
} RoverSequenceRxDecision;

/* Initialization and loss of context are fail-closed. */
void RoverSequenceRx_Init(RoverSequenceRx *rx);
void RoverSequenceRx_Invalidate(RoverSequenceRx *rx);

/* Only the communication owner may call this, AFTER externally establishing
 * a fresh stream context and excluding residual frames. Fails if not UNSYNC.
 * This is not a wire-level resynchronization protocol. */
bool RoverSequenceRx_StartSynchronized(RoverSequenceRx *rx);

/* Pure preflight. windowKnown must be justified EXTERNALLY for this event:
 * same synchronized stream, strict half-range (<128) for possible new
 * progress and residual old messages. An unknown window must be latched
 * via Invalidate or Commit even if other checks on the frame fail.
 * No clock, scheduler, UART or implicit timeout assumptions here. */
RoverSequenceRxDecision RoverSequenceRx_Check(
    const RoverSequenceRx *rx, SequenceCounter received, bool windowKnown);

/* Re-evaluate and apply the decision. Single owner calls only after all
 * other acceptance checks and publication capacity have been secured.
 * FIRST/NEW update baseline. DUPLICATE/OLD preserve baseline.
 * AMBIGUOUS/RESYNC_REQUIRED latch UNSYNCHRONIZED (retain last for diagnosis).
 * No auto-rebase on a timeout or on a fresh-looking numeric value. */
RoverSequenceRxDecision RoverSequenceRx_Commit(
    RoverSequenceRx *rx, SequenceCounter received, bool windowKnown);

bool RoverSequenceRx_IsAccepted(RoverSequenceRxDecision decision);

#endif
