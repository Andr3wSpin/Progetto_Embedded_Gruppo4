#include "RoverSequenceRx.h"
#include "RoverHeartbeatCodec.h"
#include <stdio.h>
#include <stdlib.h>

static unsigned long checks;
#define CHECK(expr) do { ++checks; if (!(expr)) { \
    fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#expr); exit(1); } } while (0)

static void expect(RoverSequenceRxDecision d, RoverSequenceRxStatus status, uint8_t gap)
{
    CHECK(d.status == status);
    CHECK(d.sequenceGap == gap);
    CHECK(RoverSequenceRx_IsAccepted(d) == (status == ROVER_SEQ_FIRST || status == ROVER_SEQ_NEW));
}

static RoverSequenceRx baseline(SequenceCounter seq)
{
    RoverSequenceRx rx;
    RoverSequenceRx_Init(&rx);
    CHECK(rx.state == ROVER_SEQ_UNSYNCHRONIZED);
    CHECK(RoverSequenceRx_StartSynchronized(&rx));
    CHECK(!RoverSequenceRx_StartSynchronized(&rx));
    expect(RoverSequenceRx_Commit(&rx,seq,true),ROVER_SEQ_FIRST,0);
    return rx;
}

int main(void)
{
    RoverSequenceRx rx={0};
    RoverSequenceRxDecision zero={0};
    expect(zero,ROVER_SEQ_RESYNC_REQUIRED,0);
    CHECK(rx.state==ROVER_SEQ_UNSYNCHRONIZED);
    RoverSequenceRx_Init(&rx);
    expect(RoverSequenceRx_Commit(&rx,99,true),ROVER_SEQ_RESYNC_REQUIRED,0);
    CHECK(rx.state == ROVER_SEQ_UNSYNCHRONIZED);
    CHECK(!RoverSequenceRx_StartSynchronized(NULL));
    expect(RoverSequenceRx_Check(NULL,0,true),ROVER_SEQ_INVALID_ARGUMENT,0);
    expect(RoverSequenceRx_Commit(NULL,0,true),ROVER_SEQ_INVALID_ARGUMENT,0);
    CHECK(RoverSequenceRx_StartSynchronized(&rx));
    expect(RoverSequenceRx_Check(&rx,99,true),ROVER_SEQ_FIRST,0);
    CHECK(rx.state == ROVER_SEQ_WAIT_FIRST);
    expect(RoverSequenceRx_Commit(&rx,99,true),ROVER_SEQ_FIRST,0);
    CHECK(rx.lastAccepted == 99);
    CHECK(!RoverSequenceRx_StartSynchronized(&rx));
    puts("PASS explicit synchronization and first baseline");

    rx=baseline(254);
    expect(RoverSequenceRx_Commit(&rx,255,true),ROVER_SEQ_NEW,0);
    expect(RoverSequenceRx_Commit(&rx,0,true),ROVER_SEQ_NEW,0);
    expect(RoverSequenceRx_Commit(&rx,3,true),ROVER_SEQ_NEW,2);
    expect(RoverSequenceRx_Commit(&rx,3,true),ROVER_SEQ_DUPLICATE,0);
    expect(RoverSequenceRx_Commit(&rx,255,true),ROVER_SEQ_OLD,0);
    CHECK(rx.lastAccepted==3 && rx.state==ROVER_SEQ_TRACKING);
    puts("PASS wrap, losses, duplicate, old frame and retained baseline");

    rx=baseline(10);
    expect(RoverSequenceRx_Check(&rx,14,true),ROVER_SEQ_NEW,3);
    CHECK(rx.lastAccepted==10);
    expect(RoverSequenceRx_Commit(&rx,14,true),ROVER_SEQ_NEW,3);
    expect(RoverSequenceRx_Commit(&rx,12,true),ROVER_SEQ_OLD,0);
    CHECK(rx.lastAccepted==14);
    puts("PASS preflight before commit");

    rx=baseline(0);
    expect(RoverSequenceRx_Commit(&rx,127,true),ROVER_SEQ_NEW,126);
    expect(RoverSequenceRx_Commit(&rx,255,true),ROVER_SEQ_AMBIGUOUS,0);
    CHECK(rx.lastAccepted==127 && rx.state==ROVER_SEQ_UNSYNCHRONIZED);
    expect(RoverSequenceRx_Commit(&rx,128,true),ROVER_SEQ_RESYNC_REQUIRED,0);
    CHECK(RoverSequenceRx_StartSynchronized(&rx));
    expect(RoverSequenceRx_Commit(&rx,128,false),ROVER_SEQ_RESYNC_REQUIRED,0);
    CHECK(rx.state==ROVER_SEQ_UNSYNCHRONIZED);
    CHECK(RoverSequenceRx_StartSynchronized(&rx));
    expect(RoverSequenceRx_Commit(&rx,8,true),ROVER_SEQ_FIRST,0);
    expect(RoverSequenceRx_Commit(&rx,9,false),ROVER_SEQ_RESYNC_REQUIRED,0);
    expect(RoverSequenceRx_Commit(&rx,9,true),ROVER_SEQ_RESYNC_REQUIRED,0);
    CHECK(rx.lastAccepted==8 && rx.state==ROVER_SEQ_UNSYNCHRONIZED);
    CHECK(RoverSequenceRx_StartSynchronized(&rx));
    expect(RoverSequenceRx_Commit(&rx,201,true),ROVER_SEQ_FIRST,0);
    RoverSequenceRx_Invalidate(&rx);
    expect(RoverSequenceRx_Commit(&rx,202,true),ROVER_SEQ_RESYNC_REQUIRED,0);
    puts("PASS half-range ambiguity, sticky context loss and controlled resync");

    /* Enumerate relative steps and generate RX values independently by
       incrementing and wrapping. The expected classes depend on distance. */
    unsigned pairs=0;
    for (unsigned base=0;base<256;base++) {
        unsigned value=base;
        for (unsigned distance=0;distance<256;distance++) {
            RoverSequenceRx t={ROVER_SEQ_TRACKING,(SequenceCounter)base};
            RoverSequenceRxStatus want=ROVER_SEQ_OLD;
            uint8_t gap=0;
            if (distance==0) want=ROVER_SEQ_DUPLICATE;
            else if (distance<=127) {want=ROVER_SEQ_NEW;gap=(uint8_t)(distance-1);}
            else if (distance==128) want=ROVER_SEQ_AMBIGUOUS;
            expect(RoverSequenceRx_Check(&t,(SequenceCounter)value,true),want,gap);
            CHECK(t.lastAccepted==base && t.state==ROVER_SEQ_TRACKING);
            expect(RoverSequenceRx_Commit(&t,(SequenceCounter)value,true),want,gap);
            CHECK(t.lastAccepted==(want==ROVER_SEQ_NEW?value:base));
            CHECK(t.state==(want==ROVER_SEQ_AMBIGUOUS?ROVER_SEQ_UNSYNCHRONIZED:ROVER_SEQ_TRACKING));
            value++;
            if (value==256) value=0;
            pairs++;
        }
    }
    CHECK(pairs==65536U);
    puts("PASS every possible 8-bit baseline/received pair");

    RoverSequenceRx second=baseline(40);
    rx=baseline(200);
    expect(RoverSequenceRx_Commit(&rx,201,true),ROVER_SEQ_NEW,0);
    CHECK(second.lastAccepted==40);
    expect(RoverSequenceRx_Commit(&second,42,true),ROVER_SEQ_NEW,1);
    CHECK(rx.lastAccepted==201);
    puts("PASS independent stream instances");

    /* Integration: decode only, preview, commit. Failed frame never reaches
       sequence tracker. No PM, Lamport or transport side effects here. */
    const RoverHeartbeatMessage tx={
        .source=SupervisorId_H7,.sequence=10,.lamportClock=42,
        .payload={.reportedMode=SystemMode_NOMINAL,
                  .reportedHealth=PeerReportedHealth_HEALTHY}
    };
    RoverHeartbeatMessage decoded={0};
    uint8_t raw[ROVER_HEARTBEAT_MESSAGE_SIZE];
    rx=baseline(8);
    CHECK(RoverHeartbeat_Encode(&tx,raw,sizeof raw)==ROVER_HB_OK);
    CHECK(RoverHeartbeat_Decode(raw,sizeof raw,SupervisorId_H7,&decoded)==ROVER_HB_OK);
    expect(RoverSequenceRx_Check(&rx,decoded.sequence,true),ROVER_SEQ_NEW,1);
    CHECK(rx.lastAccepted==8);
    expect(RoverSequenceRx_Commit(&rx,decoded.sequence,true),ROVER_SEQ_NEW,1);
    CHECK(RoverHeartbeat_Decode(raw,sizeof raw,SupervisorId_H7,&decoded)==ROVER_HB_OK);
    expect(RoverSequenceRx_Commit(&rx,decoded.sequence,true),ROVER_SEQ_DUPLICATE,0);
    raw[0]=255;
    CHECK(RoverHeartbeat_Decode(raw,sizeof raw,SupervisorId_H7,&decoded)==ROVER_HB_INVALID_TYPE);
    CHECK(rx.lastAccepted==10);
    puts("PASS codec + sequence flow (host only)");
    printf("PASS %lu checks across 7 groups\n",checks);
    return 0;
}
