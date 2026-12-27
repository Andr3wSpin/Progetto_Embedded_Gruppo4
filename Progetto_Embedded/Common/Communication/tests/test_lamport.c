#include "RoverLamport.h"
#include "RoverSequenceRx.h"
#include "RoverHeartbeatCodec.h"
#include <stdio.h>
#include <stdlib.h>

static unsigned long checks;
#define CHECK(expr) do { ++checks; if (!(expr)) { \
    fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#expr); exit(1); } } while (0)

static void expect(RoverLamportResult r, RoverLamportStatus status, LamportClock value)
{
    CHECK(r.status==status);
    CHECK(r.value==value);
}

static RoverLamport started(LamportClock seed)
{
    RoverLamport c;
    RoverLamport_Init(&c);
    CHECK(c.state==ROVER_LC_UNINITIALIZED && c.value==0U);
    CHECK(RoverLamport_Start(&c,seed)==ROVER_LC_OK);
    CHECK(c.state==ROVER_LC_READY && c.value==seed);
    return c;
}

int main(void)
{
    RoverLamport c={0};
    RoverLamportResult zero={0};
    expect(zero,ROVER_LC_NOT_READY,0);
    expect(RoverLamport_Commit(&c,ROVER_LC_LOCAL,0),ROVER_LC_NOT_READY,0);
    CHECK(RoverLamport_Start(NULL,0)==ROVER_LC_INVALID_ARGUMENT);
    expect(RoverLamport_Check(NULL,ROVER_LC_SEND,0),ROVER_LC_INVALID_ARGUMENT,0);
    expect(RoverLamport_Commit(NULL,ROVER_LC_RECEIVE,0),ROVER_LC_INVALID_ARGUMENT,0);
    CHECK(RoverLamport_Start(&c,0)==ROVER_LC_OK);
    CHECK(RoverLamport_Start(&c,99)==ROVER_LC_INVALID_STATE);
    expect(RoverLamport_Commit(&c,(RoverLamportEvent)99,0),ROVER_LC_INVALID_ARGUMENT,0);
    CHECK(c.value==0 && c.state==ROVER_LC_READY);
    puts("PASS initialization, conservative defaults, invalid arguments");

    expect(RoverLamport_Check(&c,ROVER_LC_LOCAL,UINT32_MAX),ROVER_LC_OK,1);
    CHECK(c.value==0);
    expect(RoverLamport_Commit(&c,ROVER_LC_LOCAL,UINT32_MAX),ROVER_LC_OK,1);
    expect(RoverLamport_Commit(&c,ROVER_LC_SEND,UINT32_MAX),ROVER_LC_OK,2);
    expect(RoverLamport_Check(&c,ROVER_LC_RECEIVE,100),ROVER_LC_OK,101);
    CHECK(c.value==2);
    expect(RoverLamport_Commit(&c,ROVER_LC_RECEIVE,100),ROVER_LC_OK,101);
    expect(RoverLamport_Commit(&c,ROVER_LC_RECEIVE,7),ROVER_LC_OK,102);
    expect(RoverLamport_Commit(&c,ROVER_LC_RECEIVE,102),ROVER_LC_OK,103);
    puts("PASS local, send, receive with greater/less/equal remote and pure preflight");

    c=started(UINT32_MAX-2U);
    expect(RoverLamport_Commit(&c,ROVER_LC_SEND,0),ROVER_LC_OK,UINT32_MAX-1U);
    expect(RoverLamport_Check(&c,ROVER_LC_SEND,0),ROVER_LC_OVERFLOW,0);
    CHECK(c.state==ROVER_LC_READY && c.value==UINT32_MAX-1U);
    expect(RoverLamport_Commit(&c,ROVER_LC_SEND,0),ROVER_LC_OVERFLOW,0);
    CHECK(c.state==ROVER_LC_EXHAUSTED && c.value==UINT32_MAX-1U);
    expect(RoverLamport_Commit(&c,ROVER_LC_LOCAL,0),ROVER_LC_OVERFLOW,0);
    CHECK(RoverLamport_Start(&c,0)==ROVER_LC_INVALID_STATE);
    c=started(UINT32_MAX-1U);
    expect(RoverLamport_Commit(&c,ROVER_LC_LOCAL,0),ROVER_LC_OK,UINT32_MAX);
    CHECK(c.value==UINT32_MAX && c.state==ROVER_LC_EXHAUSTED);
    expect(RoverLamport_Commit(&c,ROVER_LC_LOCAL,0),ROVER_LC_OVERFLOW,0);
    c=started(8);
    expect(RoverLamport_Commit(&c,ROVER_LC_RECEIVE,UINT32_MAX-1U),ROVER_LC_OK,UINT32_MAX);
    CHECK(c.value==UINT32_MAX && c.state==ROVER_LC_EXHAUSTED);
    c=started(8);
    expect(RoverLamport_Commit(&c,ROVER_LC_RECEIVE,UINT32_MAX),ROVER_LC_OVERFLOW,0);
    CHECK(c.value==8 && c.state==ROVER_LC_EXHAUSTED);
    RoverLamport_Init(&c); /* fresh test context, not live reset */
    CHECK(RoverLamport_Start(&c,UINT32_MAX)==ROVER_LC_OVERFLOW);
    CHECK(c.value==UINT32_MAX && c.state==ROVER_LC_EXHAUSTED);
    puts("PASS terminal values, no wrap, sticky overflow, no maximum TX stamp");

    /* Enumerate representative boundary values and deterministic random
       pairs. Oracle uses wide arithmetic and only then compares limits. */
    const uint32_t edge[]={0U,1U,2U,127U,128U,255U,256U,65535U,65536U,
        UINT32_C(2147483647),UINT32_C(2147483648),UINT32_MAX-2U,UINT32_MAX-1U,UINT32_MAX};
    const size_t n=sizeof edge/sizeof edge[0];
    unsigned pairs=0;
    uint32_t rng=UINT32_C(0x17a321bc);
    for (size_t i=0;i<n*n+16384U;i++) {
        uint32_t a,b;
        if (i<n*n) {a=edge[i/n];b=edge[i%n];}
        else {rng=rng*UINT32_C(1664525)+UINT32_C(1013904223);a=rng;
              rng=rng*UINT32_C(1664525)+UINT32_C(1013904223);b=rng;}
        /* MAX is tested separately as a terminal state, not a ready seed. */
        c.value=(LamportClock)a;
        c.state=a==UINT32_MAX?ROVER_LC_EXHAUSTED:ROVER_LC_READY;
        for (unsigned e=0;e<3;e++) {
            RoverLamport t=c;
            const RoverLamportEvent event=(RoverLamportEvent)e;
            uint64_t base=a;
            if (event==ROVER_LC_RECEIVE && b>a) base=b;
            const uint64_t candidate=base+1U;
            const uint64_t limit=(event==ROVER_LC_SEND)?((uint64_t)UINT32_MAX-1U):UINT32_MAX;
            const int ok=c.state==ROVER_LC_READY && candidate<=limit;
            expect(RoverLamport_Check(&t,event,b),
                   ok?ROVER_LC_OK:ROVER_LC_OVERFLOW,ok?(LamportClock)candidate:0U);
            CHECK(t.value==a && t.state==c.state);
            expect(RoverLamport_Commit(&t,event,b),
                   ok?ROVER_LC_OK:ROVER_LC_OVERFLOW,ok?(LamportClock)candidate:0U);
            CHECK(t.value==(ok?(LamportClock)candidate:a));
            CHECK(t.state==((ok&&candidate<UINT32_MAX)?ROVER_LC_READY:ROVER_LC_EXHAUSTED));
        }
        pairs++;
    }
    CHECK(pairs==n*n+16384U);
    printf("PASS %u representative and pseudo-random pairs, all 3 event kinds\n",pairs);

    /* H7 uses one clock for local events, HB and another logical stream.
       G4 has its own clock. A retry reuses the saved stamp. */
    RoverLamport h7=started(0),g4=started(7);
    expect(RoverLamport_Commit(&h7,ROVER_LC_LOCAL,0),ROVER_LC_OK,1);
    RoverLamportResult hb=RoverLamport_Commit(&h7,ROVER_LC_SEND,0);
    expect(hb,ROVER_LC_OK,2);
    expect(RoverLamport_Commit(&h7,ROVER_LC_SEND,0),ROVER_LC_OK,3);
    CHECK(hb.value==2 && h7.value==3); /* retry of HB reuses hb.value */
    expect(RoverLamport_Commit(&g4,ROVER_LC_RECEIVE,hb.value),ROVER_LC_OK,8);
    expect(RoverLamport_Commit(&g4,ROVER_LC_SEND,0),ROVER_LC_OK,9);
    expect(RoverLamport_Commit(&h7,ROVER_LC_RECEIVE,g4.value),ROVER_LC_OK,10);
    puts("PASS independent board clocks, shared event domain and preserved retry stamp");

    /* Integrated host flow: decode, sequence and clock preflight, then
       commit both under one owner. Duplicate/invalid frame cannot tick. */
    RoverSequenceRx rx;
    RoverSequenceRx_Init(&rx);
    CHECK(RoverSequenceRx_StartSynchronized(&rx));
    c=started(4);
    RoverHeartbeatMessage tx={
        .source=SupervisorId_H7,.sequence=10,.lamportClock=20,
        .payload={.reportedMode=SystemMode_NOMINAL,.reportedHealth=PeerReportedHealth_HEALTHY}
    }, decoded={0};
    uint8_t raw[ROVER_HEARTBEAT_MESSAGE_SIZE];
    CHECK(RoverHeartbeat_Encode(&tx,raw,sizeof raw)==ROVER_HB_OK);
    CHECK(RoverHeartbeat_Decode(raw,sizeof raw,SupervisorId_H7,&decoded)==ROVER_HB_OK);
    CHECK(RoverSequenceRx_IsAccepted(RoverSequenceRx_Check(&rx,decoded.sequence,true)));
    expect(RoverLamport_Check(&c,ROVER_LC_RECEIVE,decoded.lamportClock),ROVER_LC_OK,21);
    CHECK(c.value==4 && rx.state==ROVER_SEQ_WAIT_FIRST);
    CHECK(RoverSequenceRx_IsAccepted(RoverSequenceRx_Commit(&rx,decoded.sequence,true)));
    expect(RoverLamport_Commit(&c,ROVER_LC_RECEIVE,decoded.lamportClock),ROVER_LC_OK,21);
    CHECK(RoverHeartbeat_Decode(raw,sizeof raw,SupervisorId_H7,&decoded)==ROVER_HB_OK);
    CHECK(RoverSequenceRx_Check(&rx,decoded.sequence,true).status==ROVER_SEQ_DUPLICATE);
    CHECK(c.value==21 && rx.lastAccepted==10);
    raw[0]=255;
    CHECK(RoverHeartbeat_Decode(raw,sizeof raw,SupervisorId_H7,&decoded)!=ROVER_HB_OK);
    CHECK(c.value==21);
    tx.sequence=11;tx.lamportClock=UINT32_MAX;
    CHECK(RoverHeartbeat_Encode(&tx,raw,sizeof raw)==ROVER_HB_OK);
    CHECK(RoverHeartbeat_Decode(raw,sizeof raw,SupervisorId_H7,&decoded)==ROVER_HB_OK);
    CHECK(RoverSequenceRx_IsAccepted(RoverSequenceRx_Check(&rx,decoded.sequence,true)));
    expect(RoverLamport_Check(&c,ROVER_LC_RECEIVE,decoded.lamportClock),ROVER_LC_OVERFLOW,0);
    /* Do not commit the sequence if clock cannot accept the event. */
    expect(RoverLamport_Commit(&c,ROVER_LC_RECEIVE,decoded.lamportClock),ROVER_LC_OVERFLOW,0);
    CHECK(c.state==ROVER_LC_EXHAUSTED && c.value==21 && rx.lastAccepted==10);
    puts("PASS codec + sequence + Lamport preflight, rejection and duplicate behavior");
    printf("PASS %lu checks across 6 groups\n",checks);
    return 0;
}
