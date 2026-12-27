#include "RoverHeartbeatCodec.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned long checks;
#define CHECK(expr) do { ++checks; if (!(expr)) { \
    fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #expr); exit(1); } } while (0)

static const uint8_t golden[16] = {
    0x01, 0x01, 0x2a, 0x08, 0x78, 0x56, 0x34, 0x12,
    0x03, 0x02, 0x81, 0x01, 0x80, 0x00, 0x01, 0x01
};

static RoverHeartbeatMessage example(void)
{
    RoverHeartbeatMessage m = {0};
    m.source = SupervisorId_H7;
    m.sequence = 42;
    m.lamportClock = UINT32_C(0x12345678);
    m.payload.reportedMode = SystemMode_DEGRADED;
    m.payload.reportedHealth = PeerReportedHealth_DEGRADED;
    m.payload.assessedFaults = FAULT_SINGLE_BOARD | FAULT_MOTOR_STALL | FAULT_THERMAL;
    m.payload.suspectedFaults = FAULT_MOTOR_STALL;
    m.payload.confirmedFaults = FAULT_SINGLE_BOARD | FAULT_THERMAL;
    return m;
}

static int equal(const RoverHeartbeatMessage *a, const RoverHeartbeatMessage *b)
{
    return a->source == b->source && a->sequence == b->sequence &&
        a->lamportClock == b->lamportClock &&
        a->payload.reportedMode == b->payload.reportedMode &&
        a->payload.reportedHealth == b->payload.reportedHealth &&
        a->payload.assessedFaults == b->payload.assessedFaults &&
        a->payload.suspectedFaults == b->payload.suspectedFaults &&
        a->payload.confirmedFaults == b->payload.confirmedFaults;
}

static void reject(const uint8_t *buf, size_t len, SupervisorId peer,
                   RoverHeartbeatCodecStatus status)
{
    RoverHeartbeatMessage out = example();
    uint8_t before[sizeof out];
    memcpy(before, &out, sizeof out);
    CHECK(RoverHeartbeat_Decode(buf,len,peer,&out) == status);
    CHECK(memcmp(before,&out,sizeof out) == 0);
}

static void rejectEncode(const RoverHeartbeatMessage *m, size_t capacity,
                         RoverHeartbeatCodecStatus status)
{
    uint8_t out[17], before[17];
    memset(out,0xa5,sizeof out);
    memcpy(before,out,sizeof out);
    CHECK(RoverHeartbeat_Encode(m,out,capacity) == status);
    CHECK(memcmp(before,out,sizeof out) == 0);
}

int main(void)
{
    RoverHeartbeatMessage m = example(), out = {0};
    uint8_t b[17];

    memset(b,0xa5,sizeof b);
    CHECK(RoverHeartbeat_Encode(&m,b,sizeof b) == ROVER_HB_OK);
    CHECK(memcmp(b,golden,16) == 0);
    CHECK(b[16] == 0xa5);
    CHECK(RoverHeartbeat_Decode(golden,16,SupervisorId_H7,&out) == ROVER_HB_OK);
    CHECK(equal(&m,&out));
    puts("PASS golden bytes, little endian, exact output");

    for (unsigned i=0;i<16;i++) {
        reject(golden,i,SupervisorId_H7,ROVER_HB_INVALID_LENGTH);
        rejectEncode(&m,i,ROVER_HB_INVALID_LENGTH);
    }
    reject(b,17,SupervisorId_H7,ROVER_HB_INVALID_LENGTH);
    reject(NULL,16,SupervisorId_H7,ROVER_HB_INVALID_ARGUMENT);
    rejectEncode(NULL,16,ROVER_HB_INVALID_ARGUMENT);
    CHECK(RoverHeartbeat_Encode(&m,NULL,16) == ROVER_HB_INVALID_ARGUMENT);
    CHECK(RoverHeartbeat_Decode(golden,16,SupervisorId_H7,NULL) == ROVER_HB_INVALID_ARGUMENT);
    puts("PASS lengths, null arguments, no partial output");

    memcpy(b,golden,16);
    for (unsigned i=0;i<256;i++) {
        b[0]=(uint8_t)i;
        if (i!=ROVER_MESSAGE_HEARTBEAT) reject(b,16,SupervisorId_H7,ROVER_HB_INVALID_TYPE);
    }
    b[0]=ROVER_MESSAGE_HEARTBEAT;
    for (unsigned i=0;i<256;i++) {
        b[1]=(uint8_t)i;
        if (i!=SupervisorId_H7) reject(b,16,SupervisorId_H7,ROVER_HB_INVALID_SOURCE);
    }
    b[1]=SupervisorId_H7;
    reject(b,16,SupervisorId_G4,ROVER_HB_INVALID_SOURCE);
    reject(b,16,SupervisorId_UNKNOWN,ROVER_HB_INVALID_ARGUMENT);
    for (unsigned i=0;i<256;i++) {
        b[3]=(uint8_t)i;
        if (i!=ROVER_HEARTBEAT_PAYLOAD_SIZE) reject(b,16,SupervisorId_H7,ROVER_HB_INVALID_LENGTH);
    }
    m.source=SupervisorId_UNKNOWN;
    rejectEncode(&m,16,ROVER_HB_INVALID_SOURCE);
    puts("PASS message type, expected source and payload length");

    memcpy(b,golden,16);
    for (unsigned i=5;i<256;i++) {b[8]=(uint8_t)i;reject(b,16,SupervisorId_H7,ROVER_HB_INVALID_PAYLOAD);}
    b[8]=golden[8];
    for (unsigned i=4;i<256;i++) {b[9]=(uint8_t)i;reject(b,16,SupervisorId_H7,ROVER_HB_INVALID_PAYLOAD);}
    puts("PASS enum domain");

    for (unsigned offset=11;offset<=15;offset+=2) {
        for (unsigned bit=1;bit<8;bit++) {
            memcpy(b,golden,16);
            b[offset]|=(uint8_t)(1U<<bit);
            reject(b,16,SupervisorId_H7,ROVER_HB_INVALID_PAYLOAD);
        }
    }
    /* Reject suspected/confirmed outside assessed, overlap, exclusivity. */
    memcpy(b,golden,16);b[10]=0;b[11]=0;reject(b,16,SupervisorId_H7,ROVER_HB_INVALID_PAYLOAD);
    memcpy(b,golden,16);b[12]|=1;reject(b,16,SupervisorId_H7,ROVER_HB_INVALID_PAYLOAD);
    memcpy(b,golden,16);b[10]|=2;b[14]|=2;reject(b,16,SupervisorId_H7,ROVER_HB_INVALID_PAYLOAD);
    memcpy(b,golden,16);b[10]|=12;b[14]|=12;reject(b,16,SupervisorId_H7,ROVER_HB_INVALID_PAYLOAD);
    m=example();m.payload.reportedMode=(SystemMode)255;rejectEncode(&m,16,ROVER_HB_INVALID_PAYLOAD);
    m=example();m.payload.suspectedFaults|=FAULT_SINGLE_BOARD;rejectEncode(&m,16,ROVER_HB_INVALID_PAYLOAD);
    puts("PASS flags, subset, disjointness and confirmed exclusivity");

    /* All sequence values and valid mode/health combinations across boards. */
    for (unsigned id=1;id<=2;id++) {
        for (unsigned seq=0;seq<256;seq++) {
            for (unsigned mode=0;mode<=4;mode++) {
                for (unsigned health=0;health<=3;health++) {
                    m=example();m.source=(SupervisorId)id;m.sequence=(SequenceCounter)seq;
                    m.lamportClock=seq%2?UINT32_MAX:0;
                    m.payload.reportedMode=(SystemMode)mode;
                    m.payload.reportedHealth=(PeerReportedHealth)health;
                    CHECK(RoverHeartbeat_Encode(&m,b,16) == ROVER_HB_OK);
                    CHECK(RoverHeartbeat_Decode(b,16,m.source,&out) == ROVER_HB_OK);
                    CHECK(equal(&m,&out));
                }
            }
        }
    }
    puts("PASS round-trip both boards, all sequences/enums, Lamport boundaries");

    m=example(); m.payload.assessedFaults=0;m.payload.suspectedFaults=0;m.payload.confirmedFaults=0;
    m.payload.reportedMode=SystemMode_UNKNOWN;m.payload.reportedHealth=PeerReportedHealth_UNKNOWN;
    CHECK(RoverHeartbeat_Encode(&m,b,16)==ROVER_HB_OK);
    CHECK(RoverHeartbeat_Decode(b,16,m.source,&out)==ROVER_HB_OK);
    CHECK(equal(&m,&out));
    CHECK(RoverHeartbeat_Decode(b,16,m.source,&out)==ROVER_HB_OK); /* codec is stateless */
    puts("PASS unknown/empty report and explicit stateless behavior");
    printf("PASS %lu checks across 7 groups\n",checks);
    return 0;
}
