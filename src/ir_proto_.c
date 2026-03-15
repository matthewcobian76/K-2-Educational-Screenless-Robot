#include "ir_proto.h"

typedef enum {
    PS_P1 = 0, PS_P2, PS_P3,
    PS_START,
    PS_VER,
    PS_COUNT,
    PS_PAYLOAD,
    PS_CKSUM,
    PS_END
} ParseState_t;

static ParseState_t ps = PS_P1;
static uint8_t ver = 0;
static uint8_t count = 0;
static uint8_t idx = 0;
static uint8_t cksum = 0;
static uint8_t payload[MAX_CMDS];

static Cmd latest[MAX_CMDS];

static inline uint8_t cmd_opcode(uint8_t b) { return (uint8_t)(b & 0x07u); }
static inline uint8_t cmd_param (uint8_t b) { return (uint8_t)((b >> 3) & 0x1Fu); }

void IRProto_Reset(void)
{
    ps = PS_P1;
    ver = 0;
    count = 0;
    idx = 0;
    cksum = 0;
    for (int i = 0; i < MAX_CMDS; i++) payload[i] = 0;
}

static void DecodeLatest(void)
{
    for (int i = 0; i < MAX_CMDS; i++) {
        latest[i].op    = cmd_opcode(payload[i]);
        latest[i].param = cmd_param(payload[i]);
    }
}

int IRProto_FeedByte(uint8_t b)
{
    switch (ps) {
        case PS_P1: ps = (b == 0x55u) ? PS_P2 : PS_P1; break;
        case PS_P2: ps = (b == 0x55u) ? PS_P3 : PS_P1; break;
        case PS_P3: ps = (b == 0x55u) ? PS_START : PS_P1; break;

        case PS_START:
            if (b == 0x7Eu) ps = PS_VER;
            else IRProto_Reset();
            break;

        case PS_VER:
            ver = b;
            cksum = ver;
            ps = PS_COUNT;
            break;

        case PS_COUNT:
            count = b;
            cksum ^= count;
            if (count != MAX_CMDS) {
                IRProto_Reset();
                return -1;
            }
            idx = 0;
            ps = PS_PAYLOAD;
            break;

        case PS_PAYLOAD:
            payload[idx++] = b;
            cksum ^= b;
            if (idx >= MAX_CMDS) ps = PS_CKSUM;
            break;

        case PS_CKSUM:
            if (b != cksum) {
                IRProto_Reset();
                return -1;
            }
            ps = PS_END;
            break;

        case PS_END:
            if (b == 0x7Fu) {
                DecodeLatest();
                IRProto_Reset();
                return 1; // success
            } else {
                IRProto_Reset();
                return -1;
            }

        default:
            IRProto_Reset();
            return -1;
    }

    (void)ver; // reserved for future versions
    return 0;
}

void IRProto_GetProgram(Cmd out[MAX_CMDS])
{
    for (int i = 0; i < MAX_CMDS; i++) out[i] = latest[i];
}