#include "br_telemetry_frame.h"

static void put_u32(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)(value >> 24);
    out[1] = (uint8_t)(value >> 16);
    out[2] = (uint8_t)(value >> 8);
    out[3] = (uint8_t)value;
}

int br_tel_encode(uint8_t out[BR_TEL_SIZE], uint32_t session,
                  uint32_t sequence, uint8_t flags, const int32_t raw[4])
{
    unsigned i;
    if (!out || !raw || !session || (flags & ~7u)) return 0;
    out[0] = 'R'; out[1] = 'B'; out[2] = 'T'; out[3] = '1';
    out[4] = 1; out[5] = flags; out[6] = 0; out[7] = 0;
    put_u32(out + 8, session);
    put_u32(out + 12, sequence);
    for (i = 0; i < 4; ++i) put_u32(out + 16 + 4*i, (uint32_t)raw[i]);
    return 1;
}
