#include "br_telemetry_frame.h"

static void put_u32(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)(value >> 24);
    out[1] = (uint8_t)(value >> 16);
    out[2] = (uint8_t)(value >> 8);
    out[3] = (uint8_t)value;
}

static int fits_bytes(const int32_t values[BR_TEL_CHANNELS])
{
    unsigned i;
    for (i = 0; i < BR_TEL_CHANNELS; ++i)
        if ((i == 0u || i >= 16u) &&
            (values[i] < 0 || values[i] > 255)) return 0;
    return 1;
}

static void put_image(uint8_t *out, const int32_t values[BR_TEL_CHANNELS])
{
    unsigned i;
    out[0] = (uint8_t)values[0];
    for (i = 1u; i <= 15u; ++i)
        put_u32(out + 1u + 4u*(i-1u), (uint32_t)values[i]);
    for (i = 16u; i < BR_TEL_CHANNELS; ++i)
        out[61u+i-16u] = (uint8_t)values[i];
}

int br_tel_encode(uint8_t out[BR_TEL_SIZE], uint32_t session,
                  uint32_t sequence, uint8_t flags,
                  const int32_t tx[BR_TEL_CHANNELS],
                  const int32_t rx[BR_TEL_CHANNELS])
{
    if (!out || !tx || !rx || !session || (flags & ~3u) ||
        !fits_bytes(tx) || !fits_bytes(rx)) return 0;
    out[0] = 'R'; out[1] = 'B'; out[2] = 'T'; out[3] = '2';
    out[4] = 2; out[5] = flags; out[6] = 0; out[7] = 0;
    put_u32(out + 8, session);
    put_u32(out + 12, sequence);
    put_image(out + 16, tx);
    put_image(out + 80, rx);
    return 1;
}
