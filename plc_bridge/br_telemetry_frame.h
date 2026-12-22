/* Reference codec: portable C99, not yet integrated/compiled in AS 4.5. */
#ifndef BR_TELEMETRY_FRAME_H
#define BR_TELEMETRY_FRAME_H
#include <stdint.h>
#define BR_TEL_SIZE 32u
#define BR_TEL_LINK_OK 1u
#define BR_TEL_MODULE_OK 2u
#define BR_TEL_SAMPLE_VALID 4u
/* Real PLC encoder only. Returns 1 on success. No I/O, motion, or networking. */
int br_tel_encode(uint8_t out[BR_TEL_SIZE], uint32_t session,
                  uint32_t sequence, uint8_t flags, const int32_t raw[4]);
#endif
