#ifndef BR_TELEMETRY_FRAME_H
#define BR_TELEMETRY_FRAME_H
#include <stdint.h>
#define BR_TEL_CHANNELS 19u
#define BR_TEL_SIZE 144u
#define BR_TEL_LINK_OK 1u
#define BR_TEL_MODULE_OK 2u
/* RBT2 is diagnostic only. Bytes 16..79 PLC->COMAU output image,
 * 80..143 COMAU->PLC input image. Network byte order for DINT;
 * this is an application packet, NOT a POWERLINK wire frame. */
int br_tel_encode(uint8_t out[BR_TEL_SIZE], uint32_t session,
                  uint32_t sequence, uint8_t flags,
                  const int32_t tx[BR_TEL_CHANNELS],
                  const int32_t rx[BR_TEL_CHANNELS]);
#endif
