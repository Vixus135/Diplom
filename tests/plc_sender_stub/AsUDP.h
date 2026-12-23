#ifndef TEST_ASUDP_H
#define TEST_ASUDP_H
#include <bur/plctypes.h>
#define udpINVALID_IDENT 0u
#define udpERR_SENTLEN 32506u
#define udpERR_SOCKET_BIND 32551u
#define udpERR_SYSTEM 32599u
typedef struct UdpOpen {
    UDINT pIfAddr, options, ident;
    UINT port, status;
    BOOL enable;
} UdpOpen_typ;
typedef struct UdpSend {
    UDINT ident, pHost, pData, datalen, flags, sentlen;
    UINT port, status;
    BOOL enable;
} UdpSend_typ;
typedef struct UdpClose {
    UDINT ident;
    UINT status;
    BOOL enable;
} UdpClose_typ;
void UdpOpen(struct UdpOpen *f);
void UdpSend(struct UdpSend *f);
void UdpClose(struct UdpClose *f);
#endif
