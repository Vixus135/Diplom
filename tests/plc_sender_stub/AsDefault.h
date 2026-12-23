#ifndef TEST_ASDEFAULT_H
#define TEST_ASDEFAULT_H
#include <bur/plctypes.h>
#include <AsUDP.h>
#ifdef TEST_DEFINE_VARS
#define V
#else
#define V extern
#endif
V BOOL tel_enable, tel_reset_fault;
V UDINT tel_session;
V UINT tel_period_cycles;
V char tel_source_ip[16], tel_target_ip[16];
V UINT tel_state, tel_error_stage, tel_error_code, tel_close_error;
V UDINT tel_busy_cycles, tel_sent_count;
V USINT tel_last_flags;
V UDINT tel_sequence, tel_last_session;
V UDINT tel_active_session;
V UINT tel_active_period;
V char tel_active_source[16], tel_active_target[16];
V UDINT tel_socket_ident;
V UINT tel_countdown;
V BOOL tel_stop, tel_open_started, tel_send_started;
V USINT tel_packet[32];
V UdpOpen_typ tel_open_fb;
V UdpSend_typ tel_send_fb;
V UdpClose_typ tel_close_fb;
V DINT comau_j1_raw, comau_j2_raw, comau_j3_raw, comau_j4_raw;
V BOOL comau_link_ok, comau_module_ok;
#undef V
void ProgramInit(void);
void ProgramCyclic(void);
void ProgramExit(void);
#endif
