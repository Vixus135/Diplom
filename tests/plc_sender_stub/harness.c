#define TEST_DEFINE_VARS
#include <AsDefault.h>
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int opens, sends, closes, send_calls, open_calls, close_calls;
static int open_busy, send_busy, close_busy, fail_open, fail_send, fail_close, short_send;
static unsigned char in_flight[32], last_packet[32];
static UDINT last_data_ptr;

void UdpOpen(struct UdpOpen *f)
{
    if (!f->enable) { f->status = ERR_FUB_ENABLE_FALSE; open_calls = 0; return; }
    assert(f->port == 12053 && f->options == 0);
    assert(strcmp((const char *)f->pIfAddr, "11.1.48.51") == 0);
    if (++open_calls <= open_busy) { f->status = ERR_FUB_BUSY; return; }
    if (fail_open) { f->status = udpERR_SOCKET_BIND; f->ident = 0; return; }
    ++opens; f->ident = 77; f->status = 0;
}
void UdpSend(struct UdpSend *f)
{
    if (!f->enable) { f->status = ERR_FUB_ENABLE_FALSE; send_calls = 0; return; }
    assert(f->ident == 77 && f->port == 12052 && f->flags == 0 && f->datalen == 32);
    assert(strcmp((const char *)f->pHost, "11.1.48.230") == 0);
    if (!send_calls) {
        memcpy(in_flight, (const void *)f->pData, 32);
        last_data_ptr = f->pData;
    } else {
        /* Stable buffer and address during the async operation. */
        assert(last_data_ptr == f->pData);
        assert(memcmp(in_flight, (const void *)f->pData, 32) == 0);
    }
    if (++send_calls <= send_busy) { f->status = ERR_FUB_BUSY; return; }
    if (fail_send) { f->status = udpERR_SYSTEM; f->sentlen = 0; return; }
    memcpy(last_packet, in_flight, 32);
    ++sends;
    f->sentlen = short_send ? 31 : 32;
    f->status = 0;
}
void UdpClose(struct UdpClose *f)
{
    if (!f->enable) { f->status = ERR_FUB_ENABLE_FALSE; close_calls = 0; return; }
    assert(f->ident == 77);
    if (++close_calls <= close_busy) { f->status = ERR_FUB_BUSY; return; }
    if (fail_close) { f->status = udpERR_SYSTEM; return; }
    ++closes; f->status = 0;
}
static void cycles(unsigned int n)
{
    while (n--) ProgramCyclic();
}
static void wait_state(UINT state)
{
    unsigned int n;
    for (n = 0; n < 1000 && tel_state != state; ++n) ProgramCyclic();
    assert(tel_state == state);
}
static void wait_sent(unsigned int count)
{
    unsigned int n;
    for (n = 0; n < 1000 && tel_sent_count < count; ++n) ProgramCyclic();
    assert(tel_sent_count == count);
}
static void configure(UDINT session)
{
    strcpy(tel_source_ip, "11.1.48.51");
    strcpy(tel_target_ip, "11.1.48.230");
    tel_session = session;
    tel_period_cycles = 5;
    tel_enable = 1;
}
static void stop(void)
{
    tel_enable = 0;
    wait_state(0);
    assert(tel_socket_ident == 0);
}
static void print_packet(void)
{
    unsigned i;
    for (i = 0; i < 32; ++i) printf("%02x", last_packet[i]);
    puts("");
}
int main(int argc, char **argv)
{
    int scenario;
    assert(argc == 2);
    scenario = atoi(argv[1]);
    ProgramInit();
    cycles(25);
    assert(tel_state == 0 && opens == 0 && sends == 0);
    if (scenario == 1) {
        open_busy = 2; send_busy = 2; close_busy = 2;
        comau_j1_raw = -2147483647 - 1;
        comau_j2_raw = -1;
        comau_j3_raw = 0;
        comau_j4_raw = 2147483647;
        comau_link_ok = comau_module_ok = 1;
        configure(0x12345678);
        wait_sent(1);
        assert(tel_sequence == 1 && tel_last_flags == 3);
        print_packet();
        comau_link_ok = 0;
        wait_sent(2);
        assert(tel_last_flags == 2 && last_packet[5] == 2);
        stop();
        assert(opens == 1 && closes == 1);
    } else if (scenario == 2) {
        /* Invalid configuration, no socket open or data sent. */
        configure(5);
        strcpy(tel_target_ip, "11.1.49.230");
        wait_state(90);
        assert(tel_error_stage == 1 && opens == 0 && sends == 0);
        tel_reset_fault = 1;
        wait_state(0);
        configure(6);
        tel_period_cycles = 0;
        wait_state(90);
        assert(tel_error_stage == 1 && opens == 0);
    } else if (scenario == 3) {
        /* Stop during pending SEND: complete, never start another. */
        send_busy = 3;
        configure(7);
        wait_state(30);
        ProgramCyclic();
        assert(tel_send_fb.status == ERR_FUB_BUSY);
        comau_j1_raw = 99999;
        strcpy(tel_target_ip, "11.1.48.199");
        stop();
        assert(sends == 1 && closes == 1);
        cycles(20);
        assert(sends == 1);
        configure(7);
        wait_state(90); /* no reuse of session in one task lifetime */
        assert(tel_error_stage == 1);
        tel_reset_fault = 1; wait_state(0);
        configure(8); wait_state(10); wait_sent(1); stop();
        assert(opens == 2 && closes == 2);
    } else if (scenario == 4) {
        /* Failed send and short send are faults and close the socket. */
        fail_send = 1;
        configure(9);
        wait_state(90);
        assert(tel_error_stage == 3 && tel_error_code == udpERR_SYSTEM);
        assert(closes == 1 && tel_sent_count == 0);
        tel_reset_fault = 1; wait_state(0);
        fail_send = 0; short_send = 1;
        configure(10);
        wait_state(90);
        assert(tel_error_stage == 3 && tel_error_code == udpERR_SENTLEN);
        assert(closes == 2 && tel_sent_count == 0);
    } else if (scenario == 5) {
        fail_close = 1;
        configure(11); wait_sent(1);
        tel_enable = 0; wait_state(91);
        assert(tel_close_error == udpERR_SYSTEM && tel_socket_ident == 77);
        tel_reset_fault = 1; tel_enable = 1; cycles(30);
        assert(tel_state == 91 && opens == 1 && sends == 1);
    } else if (scenario == 6) {
        send_busy = 110; /* busy timeout = 5 x 20 cycles */
        configure(12);
        wait_state(90);
        assert(tel_error_stage == 3 && tel_error_code == ERR_FUB_BUSY);
        assert(sends == 1 && closes == 1);
        cycles(20); assert(sends == 1);
    } else if (scenario == 7) {
        fail_open = 1;
        configure(13); wait_state(90);
        assert(tel_error_stage == 2 && tel_error_code == udpERR_SOCKET_BIND);
        assert(opens == 0 && sends == 0 && closes == 0);
    } else if (scenario == 8) {
        configure(14);
        wait_state(30); /* snapshot prepared, SEND not yet called */
        stop();
        assert(sends == 0 && closes == 1);
    } else assert(0);
    return 0;
}
