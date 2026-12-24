/*
 * COMAU full PDO telemetry v3, diagnostic TX ONLY, for review in AS 4.5.
 * No receive FB, no motion command, no write to any mapped I/O.
 * SAMPLE_VALID remains false until the COMAU producer is independently verified.
 * FUB signatures match the AsUDP declarations in the supplied rebelS1 archive.
 */
#include <bur/plctypes.h>
#ifdef _DEFAULT_INCLUDES
#include <AsDefault.h>
#endif
#include <AsUDP.h>
#include <stdint.h>
#include <string.h>
#include "br_telemetry_frame.h"
#include "diagnostic_mapping.h"

enum {
    TEL_IDLE = 0, TEL_OPEN = 10, TEL_OPEN_RESET = 11,
    TEL_WAIT = 20, TEL_SEND = 30, TEL_SEND_RESET = 31,
    TEL_CLOSE = 40, TEL_CLOSE_RESET = 41,
    TEL_FAULT = 90, TEL_CLOSE_LOCKED = 91
};
enum {
    TEL_ERR_CONFIG = 1, TEL_ERR_OPEN = 2,
    TEL_ERR_SEND = 3, TEL_ERR_CLOSE = 4, TEL_ERR_INTERNAL = 5
};
#define TEL_LOCAL_PORT 12053u
#define TEL_DEST_PORT 12052u

/* Strict dotted decimal, bounded to an IEC STRING[15] incl. terminator.
 * The reviewed laboratory IF2 is /24; no broadcast or routed destination. */
static int parse_ipv4(const char *s, unsigned int a[4])
{
    unsigned int octet, index = 0, digits, value;
    for (octet = 0; octet < 4; ++octet) {
        digits = 0; value = 0;
        while (index < 16 && s[index] >= '0' && s[index] <= '9') {
            if (++digits > 3) return 0;
            if (digits > 1 && s[index - digits + 1] == '0') return 0;
            value = value * 10u + (unsigned int)(s[index++] - '0');
            if (value > 255u) return 0;
        }
        if (!digits || index >= 16) return 0;
        a[octet] = value;
        if (octet < 3) {
            if (s[index++] != '.') return 0;
        } else if (s[index] != '\0') return 0;
    }
    return a[0] > 0u && a[0] < 224u && a[0] != 127u &&
           a[3] > 0u && a[3] < 255u;
}

static int configuration_ok(void)
{
    unsigned int src[4], dst[4];
    if (!tel_session || tel_session == tel_last_session ||
        tel_period_cycles < 3u || tel_period_cycles > 1000u ||
        !parse_ipv4((const char *)tel_source_ip, src) ||
        !parse_ipv4((const char *)tel_target_ip, dst))
        return 0;
    return src[0] == dst[0] && src[1] == dst[1] &&
           src[2] == dst[2] && src[3] != dst[3];
}

static void record_fault(UINT stage, UINT code)
{
    /* Preserve first failure; close failures get their own diagnostic. */
    if (!tel_error_stage) {
        tel_error_stage = stage;
        tel_error_code = code;
    }
    tel_enable = 0;
    tel_stop = 1;
}

static void finished(void)
{
    tel_enable = 0;
    tel_stop = 0;
    tel_busy_cycles = 0;
    tel_state = tel_error_stage ? TEL_FAULT : TEL_IDLE;
}

static void begin_close(void)
{
    tel_busy_cycles = 0;
    tel_state = tel_socket_ident ? TEL_CLOSE : TEL_FAULT;
    if (!tel_socket_ident && !tel_error_stage)
        finished();
}

static void busy_tick(UINT stage)
{
    /* Diagnostic timeout only. Do not cancel or mutate an asynchronous FB
     * while BUSY; poll it until terminal status. Inhibit future sends. */
    if (tel_busy_cycles < 0xffffffffu) ++tel_busy_cycles;
    if (tel_busy_cycles >= (UDINT)tel_active_period * 20u)
        record_fault(stage, ERR_FUB_BUSY);
}

/* Read the existing I/O process-image variables. No alternate mapping,
 * no calls of FBComauRobot, no assignment to mapped outputs.
 * Snapshot is diagnostic only; not a synchronized COMAU acquisition. */
static void capture_pdo(void)
{
    tel_plc_to_comau_raw[ 0] = (DINT)Robot.EPLInterface.DI1_I2001Out; /* 0x2001 */
    tel_plc_to_comau_raw[ 1] = (DINT)Robot.EPLInterface.InMotionTypeINT_l2002Out; /* 0x2002 */
    tel_plc_to_comau_raw[ 2] = (DINT)Robot.EPLInterface.InDintPaleteID_l2003Out; /* 0x2003 */
    tel_plc_to_comau_raw[ 3] = (DINT)Robot.EPLInterface.InDintX_l2004Out; /* 0x2004 */
    tel_plc_to_comau_raw[ 4] = (DINT)Robot.EPLInterface.InDintY_l2005Out; /* 0x2005 */
    tel_plc_to_comau_raw[ 5] = (DINT)Robot.EPLInterface.InDintZ_l2006Out; /* 0x2006 */
    tel_plc_to_comau_raw[ 6] = (DINT)Robot.EPLInterface.InDintA_l2007Out; /* 0x2007 */
    tel_plc_to_comau_raw[ 7] = (DINT)Robot.EPLInterface.InDintE_l2008Out; /* 0x2008 */
    tel_plc_to_comau_raw[ 8] = (DINT)Robot.EPLInterface.InDintR_l2009Out; /* 0x2009 */
    tel_plc_to_comau_raw[ 9] = (DINT)Robot.EPLInterface.InDintJoint1_l200AOut; /* 0x200A */
    tel_plc_to_comau_raw[10] = (DINT)Robot.EPLInterface.InDintJoint2_l200BOut; /* 0x200B */
    tel_plc_to_comau_raw[11] = (DINT)Robot.EPLInterface.InDintJoint3_l200COut; /* 0x200C */
    tel_plc_to_comau_raw[12] = (DINT)Robot.EPLInterface.InDintJoint4_l200DOut; /* 0x200D */
    tel_plc_to_comau_raw[13] = (DINT)Robot.EPLInterface.InDintJoint5_l200EOut; /* 0x200E */
    tel_plc_to_comau_raw[14] = (DINT)Robot.EPLInterface.InDintJoint6_l200FOut; /* 0x200F */
    tel_plc_to_comau_raw[15] = (DINT)Robot.EPLInterface.InDintSmth_l2010Out; /* 0x2010 */
    tel_plc_to_comau_raw[16] = (DINT)Robot.EPLInterface.InFlag1_l2011Out; /* 0x2011 */
    tel_plc_to_comau_raw[17] = (DINT)Robot.EPLInterface.InFlag2_l2012Out; /* 0x2012 */
    tel_plc_to_comau_raw[18] = (DINT)Robot.EPLInterface.DI2_I2013Out; /* 0x2013 */
    tel_comau_to_plc_raw[ 0] = (DINT)Robot.EPLInterface.DO1_l2014ln; /* 0x2014 */
    tel_comau_to_plc_raw[ 1] = (DINT)Robot.EPLInterface.OutRealX_l2015ln; /* 0x2015 */
    tel_comau_to_plc_raw[ 2] = (DINT)Robot.EPLInterface.OutRealY_l2016ln; /* 0x2016 */
    tel_comau_to_plc_raw[ 3] = (DINT)Robot.EPLInterface.OutRealZ_l2017ln; /* 0x2017 */
    tel_comau_to_plc_raw[ 4] = (DINT)Robot.EPLInterface.OutRealA_l2018ln; /* 0x2018 */
    tel_comau_to_plc_raw[ 5] = (DINT)Robot.EPLInterface.OutRealE_l2019ln; /* 0x2019 */
    tel_comau_to_plc_raw[ 6] = (DINT)Robot.EPLInterface.OutRealR_l201Aln; /* 0x201A */
    tel_comau_to_plc_raw[ 7] = (DINT)comau_j1_raw; /* 0x201B */
    tel_comau_to_plc_raw[ 8] = (DINT)comau_j2_raw; /* 0x201C */
    tel_comau_to_plc_raw[ 9] = (DINT)comau_j3_raw; /* 0x201D */
    tel_comau_to_plc_raw[10] = (DINT)comau_j4_raw; /* 0x201E */
    tel_comau_to_plc_raw[11] = (DINT)Robot.EPLInterface.OutJoint5Real_l201Fln; /* 0x201F */
    tel_comau_to_plc_raw[12] = (DINT)Robot.EPLInterface.OutJoint6Real_l2020ln; /* 0x2020 */
    tel_comau_to_plc_raw[13] = (DINT)Robot.EPLInterface.OutSmth_l2021ln; /* 0x2021 */
    tel_comau_to_plc_raw[14] = (DINT)Robot.EPLInterface.OutDint1_l2022ln; /* 0x2022 */
    tel_comau_to_plc_raw[15] = (DINT)Robot.EPLInterface.OutDint2_l2023ln; /* 0x2023 */
    tel_comau_to_plc_raw[16] = (DINT)Robot.EPLInterface.OutFlag1_l2024In; /* 0x2024 */
    tel_comau_to_plc_raw[17] = (DINT)Robot.EPLInterface.OutFlag2_l2025In; /* 0x2025 */
    tel_comau_to_plc_raw[18] = (DINT)Robot.EPLInterface.DO2_l2026ln; /* 0x2026 */
    tel_diag_map_mask = (USINT)BR_DIAG_MAP_MASK;
    tel_diag_value_mask = 0;
    if (comau_link_ok) tel_diag_value_mask |= 1u;
    if (comau_module_ok) tel_diag_value_mask |= 2u;
    if (comau_cycle_ok) tel_diag_value_mask |= 4u;
    if (comau_sync_ok) tel_diag_value_mask |= 8u;
    tel_diag_value_mask &= tel_diag_map_mask;
    tel_failed_cycles = (tel_diag_map_mask & 16u) ? comau_failed_cycle_count : 0u;
    tel_task_scans = (UDINT)(uint32_t)(tel_task_scans + 1u);
}

static int make_packet(void)
{
    int32_t tx[BR_TEL_CHANNELS], rx[BR_TEL_CHANNELS];
    unsigned i;
    uint8_t flags = 0;
    for (i = 0; i < BR_TEL_CHANNELS; ++i) {
        tx[i] = (int32_t)tel_plc_to_comau_raw[i];
        rx[i] = (int32_t)tel_comau_to_plc_raw[i];
    }
    flags = (uint8_t)(tel_diag_value_mask & 3u);
    /* No SAMPLE_VALID: the real COMAU cyclic producer is not yet verified. */
    tel_last_flags = (USINT)flags;
    return br_tel_encode((uint8_t *)tel_packet, (uint32_t)tel_active_session,
                         (uint32_t)tel_sequence, flags, tx, rx,
                         (uint8_t)tel_diag_map_mask, (uint8_t)tel_diag_value_mask,
                         (uint32_t)tel_failed_cycles, (uint32_t)tel_task_scans);
}

void _INIT ProgramInit(void)
{
    /* Non-retained manual enable and session; no traffic on boot. */
    tel_enable = 0;
    tel_reset_fault = 0;
    tel_session = 0;
    tel_state = TEL_IDLE;
    tel_error_stage = tel_error_code = tel_close_error = 0;
    tel_busy_cycles = tel_sent_count = tel_sequence = tel_last_session = 0;
    tel_last_flags = 0;
    tel_task_scans = tel_failed_cycles = 0;
    tel_diag_map_mask = tel_diag_value_mask = 0;
    tel_socket_ident = 0;
    tel_countdown = 0;
    tel_stop = tel_open_started = tel_send_started = 0;
    tel_open_fb.enable = 0;
    UdpOpen(&tel_open_fb);
    tel_send_fb.enable = 0;
    UdpSend(&tel_send_fb);
    tel_close_fb.enable = 0;
    UdpClose(&tel_close_fb);
}

void _CYCLIC ProgramCyclic(void)
{
    capture_pdo();
    if (tel_state != TEL_IDLE && tel_state != TEL_FAULT &&
        tel_state != TEL_CLOSE_LOCKED && !tel_enable) tel_stop = 1;
    if (tel_countdown) --tel_countdown;

    switch (tel_state) {
    case TEL_IDLE:
        if (!tel_enable) {
            tel_reset_fault = 0;
            break;
        }
        if (!configuration_ok()) {
            record_fault(TEL_ERR_CONFIG, 1u);
            finished();
            break;
        }
        /* Freeze pointers and values for the entire socket session.
         * Changes to operator config take effect only after new start. */
        memcpy(tel_active_source, tel_source_ip, sizeof(tel_active_source));
        memcpy(tel_active_target, tel_target_ip, sizeof(tel_active_target));
        tel_active_session = tel_session;
        tel_last_session = tel_session;
        tel_active_period = tel_period_cycles;
        tel_sequence = tel_sent_count = tel_busy_cycles = 0;
        tel_countdown = 0;
        tel_stop = tel_open_started = 0;
        tel_state = TEL_OPEN;
        break;

    case TEL_OPEN:
        if (tel_stop && !tel_open_started) { finished(); break; }
        if (!tel_open_started) {
            tel_open_fb.pIfAddr = (UDINT)&tel_active_source[0];
            tel_open_fb.port = TEL_LOCAL_PORT;
            tel_open_fb.options = 0;
            tel_open_fb.enable = 1;
            tel_open_started = 1;
        }
        UdpOpen(&tel_open_fb);
        if (tel_open_fb.status == ERR_FUB_BUSY) {
            busy_tick(TEL_ERR_OPEN);
            break;
        }
        if (tel_open_fb.status == 0 && tel_open_fb.ident != udpINVALID_IDENT)
            tel_socket_ident = tel_open_fb.ident;
        else
            record_fault(TEL_ERR_OPEN, tel_open_fb.status ? tel_open_fb.status : 2u);
        tel_state = TEL_OPEN_RESET;
        break;

    case TEL_OPEN_RESET:
        tel_open_fb.enable = 0;
        UdpOpen(&tel_open_fb);
        tel_busy_cycles = 0;
        if (tel_stop || !tel_socket_ident) begin_close();
        else tel_state = TEL_WAIT;
        break;

    case TEL_WAIT:
        if (tel_stop) { begin_close(); break; }
        if (tel_countdown) break;
        if (!make_packet()) {
            record_fault(TEL_ERR_INTERNAL, 1u);
            begin_close();
            break;
        }
        tel_countdown = tel_active_period;
        tel_send_started = 0;
        tel_busy_cycles = 0;
        tel_state = TEL_SEND;
        break;

    case TEL_SEND:
        /* A disabled task may complete a previously started datagram but
         * must not start another. Buffer remains stable until terminal. */
        if (tel_stop && !tel_send_started) { begin_close(); break; }
        if (!tel_send_started) {
            tel_send_fb.ident = tel_socket_ident;
            tel_send_fb.pHost = (UDINT)&tel_active_target[0];
            tel_send_fb.port = TEL_DEST_PORT;
            tel_send_fb.pData = (UDINT)&tel_packet[0];
            tel_send_fb.datalen = BR_TEL_SIZE;
            tel_send_fb.flags = 0;
            tel_send_fb.enable = 1;
            tel_send_started = 1;
        }
        UdpSend(&tel_send_fb);
        if (tel_send_fb.status == ERR_FUB_BUSY) {
            busy_tick(TEL_ERR_SEND);
            break;
        }
        if (tel_send_fb.status == 0 && tel_send_fb.sentlen == BR_TEL_SIZE) {
            tel_sent_count = (UDINT)(uint32_t)(tel_sent_count + 1u);
            tel_sequence = (UDINT)(uint32_t)(tel_sequence + 1u);
        } else {
            record_fault(TEL_ERR_SEND,
                         tel_send_fb.status ? tel_send_fb.status : udpERR_SENTLEN);
        }
        tel_state = TEL_SEND_RESET;
        break;

    case TEL_SEND_RESET:
        tel_send_fb.enable = 0;
        UdpSend(&tel_send_fb);
        tel_busy_cycles = 0;
        if (tel_stop) begin_close();
        else tel_state = TEL_WAIT;
        break;

    case TEL_CLOSE:
        tel_close_fb.ident = tel_socket_ident;
        tel_close_fb.enable = 1;
        UdpClose(&tel_close_fb);
        if (tel_close_fb.status == ERR_FUB_BUSY) {
            busy_tick(TEL_ERR_CLOSE);
            break;
        }
        tel_close_error = tel_close_fb.status;
        if (tel_close_error == 0) tel_socket_ident = 0;
        else record_fault(TEL_ERR_CLOSE, tel_close_error);
        tel_state = TEL_CLOSE_RESET;
        break;

    case TEL_CLOSE_RESET:
        tel_close_fb.enable = 0;
        UdpClose(&tel_close_fb);
        if (tel_close_error) {
            /* Uncertain socket ownership: no automatic retry/re-open. */
            tel_enable = 0;
            tel_state = TEL_CLOSE_LOCKED;
        } else finished();
        break;

    case TEL_FAULT:
        if (!tel_enable && tel_reset_fault && !tel_socket_ident) {
            tel_error_stage = tel_error_code = tel_close_error = 0;
            tel_reset_fault = 0;
            tel_state = TEL_IDLE;
        } else tel_enable = 0;
        break;

    case TEL_CLOSE_LOCKED:
        /* Needs technician review of AsUDP/runtime; no reopen from Watch. */
        tel_enable = 0;
        tel_reset_fault = 0;
        break;

    default:
        record_fault(TEL_ERR_INTERNAL, 2u);
        /* Unexpected state: ownership/in-flight call unknown. Lock. */
        tel_state = TEL_CLOSE_LOCKED;
        break;
    }
}

void _EXIT ProgramExit(void)
{
    /* Do not spin/block in _EXIT. Normal stop must be performed while
     * cyclic task runs: tel_enable=FALSE, wait for TEL_IDLE or fault.
     * If there is no in-flight operation, attempt best-effort close.
     * AsUDP close is asynchronous; one _EXIT call is not a guarantee. */
    tel_enable = 0;
    if (tel_socket_ident && (tel_state == TEL_WAIT ||
        tel_state == TEL_OPEN_RESET || tel_state == TEL_SEND_RESET)) {
        tel_close_fb.ident = tel_socket_ident;
        tel_close_fb.enable = 1;
        UdpClose(&tel_close_fb);
    }
}
