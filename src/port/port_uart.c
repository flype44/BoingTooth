/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * BTstack port, package P2: btstack_uart_t over P1's block API (hw_uart_*),
 * baud preflight, RX-stall accounting and the best-effort "park" of the chip
 * at 115200 before the transport closes on a shared power line.
 */

#include "device/dispatch.h"
#include "common/libc_min.h"
#include "hw/hw.h"

#include <proto/exec.h>

#include "btstack_config.h"
#include "bluetooth.h"
#include "port_internal.h"

static void (*block_received)(void);
static void (*block_sent)(void);
static ULONG  baud_now = 115200;
static BOOL   is_open, park_enabled;
static UWORD  rx_len;                   /* outstanding read length, 0 = none */
static ULONG  rx_since;
static BOOL   rx_is_type;               /* the outstanding read is a packet type byte */
static UBYTE *rx_buf;                   /* buffer of the outstanding read */
static UWORD  bad_types;                /* packet type bytes the controller never sends */
static UBYTE  bad_type_last;
static BOOL   tx_busy;
static BOOL   parking;
static BOOL   park_cmd_active, park_cmd_done;

/* Broadcom packet types of no length (Linux hci_bcm.c BCM_NULL_PKT, BCM_TYPE49_PKT, BCM_TYPE52_PKT) */
#define BCM_NULL_PKT    0x00
#define BCM_TYPE49_PKT  0x31
#define BCM_TYPE52_PKT  0x34

/* Broadcom Update_UART_Baud_Rate to 115200 (same encoding as chipset_bcm) */
static const UBYTE park_cmd[] = { 0x01, 0x18, 0xFC, 0x06, 0x00, 0x00, 0x00, 0xC2, 0x01, 0x00 };

static void pu_hw_received(void)
{
    if (parking) {
        rx_len = 0;
        return;
    }
    if (rx_is_type) {
        UBYTE t = rx_buf != NULL ? rx_buf[0] : HCI_EVENT_PACKET;

        /* A controller sends ACL, SCO and events only. Anything else means H4
           is out of step with the byte stream; H4 drops it and reads the next
           byte as a type, which can lock onto the same wrong offset in every
           answer (issue #3): the supervisor re-opens the transport. */
        if (t == HCI_ACL_DATA_PACKET || t == HCI_SCO_DATA_PACKET || t == HCI_EVENT_PACKET) {
            port_info.rx_packets++;
        } else if (t == BCM_NULL_PKT || t == BCM_TYPE49_PKT || t == BCM_TYPE52_PKT) {
            /* Broadcom packets of no length, which Linux hci_bcm.c accepts and
               drops: a BCM4345C0 sends a NULL byte after every inquiry (measured
               on a CM5 Lite). H4 drops the byte too; no resynchronisation. */
        } else {
            if (bad_types != 0xFFFF)
                bad_types++;
            bad_type_last = t;
        }
    }
    rx_len = 0;
    if (block_received != NULL)
        block_received();
}

static void pu_hw_sent(void)
{
    if (parking && park_cmd_active) {
        park_cmd_done = TRUE;
        return;
    }
    tx_busy = FALSE;
    if (parking)
        return;
    if (block_sent != NULL)
        block_sent();
}

/* ---- park ---------------------------------------------------------------- */

static void pu_pump(ULONG ms)
{
    ULONG t0 = port_time_ms();

    while (port_time_ms() - t0 < ms) {
        ULONG m = hw_signals();

        port_delay_ms(2);
        hw_service(SetSignal(0, m) & m);
    }
}

static void pu_park(void)
{
    ULONG t0 = port_time_ms();

    parking = TRUE;
    /* let a send of the H4 layer finish first (<= 50 ms) */
    while (tx_busy && port_time_ms() - t0 < 50) {
        ULONG m = hw_signals();

        port_delay_ms(2);
        hw_service(SetSignal(0, m) & m);
    }
    if (!tx_busy) {
        park_cmd_active = TRUE;
        park_cmd_done = FALSE;
        hw_uart_send_block(park_cmd, sizeof(park_cmd));
        while (!park_cmd_done && port_time_ms() - t0 < 70) {
            ULONG m = hw_signals();

            port_delay_ms(2);
            hw_service(SetSignal(0, m) & m);
        }
        if (park_cmd_done) {
            /* the chip answers at the old rate, then switches: let it finish */
            pu_pump(30);
        } else {
            BT_LOG(BTLOG_WARN, BTMOD_PORT, "park: command not sent");
        }
        park_cmd_active = FALSE;
    } else {
        BT_LOG(BTLOG_WARN, BTMOD_PORT, "park: transmitter busy, skipped");
    }
    if (hw_uart_set_baud(115200) == BT_OK) {
        baud_now = 115200;
        port_info.baud_current = 115200;
        BT_LOG(BTLOG_INFO, BTMOD_PORT, "chip parked at 115200");
    }
    parking = FALSE;
}

/* ---- btstack_uart_t ------------------------------------------------------ */

static int pu_init(const btstack_uart_config_t *config)
{
    baud_now = config->baudrate;
    hw_uart_set_callbacks(pu_hw_sent, pu_hw_received);
    return 0;
}

static int pu_open(void)
{
    BTErr err;

    hw_uart_set_callbacks(pu_hw_sent, pu_hw_received);
    err = hw_uart_open(baud_now);
    if (err != BT_OK) {
        BT_LOG(BTLOG_ERROR, BTMOD_PORT, "UART open at %lu failed (%s)",
               (unsigned long)baud_now, err_name(err));
        port_info.last_fault = PORT_FAULT_OPEN_FAILED;
        port_info.last_fault_code = 0;
        return -1;
    }
    is_open = TRUE;
    rx_len = 0;
    rx_buf = NULL;
    bad_types = 0;
    tx_busy = FALSE;
    parking = FALSE;
    port_info.baud_current = baud_now;
    port_sup_transport_opened();
    return 0;
}

static int pu_close(void)
{
    if (is_open && park_enabled && baud_now != 115200)
        pu_park();
    hw_uart_close();
    is_open = FALSE;
    rx_len = 0;
    tx_busy = FALSE;
    return 0;
}

static void pu_set_block_received(void (*handler)(void))
{
    block_received = handler;
}

static void pu_set_block_sent(void (*handler)(void))
{
    block_sent = handler;
}

static int pu_set_baudrate(uint32_t baudrate)
{
    BTErr err = hw_uart_set_baud(baudrate);

    if (err != BT_OK) {
        BT_LOG(BTLOG_ERROR, BTMOD_PORT, "UART baud %lu refused (%s)",
               (unsigned long)baudrate, err_name(err));
        return -1;
    }
    baud_now = baudrate;
    port_info.baud_current = baudrate;
    BT_LOG(BTLOG_INFO, BTMOD_PORT, "UART now %lu baud", (unsigned long)baudrate);
    port_notify(PORT_NOTE_BAUD, baudrate);
    return 0;
}

static int pu_set_parity(int parity)
{
    return parity == BTSTACK_UART_PARITY_OFF ? 0 : -1;
}

static int pu_set_flowcontrol(int flowcontrol)
{
    return flowcontrol == BTSTACK_UART_FLOWCONTROL_ON ? 0 : -1;
}

static void pu_receive_block(uint8_t *buffer, uint16_t len)
{
    rx_len = len;
    rx_buf = buffer;
    rx_since = port_time_ms();
    rx_is_type = (len == 1);
    hw_uart_receive_block(buffer, len);
}

static void pu_send_block(const uint8_t *buffer, uint16_t length)
{
    tx_busy = TRUE;
    if (length > 0 && (buffer[0] == HCI_COMMAND_DATA_PACKET || buffer[0] == HCI_ACL_DATA_PACKET ||
                       buffer[0] == HCI_SCO_DATA_PACKET))
        port_info.tx_packets++;
    hw_uart_send_block(buffer, length);
}

static int pu_get_supported_sleep_modes(void)
{
    return 0;
}

static void pu_set_sleep(btstack_uart_sleep_mode_t mode)
{
    (void)mode;
}

static void pu_set_wakeup_handler(void (*handler)(void))
{
    (void)handler;
}

static const btstack_uart_t port_uart = {
    pu_init,
    pu_open,
    pu_close,
    pu_set_block_received,
    pu_set_block_sent,
    pu_set_baudrate,
    pu_set_parity,
    pu_set_flowcontrol,
    pu_receive_block,
    pu_send_block,
    pu_get_supported_sleep_modes,
    pu_set_sleep,
    pu_set_wakeup_handler,
    NULL, NULL, NULL, NULL
};

const btstack_uart_t *port_uart_instance(void)
{
    return &port_uart;
}

/* ---- helpers for the other port files ------------------------------------ */

ULONG port_uart_preflight(void)
{
    static const ULONG rates[] = { 3000000, 2000000, 1500000, 1000000, 921600, 460800, 230400 };
    ULONG best = 115200;
    struct HWInfo hi;
    UBYTE i;

    if (hw_uart_open(115200) != BT_OK) {
        BT_LOG(BTLOG_WARN, BTMOD_PORT, "preflight: UART does not open");
        return best;
    }
    for (i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
        if (hw_uart_set_baud(rates[i]) == BT_OK) {
            best = rates[i];
            break;
        }
    }
    hw_get_info(&hi);
    if (hi.max_baud != 0 && hi.max_baud < best)
        best = hi.max_baud < 115200 ? 115200 : hi.max_baud;
    hw_uart_set_baud(115200);
    hw_uart_close();
    BT_LOG(BTLOG_INFO, BTMOD_PORT, "preflight: UART up to %lu baud", (unsigned long)best);
    return best;
}

void port_uart_force_baud(ULONG baud)
{
    if (is_open) {
        if (hw_uart_set_baud(baud) != BT_OK)
            return;
    }
    baud_now = baud;
    port_info.baud_current = baud;
}

ULONG port_uart_baud(void)
{
    return baud_now;
}

ULONG port_uart_rx_wait_ms(ULONG now)
{
    if (!is_open || rx_len <= 1)
        return 0;
    return now - rx_since;
}

void port_uart_set_park(BOOL enable)
{
    park_enabled = enable;
}

UWORD port_uart_take_bad_types(UBYTE *last)
{
    UWORD n = bad_types;

    bad_types = 0;
    if (last != NULL)
        *last = bad_type_last;
    return n;
}
