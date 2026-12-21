/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * The Bluetooth UART of the BCM2712 (brcm,bcm7271-uart) behind struct
 * HWUartOps (hw_private.h): a 16550 with 32-byte FIFOs and automatic RTS/CTS
 * (MCR.AFE), registers 32 bits wide at a stride of 4. Linux drives it as a
 * plain 8250 (8250_bcm7271.c without its DMA regions, PORT_BCM7271 in
 * 8250_port.c). Its clock is fixed (the device tree's clock-frequency, 96 MHz
 * on a CM5): 3, 2, 1.5 and 1 Mbaud and 460800 are exact, 921600 cannot be
 * reached.
 *
 * Differences from the PL011 that matter here:
 * - reading LSR clears its error bits: every read goes through ns_lsr(),
 *   which keeps them for the next character ns_rx_get() returns;
 * - there is no "transmit FIFO full" bit: the free room is counted from the
 *   last time LSR said the FIFO was empty;
 * - an interrupt can say "character timeout" with no data (Linux
 *   8250_port.c, UART_BUG_THRE aside): a dummy read of RBR clears it;
 * - the divisor latch shares its addresses with RBR/THR and IER, so the
 *   divisors are written with interrupts disabled.
 */

#include <proto/exec.h>

#include "hw_private.h"

static UBYTE ns_lsr_errors;             /* error bits of LSR not yet given to a character */
static UBYTE ns_tx_room;                /* characters THR still takes */

static ULONG ns_lsr(void)
{
    ULONG lsr = HW_RD(NS_LSR) & 0xFFUL;

    ns_lsr_errors |= (UBYTE)(lsr & NS_LSR_ERRORS);
    return lsr;
}

static BOOL ns_identify(void)
{
    ULONG saved = HW_RD(NS_SCR) & 0xFFUL;
    BOOL ok;

    /* Nothing behind the address reads all ones; the scratch register keeps
       what is written to it */
    HW_WR(NS_SCR, 0xA5);
    ok = (HW_RD(NS_SCR) & 0xFFUL) == 0xA5;
    HW_WR(NS_SCR, 0x5A);
    ok = ok && (HW_RD(NS_SCR) & 0xFFUL) == 0x5A && (HW_RD(NS_LSR) & 0xFFUL) != 0xFF;
    HW_WR(NS_SCR, saved);

    if (!ok)
        HW_LOG(BTLOG_ERROR, "no 16550 at 0x%08lx (scratch register test failed)", (unsigned long)hw.plat.uart_cpu);
    return ok;
}

static BOOL ns_was_enabled(void)
{
    /* 0 after reset; Linux leaves 8N1 and its interrupts */
    return (HW_RD(NS_LCR) & 0x7FUL) != 0 || (HW_RD(NS_IER) & 0x0FUL) != 0;
}

static BOOL ns_test(UBYTE cond)
{
    ULONG lsr = ns_lsr();

    switch (cond)
    {
        case HW_UW_NOT_BUSY:
        case HW_UW_TX_IDLE:
            return (lsr & NS_LSR_TEMT) != 0;
        case HW_UW_RX_EMPTY:
            return !(lsr & NS_LSR_DR);
        default:
            return (lsr & NS_LSR_DR) != 0;
    }
}

static BOOL ns_reset(void)
{
    UWORD guard = 64;

    HW_WR(NS_IER, 0);
    HW_WR(NS_MCR, 0);                           /* RTS deasserted, AFE off: nothing holds the transmitter */
    if (!hw_u_wait(HW_UW_TX_IDLE, 10000))
        return FALSE;

    HW_WR(NS_LCR, NS_LCR_8N1);
    HW_WR(NS_FCR, NS_FCR_ENABLE | NS_FCR_CLR_RX | NS_FCR_CLR_TX | NS_FCR_TRIG_16);
    while ((ns_lsr() & NS_LSR_DR) && guard--)
        (void)HW_RD(NS_RBR);
    (void)HW_RD(NS_IIR);
    (void)HW_RD(NS_MSR);

    ns_lsr_errors = 0;
    ns_tx_room = 0;
    return TRUE;
}

/* Divisor for clock and baud, 0 if out of tolerance */
static ULONG ns_divisor(ULONG clock, ULONG baud)
{
    ULONG div, actual, diff;

    if (clock == 0 || baud == 0 || baud > clock / 16)
        return 0;

    div = (clock + 8UL * baud) / (16UL * baud);
    if (div == 0 || div > 0xFFFFUL)
        return 0;

    actual = clock / (16UL * div);
    diff = actual > baud ? actual - baud : baud - actual;
    if (diff > baud * HW_BAUD_TOLERANCE_PERMILLE / 1000UL)        /* baud <= 3 Mbaud: no overflow */
        return 0;

    return div;
}

static BOOL ns_reachable(ULONG clock, ULONG baud)
{
    return ns_divisor(clock, baud) != 0;
}

static BTErr ns_clock(ULONG baud, ULONG *clock)
{
    *clock = hw.plat.uart_clock_dt;
    return ns_divisor(*clock, baud) != 0 ? BT_OK : BTERR_UNSUPPORTED;
}

static BOOL ns_program(ULONG clock, ULONG baud)
{
    ULONG div = ns_divisor(clock, baud);

    if (div == 0)
        return FALSE;

    Disable();
    HW_WR(NS_LCR, NS_LCR_DLAB | NS_LCR_8N1);
    HW_WR(NS_DLL, div & 0xFFUL);
    HW_WR(NS_DLM, div >> 8);
    HW_WR(NS_LCR, NS_LCR_8N1);
    Enable();

    HW_WR(NS_FCR, NS_FCR_ENABLE | NS_FCR_TRIG_16);
    return TRUE;
}

static void ns_mode(UWORD um)
{
    ULONG mcr = 0;

    /* The 16550 cannot be switched off: "off" leaves RTS deasserted */
    if (um & HW_UM_ON)
    {
        mcr = NS_MCR_DTR;
        if (um & HW_UM_LOOP)
            mcr |= NS_MCR_LOOP;
        if (um & HW_UM_FLOW)
            mcr |= (um & HW_UM_HOLD) ? NS_MCR_AFE : (NS_MCR_AFE | NS_MCR_RTS);    /* AFE + RTS: auto RTS */
        else if ((um & HW_UM_RTS) && !(um & HW_UM_HOLD))
            mcr |= NS_MCR_RTS;
    }
    HW_WR(NS_MCR, mcr);
}

static ULONG ns_rx_get(void)
{
    ULONG d, e;

    (void)ns_lsr();
    d = HW_RD(NS_RBR) & UART_DR_DATA;
    e = ns_lsr_errors;
    ns_lsr_errors = 0;

    if (e & NS_LSR_OE)
        d |= UART_DR_OE;
    if (e & NS_LSR_PE)
        d |= UART_DR_PE;
    if (e & NS_LSR_FE)
        d |= UART_DR_FE;
    if (e & NS_LSR_BI)
        d |= UART_DR_BE;
    return d;
}

static BOOL ns_tx_full(void)
{
    if (ns_tx_room == 0 && (ns_lsr() & NS_LSR_THRE))
        ns_tx_room = NS_FIFO_SIZE;
    return ns_tx_room == 0;
}

static void ns_tx_put(UBYTE c)
{
    HW_WR(NS_THR, c);
    if (ns_tx_room != 0)
        ns_tx_room--;
}

static BOOL ns_cts(void)
{
    return (HW_RD(NS_MSR) & NS_MSR_CTS) != 0;
}

static void ns_int_set(UWORD ui)
{
    ULONG ier = 0;

    if (ui & HW_UI_RX)
        ier |= NS_IER_RDI;
    if (ui & HW_UI_RXERR)
        ier |= NS_IER_RLSI;
    if (ui & HW_UI_TX)
        ier |= NS_IER_THRI;
    HW_WR(NS_IER, ier);
}

static UWORD ns_int_get(void)
{
    ULONG ier = HW_RD(NS_IER);
    UWORD ui = 0;

    if (ier & NS_IER_RDI)
        ui |= HW_UI_RX;
    if (ier & NS_IER_RLSI)
        ui |= HW_UI_RXERR;
    if (ier & NS_IER_THRI)
        ui |= HW_UI_TX;
    return ui;
}

/* IIR in bits 0..7, LSR in bits 8..15, bit 16 set: never 0 when pending */
static ULONG ns_int_raw(void)
{
    ULONG iir = HW_RD(NS_IIR) & 0xFFUL;
    ULONG lsr;

    if (iir & NS_IIR_NO_INT)
        return 0;

    lsr = ns_lsr();
    if ((iir & NS_IIR_ID) == NS_IIR_TIMEOUT && !(lsr & NS_LSR_DR))
        (void)HW_RD(NS_RBR);                    /* timeout without data: clear it */

    return 0x10000UL | (lsr << 8) | iir;
}

static UWORD ns_int_sources(ULONG raw)
{
    ULONG id = raw & NS_IIR_ID;
    ULONG lsr = (raw >> 8) & 0xFFUL;
    UWORD ui = 0;

    if ((lsr & NS_LSR_DR) || id == NS_IIR_RDA || id == NS_IIR_TIMEOUT || id == NS_IIR_RLS)
        ui |= HW_UI_RX;
    /* IIR names one source at a time: THRE may hide behind a receive one */
    if (id == NS_IIR_THRE || ((lsr & NS_LSR_THRE) && (HW_RD(NS_IER) & NS_IER_THRI)))
        ui |= HW_UI_TX;
    return ui;
}

static void ns_int_ack(ULONG raw)
{
    UNUSED(raw);                                /* reading IIR, LSR and RBR clears the sources */
}

static void ns_dma_ctl(ULONG dmacr)
{
    UNUSED(dmacr);                              /* no DMA on this UART */
}

const struct HWUartOps hw_ns16550_ops =
{
    "16550",
    ns_identify,
    ns_was_enabled,
    ns_reset,
    ns_clock,
    ns_reachable,
    ns_program,
    ns_mode,
    ns_test,
    ns_rx_get,
    ns_tx_full,
    ns_tx_put,
    ns_cts,
    ns_int_set,
    ns_int_get,
    ns_int_raw,
    ns_int_sources,
    ns_int_ack,
    ns_dma_ctl,
    0,
};
