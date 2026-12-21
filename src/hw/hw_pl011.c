/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * The ARM PL011 UART0 of the BCM2837 and BCM2711 behind struct HWUartOps
 * (hw_private.h). The baud clock comes from the firmware (hw_clock.c); the
 * FIFO, the flow control and the interrupt mask are the PL011's own.
 */

#include <proto/exec.h>

#include "hw_private.h"

static BOOL pl_identify(void)
{
    ULONG id0, id1, part;

    /*
     * Part number 0x011 in PeriphID0/1. On the BCM2711 (Pi 4 B, CM4) the
     * PrimeCell ID registers read 0 while the UART itself answers; there the
     * UART node's arm,primecell-periphid decides, as it does for Linux. A part
     * number other than 0 is never overridden.
     */
    id0 = HW_RD(UART_PERIPHID0) & 0xFFUL;
    id1 = HW_RD(UART_PERIPHID1) & 0xFUL;
    part = (id1 << 8) | id0;
    if (part == 0 && hw.plat.dt_periphid != 0)
    {
        part = hw.plat.dt_periphid & 0xFFFUL;
        HW_LOG(BTLOG_INFO, "PL011 ID registers read 0; device tree arm,primecell-periphid 0x%08lx used",
               (unsigned long)hw.plat.dt_periphid);
    }
    if (part != UART_PART_PL011)
    {
        HW_LOG(BTLOG_ERROR, "no PL011 at 0x%08lx (part 0x%03lx)", (unsigned long)hw.plat.uart_cpu,
               (unsigned long)part);
        return FALSE;
    }
    return TRUE;
}

static BOOL pl_was_enabled(void)
{
    return (HW_RD(UART_CR) & UART_CR_UARTEN) != 0;
}

static BOOL pl_test(UBYTE cond)
{
    ULONG fr = HW_RD(UART_FR);

    switch (cond)
    {
        case HW_UW_NOT_BUSY:
            return !(fr & UART_FR_BUSY);
        case HW_UW_TX_IDLE:
            return (fr & (UART_FR_TXFE | UART_FR_BUSY)) == UART_FR_TXFE;
        case HW_UW_RX_EMPTY:
            return (fr & UART_FR_RXFE) != 0;
        default:
            return !(fr & UART_FR_RXFE);
    }
}

static BOOL pl_reset(void)
{
    HW_WR(UART_IMSC, 0);
    HW_WR(UART_DMACR, 0);
    HW_WR(UART_CR, 0);

    if (!hw_u_wait(HW_UW_NOT_BUSY, 10000))
        return FALSE;

    HW_WR(UART_LCRH, 0);                        /* flushes both FIFOs */
    HW_WR(UART_ICR, UART_INT_ALL);
    HW_WR(UART_RSRECR, 0);
    return TRUE;
}

static BTErr pl_clock(ULONG baud, ULONG *clock)
{
    return hw_uart_clock_ensure(baud, clock);
}

static BOOL pl_reachable(ULONG clock, ULONG baud)
{
    return hw_baud_divisors(clock, baud, NULL, NULL, NULL);
}

static BOOL pl_program(ULONG clock, ULONG baud)
{
    UWORD ibrd;
    UBYTE fbrd;

    if (!hw_baud_divisors(clock, baud, &ibrd, &fbrd, NULL))
        return FALSE;

    HW_WR(UART_IBRD, ibrd);
    HW_WR(UART_FBRD, fbrd);
    HW_WR(UART_LCRH, UART_LCRH_8N1_FIFO);       /* written last: it latches the divisors */
    HW_WR(UART_IFLS, UART_IFLS_HALF);
    return TRUE;
}

static void pl_mode(UWORD um)
{
    ULONG cr = 0;

    if (um & HW_UM_ON)
    {
        cr = UART_CR_UARTEN | UART_CR_TXE | UART_CR_RXE;
        if (um & HW_UM_LOOP)
            cr |= UART_CR_LBE;
        if (um & HW_UM_FLOW)
            cr |= (um & HW_UM_HOLD) ? UART_CR_CTSEN : (UART_CR_RTSEN | UART_CR_CTSEN);
        else if ((um & HW_UM_RTS) && !(um & HW_UM_HOLD))
            cr |= UART_CR_RTS;
    }
    HW_WR(UART_CR, cr);
}

static ULONG pl_rx_get(void)
{
    return HW_RD(UART_DR);
}

static BOOL pl_tx_full(void)
{
    return (HW_RD(UART_FR) & UART_FR_TXFF) != 0;
}

static void pl_tx_put(UBYTE c)
{
    HW_WR(UART_DR, c);
}

static BOOL pl_cts(void)
{
    return (HW_RD(UART_FR) & UART_FR_CTS) != 0;
}

static void pl_int_set(UWORD ui)
{
    ULONG imsc = 0;

    if (ui & HW_UI_RX)
        imsc |= UART_INT_RXIM | UART_INT_RTIM;
    if (ui & HW_UI_RXERR)
        imsc |= UART_INT_OEIM | UART_INT_BEIM;
    if (ui & HW_UI_TX)
        imsc |= UART_INT_TXIM;
    if (imsc == 0)
        HW_WR(UART_ICR, UART_INT_ALL);          /* nothing stays pending behind a closed mask */
    HW_WR(UART_IMSC, imsc);
}

static UWORD pl_int_get(void)
{
    ULONG imsc = HW_RD(UART_IMSC);
    UWORD ui = 0;

    if (imsc & (UART_INT_RXIM | UART_INT_RTIM))
        ui |= HW_UI_RX;
    if (imsc & (UART_INT_OEIM | UART_INT_BEIM))
        ui |= HW_UI_RXERR;
    if (imsc & UART_INT_TXIM)
        ui |= HW_UI_TX;
    return ui;
}

static ULONG pl_int_raw(void)
{
    return HW_RD(UART_MIS);
}

static UWORD pl_int_sources(ULONG mis)
{
    UWORD ui = 0;

    if (mis & UART_INT_RX_ANY)
        ui |= HW_UI_RX;
    if (mis & UART_INT_TXIM)
        ui |= HW_UI_TX;
    return ui;
}

static void pl_int_ack(ULONG mis)
{
    /* RX and TX levels clear by themselves; the others need ICR. ~0: clear all. */
    HW_WR(UART_ICR, mis == ~0UL ? UART_INT_ALL : (mis & UART_INT_EDGE));
}

static void pl_dma_ctl(ULONG dmacr)
{
    HW_WR(UART_DMACR, dmacr);
}

const struct HWUartOps hw_pl011_ops =
{
    "PL011",
    pl_identify,
    pl_was_enabled,
    pl_reset,
    pl_clock,
    pl_reachable,
    pl_program,
    pl_mode,
    pl_test,
    pl_rx_get,
    pl_tx_full,
    pl_tx_put,
    pl_cts,
    pl_int_set,
    pl_int_get,
    pl_int_raw,
    pl_int_sources,
    pl_int_ack,
    pl_dma_ctl,
    HW_UART_CLOCK_TARGET,
};
