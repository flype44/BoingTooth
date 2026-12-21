/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * Programmed I/O: moving characters between the UART FIFOs and memory with
 * the CPU. The polling and the interrupt back end both use it. The receive
 * side is a soft ring with one producer (the interrupt handler, or the
 * polling task) and one consumer (the task); the indices are volatile words,
 * one slot is kept free. Design P1-hardware.md section 11.2.
 *
 * hw_pio_rx_drain() and hw_pio_tx_fill() run in any context: registers and
 * the system timer only, no logging.
 */

#include "hw_private.h"

void hw_pio_rx_drain(struct HWState *hs)
{
    struct HWSoftRing *r = &hs->soft;
    BOOL moved = FALSE;

    while (hs->u->test(HW_UW_RX_READY))
    {
        UWORD head = r->head;
        UWORD next = (UWORD)((head + 1) & HW_SOFTRING_MASK);
        ULONG d;

        if (next == r->tail)
        {
            /* Ring full: stop. With flow control the FIFO fills and RTS
               deasserts; without it the overrun is counted later. */
            hs->stats.rx_ring_full++;
            break;
        }

        d = hs->u->rx_get();

        if (d & UART_DR_ERRORS)
        {
            if (d & UART_DR_FE)
                hs->stats.rx_framing++;
            if (d & UART_DR_PE)
                hs->stats.rx_parity++;
            if (d & UART_DR_OE)
                hs->stats.rx_overrun++;
            if (d & UART_DR_BE)
            {
                hs->stats.rx_break++;
                continue;               /* break characters are dropped */
            }
        }

        r->data[head] = (UBYTE)(d & UART_DR_DATA);
        r->head = next;
        moved = TRUE;
    }

    if (moved)
        hs->last_rx_us = hw_time_us();
}

BOOL hw_pio_tx_fill(struct HWState *hs, ULONG budget_us)
{
    struct HWTxReq *t = &hs->tx;
    ULONG start = 0;

    if (budget_us != 0)
        start = hw_time_us();

    while (t->off < t->len)
    {
        if (hs->u->tx_full())
        {
            /* FIFO full: spin for the budget (polling), or give up (interrupt) */
            if (budget_us == 0 || (ULONG)(hw_time_us() - start) >= budget_us)
                break;
            continue;
        }

        hs->u->tx_put(t->buf[t->off]);
        t->off++;
    }

    return t->off >= t->len;
}

UWORD hw_pio_rx_copy(UBYTE *dst, UWORD max)
{
    struct HWSoftRing *r = &hw.soft;
    UWORD tail = r->tail;
    UWORD head = r->head;
    UWORD n = 0;

    while (n < max && tail != head)
    {
        dst[n++] = r->data[tail];
        tail = (UWORD)((tail + 1) & HW_SOFTRING_MASK);
    }

    r->tail = tail;
    return n;
}

UWORD hw_pio_rx_free(void)
{
    return (UWORD)((hw.soft.tail - hw.soft.head - 1) & HW_SOFTRING_MASK);
}

void hw_pio_rx_reset(void)
{
    hw.soft.head = 0;
    hw.soft.tail = 0;
}
