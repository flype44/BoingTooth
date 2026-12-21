/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * Bluetooth UART driver (design P1-hardware.md sections 10 and 11): open and
 * close, baud changes, the loopback self-test, the choice of back end per
 * direction (DMA, interrupts, polling), demotion at run time, and the block
 * API with its service routine. Everything here runs on the BT task, except
 * where hw_private.h says "any context". The registers are reached through
 * hw.u (hw_pl011.c, hw_ns16550.c); only the DMA paths, which exist on the
 * PL011 alone, write its DMACR directly.
 *
 * Completions are only ever reported from hw_service(); the API calls start
 * the hardware or record a request and wake the run loop.
 */

#include <proto/exec.h>
#include <devices/keyboard.h>

#include "hw_private.h"
#include "common/libc_min.h"

#define SELFTEST_PATTERN_LEN    7
#define SELFTEST_IRQ_US         5000
#define SELFTEST_LOOP_US        2000
#define SELFTEST_DMA_US         5000

/* Which self-tests have run since hw_init() (the flags only say how they ended) */
static UBYTE st_irq_done;
static UBYTE st_dma_done;

/* ---- Small helpers ---- */

static void hw_uart_kick(void)
{
    if (hw.task != NULL && hw.sig_kick >= 0)
        Signal(hw.task, 1UL << hw.sig_kick);
}

/* Wait for a HW_UW_* condition, at most us microseconds */
BOOL hw_u_wait(UBYTE cond, ULONG us)
{
    ULONG start = hw_time_us();

    do
    {
        if (hw.u->test(cond))
            return TRUE;
    } while ((ULONG)(hw_time_us() - start) < us);

    return hw.u->test(cond);
}

/* Empty the receive FIFO with the CPU (bounded) */
static void hw_fifo_drain(void)
{
    UWORD guard = 128;

    while (hw.u->test(HW_UW_RX_READY) && guard--)
        (void)hw.u->rx_get();
}

/* Highest reference clock the UART may run from */
static ULONG hw_clock_ceiling(void)
{
    return hw.u->clock_target != 0 ? HW_UART_CLOCK_MAX : hw.plat.uart_clock_dt;
}

/* What P2 may request with the current setup (same rule as hw_power.c) */
static ULONG hw_calc_max_baud(void)
{
    ULONG limit = hw.plat.max_speed != 0 ? hw.plat.max_speed : HW_BAUD_LIMIT;

    if (limit > HW_BAUD_LIMIT)
        limit = HW_BAUD_LIMIT;
    if (limit > hw_clock_ceiling() / 16)
        limit = hw_clock_ceiling() / 16;

    if (!hw.flow_active)
    {
        ULONG cap = (hw.rx_mode == HW_XFER_DMA) ? 460800UL : HW_BAUD_INIT;

        if (limit > cap)
            limit = cap;
    }

    return limit;
}

/* ---- UART initialisation (design 10.3) ---- */

static BTErr hw_uart_hw_init(ULONG baud)
{
    ULONG clock = 0;
    BTErr err;

    if (!hw.u->reset())
        return BTERR_TIMEOUT;

    err = hw.u->clock(baud, &clock);
    if (err != BT_OK)
        return err;

    if (!hw.u->program(clock, baud))
        return BTERR_UNSUPPORTED;

    hw.u->mode(HW_UM_ON);

    hw.baud = baud;
    hw.uart_clock = clock;
    return BT_OK;
}

/* ---- Self-test (design 11.5) ---- */

static void hw_uart_selftest(void)
{
    static const UBYTE pattern[SELFTEST_PATTERN_LEN] = { 0xA5, 0x5A, 0x00, 0xFF, 0x01, 0x80, 0x7E };
    BOOL need_loop, need_irq, need_dma;
    UBYTE buf[16];
    UWORD n;
    ULONG t0;

    if (!(hw.flags & HWF_SELFTEST_DONE))
    {
        st_irq_done = 0;
        st_dma_done = 0;
        hw.flags &= ~(HWF_ST_LOOPBACK | HWF_ST_IRQ | HWF_ST_DMA_TX | HWF_ST_DMA_RX);
    }

    need_loop = !(hw.flags & HWF_SELFTEST_DONE);
    need_irq = hw.irq_attached && !st_irq_done;
    need_dma = hw.dma.mem_raw != NULL && !st_dma_done;

    if ((hw.flags & HWF_SELFTEST_DONE) && !(hw.flags & HWF_ST_LOOPBACK))
        return;                                 /* the UART failed its loopback: nothing else to test */
    if (!need_loop && !need_irq && !need_dma)
        return;

    /* Flow control off, nothing reaches the board */
    hw_gpio_isolate_tx(TRUE);
    hw.u->int_set(0);
    hw.u->mode(HW_UM_ON | HW_UM_LOOP);
    hw_fifo_drain();

    /* 1. CPU loopback */
    if (need_loop)
    {
        hw.u->tx_put(0xA5);
        if (hw_u_wait(HW_UW_RX_READY, SELFTEST_LOOP_US) && (hw.u->rx_get() & 0xFFF) == 0xA5)
            hw.flags |= HWF_ST_LOOPBACK;
        hw.flags |= HWF_SELFTEST_DONE;

        if (!(hw.flags & HWF_ST_LOOPBACK))
            HW_LOG(BTLOG_WARN, "self-test: UART loopback failed, using polling only");
    }

    if (!(hw.flags & HWF_ST_LOOPBACK))
        goto out;

    /* 2. Interrupt: one byte must raise the interrupt and reach the soft ring */
    if (need_irq)
    {
        ULONG before = hw.stats.irq_count;

        hw_pio_rx_reset();
        hw.rx_masked = 0;
        hw.u->int_ack(~0UL);
        hw.u->int_set(HW_UI_RX);
        hw.u->tx_put(0x5A);

        t0 = hw_time_us();
        while ((ULONG)(hw_time_us() - t0) < SELFTEST_IRQ_US && hw.stats.irq_count == before)
            ;
        hw_delay_us(200);                       /* let the handler finish draining */

        hw.u->int_set(0);
        n = hw_pio_rx_copy(buf, sizeof(buf));
        if (hw.stats.irq_count != before && n == 1 && buf[0] == 0x5A)
            hw.flags |= HWF_ST_IRQ;
        else
            HW_LOG(BTLOG_WARN, "self-test: no UART interrupt (%lu served, %u bytes)",
                   (unsigned long)(hw.stats.irq_count - before), (unsigned)n);

        hw_fifo_drain();
        hw.u->int_ack(~0UL);
        hw_pio_rx_reset();
        SetSignal(0, 1UL << hw.sig_kick);
        st_irq_done = 1;
    }

    /* 3. DMA receive: every character, also the last ones below the FIFO
       watermark, must arrive with clean flags */
    if (need_dma)
    {
        ULONG fe = hw.stats.rx_framing, pe = hw.stats.rx_parity, be = hw.stats.rx_break, oe = hw.stats.rx_overrun;
        BOOL ok;
        UBYTE i;

        hw_dma_rx_start();
        for (i = 0; i < SELFTEST_PATTERN_LEN; i++)
            hw.u->tx_put(pattern[i]);

        n = 0;
        t0 = hw_time_us();
        while (n < SELFTEST_PATTERN_LEN && (ULONG)(hw_time_us() - t0) < SELFTEST_DMA_US)
            n = (UWORD)(n + hw_dma_rx_collect(buf + n, (UWORD)(SELFTEST_PATTERN_LEN - n)));

        ok = n == SELFTEST_PATTERN_LEN && memcmp(buf, pattern, SELFTEST_PATTERN_LEN) == 0 &&
             fe == hw.stats.rx_framing && pe == hw.stats.rx_parity && be == hw.stats.rx_break &&
             oe == hw.stats.rx_overrun && !hw.dma.rx_error;

        hw_dma_rx_stop();
        hw_fifo_drain();
        hw.dma.rx_error = 0;

        if (ok)
            hw.flags |= HWF_ST_DMA_RX;
        else
            HW_LOG(BTLOG_WARN, "self-test: DMA receive failed (%u of %u bytes)", (unsigned)n,
                   (unsigned)SELFTEST_PATTERN_LEN);

        /* 4. DMA transmit: the CPU collects the loopback characters */
        {
            UWORD got = 0;
            BOOL done = FALSE;

            HW_WR(UART_DMACR, HW_RD(UART_DMACR) | UART_DMACR_TXDMAE);
            ok = hw_dma_tx_start(pattern, SELFTEST_PATTERN_LEN);

            t0 = hw_time_us();
            while (ok && (ULONG)(hw_time_us() - t0) < SELFTEST_DMA_US)
            {
                if (!done)
                    done = hw_dma_tx_poll();

                while (hw.u->test(HW_UW_RX_READY) && got < sizeof(buf))
                    buf[got++] = (UBYTE)(hw.u->rx_get() & UART_DR_DATA);

                if (done && got >= SELFTEST_PATTERN_LEN)
                    break;
            }

            ok = ok && done && got == SELFTEST_PATTERN_LEN && memcmp(buf, pattern, SELFTEST_PATTERN_LEN) == 0;

            HW_WR(UART_DMACR, HW_RD(UART_DMACR) & ~UART_DMACR_TXDMAE);
            hw.tx.buf = NULL;
            hw.tx.len = 0;
            hw.tx.off = 0;
            hw.dma.tx_error = 0;
            hw_fifo_drain();

            if (ok)
                hw.flags |= HWF_ST_DMA_TX;
            else
                HW_LOG(BTLOG_WARN, "self-test: DMA transmit failed (%u of %u bytes, done %d)", (unsigned)got,
                       (unsigned)SELFTEST_PATTERN_LEN, (int)done);
        }

        st_dma_done = 1;
    }

out:
    hw.u->int_set(0);
    hw.u->mode(HW_UM_ON);
    hw_fifo_drain();
    hw.u->int_ack(~0UL);
    hw_gpio_isolate_tx(FALSE);
}

/* ---- Selection (design 11.6) ---- */

static void hw_uart_select(void)
{
    BOOL dma_ok = !(hw.policy & HW_POLICY_NO_DMA) && hw.dma.mem_raw != NULL;
    BOOL dma_tx = dma_ok && (hw.flags & HWF_ST_DMA_TX);
    BOOL dma_rx = dma_ok && (hw.flags & HWF_ST_DMA_RX);
    BOOL irq_ok = !(hw.policy & HW_POLICY_NO_IRQ) && hw.irq_attached && (hw.flags & HWF_ST_IRQ) &&
                  !(hw.plat.irq_kind == HW_IRQ_ARMCTRL && (hw.policy & HW_POLICY_NO_LEGACY_IRQ));
    ULONG dmacr = 0;

    hw.tx_mode = dma_tx ? HW_XFER_DMA : irq_ok ? HW_XFER_IRQ : HW_XFER_POLL;
    hw.rx_mode = dma_rx ? HW_XFER_DMA : irq_ok ? HW_XFER_IRQ : HW_XFER_POLL;

    /* Release what no direction uses */
    if (hw.tx_mode != HW_XFER_DMA && hw.rx_mode != HW_XFER_DMA)
        hw_dma_teardown();
    if (hw.tx_mode != HW_XFER_IRQ && hw.rx_mode != HW_XFER_IRQ)
        hw_irq_detach();

    hw.umode = (UWORD)(HW_UM_ON | (hw.flow_active ? HW_UM_FLOW : 0));

    if (hw.tx_mode == HW_XFER_DMA)
        dmacr |= UART_DMACR_TXDMAE;
    hw.u->dma_ctl(dmacr);

    hw_pio_rx_reset();
    hw.rx_masked = 0;
    hw.last_rx_us = 0;

    hw.u->mode(hw.umode);

    if (hw.rx_mode == HW_XFER_DMA)
        hw_dma_rx_start();                      /* adds RXDMAE */
    else if (hw.rx_mode == HW_XFER_IRQ)
    {
        Disable();
        hw.u->int_ack(~0UL);
        hw.u->int_set(HW_UI_RX | HW_UI_RXERR);
        Enable();
    }

    hw.max_baud = hw_calc_max_baud();
}

/* ---- Demotion (design 11.7); task context ---- */

static void hw_uart_demote(BOOL tx)
{
    BOOL irq = hw.irq_attached != 0;

    hw.stats.demotions++;

    if (tx)
    {
        HW_WR(UART_DMACR, HW_RD(UART_DMACR) & ~UART_DMACR_TXDMAE);
        hw.dma.tx_error = 0;
        hw.tx_mode = irq ? HW_XFER_IRQ : HW_XFER_POLL;
        HW_LOG(BTLOG_WARN, "DMA transmit error: continuing with %s", irq ? "interrupts" : "polling");

        /* The rest of the block goes out the new way */
        hw.tx.t_start = hw_time_us();
        if (hw.tx.off >= hw.tx.len)
            hw.tx.done = 1;
        else if (irq)
        {
            Disable();
            if (hw_pio_tx_fill(&hw, 0))
                hw.tx.done = 1;
            else
                hw_u_int_enable(HW_UI_TX, TRUE);
            Enable();
        }
    }
    else
    {
        hw_dma_rx_stop();
        hw.dma.rx_error = 0;
        hw_pio_rx_reset();
        hw.rx_masked = 0;
        hw.rx_mode = irq ? HW_XFER_IRQ : HW_XFER_POLL;
        HW_LOG(BTLOG_WARN, "DMA receive error: continuing with %s", irq ? "interrupts" : "polling");

        if (irq)
        {
            Disable();
            hw.u->int_ack(~0UL);
            hw_u_int_enable(HW_UI_RX | HW_UI_RXERR, TRUE);
            Enable();
        }
    }

    hw.max_baud = hw_calc_max_baud();
}

/* ---- Open and close ---- */

static void hw_uart_undo(void)
{
    hw.u->int_set(0);
    hw.u->dma_ctl(0);
    hw_dma_teardown();
    hw_irq_detach();
    hw.u->mode(0);
    hw_timer_close();
    hw_reset_handler_remove();

    if (hw.sig_kick >= 0)
        FreeSignal(hw.sig_kick);
    hw.sig_kick = -1;
    hw.task = NULL;
    hw.tx_mode = HW_XFER_NONE;
    hw.rx_mode = HW_XFER_NONE;
    hw.baud = 0;
}

BTErr hw_uart_open(ULONG baud)
{
    BTErr err;

    if (!(hw.flags & HWF_INIT))
        return BTERR_NOTREADY;
    if (hw.flags & HWF_UART_OPEN)
        return BTERR_BUSY;

    if (baud == 0)
        baud = HW_BAUD_INIT;
    if (baud > HW_BAUD_LIMIT)
        return BTERR_UNSUPPORTED;

    hw.task = FindTask(NULL);
    hw.sig_kick = AllocSignal(-1);
    if (hw.sig_kick < 0)
    {
        hw.task = NULL;
        return BTERR_NOMEM;
    }

    if (!hw_timer_open())
    {
        hw_uart_undo();
        return BTERR_NOMEM;
    }

    if (hw_reset_handler_add() != BT_OK)
        HW_LOG(BTLOG_WARN, "no keyboard reset handler: a reset may leave DMA running");

    memset(&hw.rx, 0, sizeof(hw.rx));
    memset(&hw.tx, 0, sizeof(hw.tx));
    hw.reset_pending = 0;
    hw.flags &= ~(HWF_QUIESCED | HWF_REALTIME);
    hw.realtime = 0;

    hw.flow_active = (hw.plat.flow_wired && !(hw.policy & HW_POLICY_NO_FLOW)) ? 1 : 0;
    if (hw.flow_active)
        hw.flags |= HWF_FLOW_ACTIVE;
    else
        hw.flags &= ~HWF_FLOW_ACTIVE;

    if (hw.plat.soc == HW_SOC_BCM2712)
        hw_bcm2712_setup_uart();
    else
        hw_gpio_setup_uart(hw.flow_active);

    err = hw_uart_hw_init(baud);
    if (err != BT_OK)
    {
        HW_LOG(BTLOG_ERROR, "UART init failed (%ld)", (long)err);
        hw_uart_undo();
        return err;
    }

    if (!(hw.policy & HW_POLICY_NO_DMA))
        hw_dma_setup();
    if (!(hw.policy & HW_POLICY_NO_IRQ))
        hw_irq_attach();

    hw_uart_selftest();
    hw_uart_select();

    hw.flags |= HWF_UART_OPEN;

    HW_LOG(BTLOG_INFO, "%s UART open at %lu baud, TX %s, RX %s, flow control %s", hw.u->name,
           (unsigned long)hw.baud,
           hw.tx_mode == HW_XFER_DMA ? "DMA" : hw.tx_mode == HW_XFER_IRQ ? "interrupts" : "polling",
           hw.rx_mode == HW_XFER_DMA ? "DMA" : hw.rx_mode == HW_XFER_IRQ ? "interrupts" : "polling",
           hw.flow_active ? "on" : "off");

    hw_power_cts_probe();                       /* only if the chip is already powered */
    hw_timer_schedule();
    return BT_OK;
}

void hw_uart_close(void)
{
    if (!(hw.flags & HWF_UART_OPEN))
        return;

    hw.rx.pending = 0;
    hw.tx.busy = 0;
    hw.tx.done = 0;

    hw.u->int_set(0);

    /* Let the transmitter run empty (bounded: a stopped chip holds CTS) */
    if (!(hw.flags & HWF_QUIESCED))
        hw_u_wait(HW_UW_TX_IDLE, 10000);

    hw_uart_undo();

    hw.flags &= ~(HWF_UART_OPEN | HWF_QUIESCED | HWF_REALTIME | HWF_FLOW_ACTIVE);
    hw.realtime = 0;
    hw.flow_active = 0;
    hw.reset_pending = 0;
}

/* ---- Baud rate (design 10.4) ---- */

BTErr hw_uart_set_baud(ULONG baud)
{
    ULONG clock = hw.uart_clock;
    ULONG old_baud = hw.baud;
    ULONG start;
    BOOL need_clock = FALSE;
    BTErr err;

    if (!(hw.flags & HWF_UART_OPEN) || (hw.flags & HWF_QUIESCED))
        return BTERR_NOTREADY;
    if (baud == 0 || baud > HW_BAUD_LIMIT)
        return BTERR_UNSUPPORTED;

    /* 1. Reachable? Nothing is touched if not. */
    if (!hw.u->reachable(clock, baud))
    {
        if (hw.u->clock_target == 0 || !hw.u->reachable(hw.u->clock_target, baud))
            return BTERR_UNSUPPORTED;
        need_clock = TRUE;
    }

    /* 2. Drain the transmitter */
    start = hw_time_us();
    while (hw.tx.busy && !hw_tx_progress())
    {
        if ((ULONG)(hw_time_us() - start) > HW_BAUD_DRAIN_MS * 1000UL)
            return BTERR_TIMEOUT;
        hw_delay_us(100);
    }

    if (!hw_u_wait(HW_UW_TX_IDLE, 10000))
        return BTERR_TIMEOUT;

    /* 3. Hold the peer: RTS deasserted for two characters at the old rate */
    if (hw.flow_active)
    {
        hw.u->mode((UWORD)(hw.umode | HW_UM_HOLD));
        start = (2UL * 10UL * 1000000UL) / (old_baud != 0 ? old_baud : HW_BAUD_INIT);
        hw_delay_us(start < 100 ? 100 : (start > 2000 ? 2000 : start));
    }

    /* 4. Empty the receive FIFO into the current back end */
    if (hw.rx_mode == HW_XFER_DMA)
        hw_u_wait(HW_UW_RX_EMPTY, 1000);
    else
    {
        Disable();
        hw_pio_rx_drain(&hw);
        Enable();
    }

    /* 5. Off */
    hw.u->mode(0);
    hw_u_wait(HW_UW_NOT_BUSY, 1000);

    /* 6. New clock if needed, 7. divisors */
    err = BT_OK;
    if (need_clock)
        err = hw.u->clock(baud, &clock);

    if (err != BT_OK || !hw.u->program(clock, baud))
    {
        if (err == BT_OK)
            err = BTERR_UNSUPPORTED;

        hw.u->program(hw.uart_clock, old_baud);         /* back to what worked */
        hw.u->mode(hw.umode);
        return err;
    }

    /* 8. On */
    hw.uart_clock = clock;
    hw.baud = baud;
    hw.u->mode(hw.umode);
    MMIO_BARRIER();

    HW_LOG(BTLOG_INFO, "UART now %lu baud (clock %lu Hz)", (unsigned long)baud, (unsigned long)clock);
    return BT_OK;
}

/* ---- Block API ---- */

void hw_uart_set_callbacks(HWUartCallback sent, HWUartCallback received)
{
    hw.sent_cb = sent;
    hw.received_cb = received;
}

void hw_uart_send_block(const UBYTE *buf, UWORD len)
{
    if (!(hw.flags & HWF_UART_OPEN) || (hw.flags & HWF_QUIESCED))
        return;

    if (hw.tx.busy)
    {
        hw.stats.proto_errors++;
        HW_LOG(BTLOG_WARN, "send_block while a send is pending");
        return;
    }

    hw.tx.buf = buf;
    hw.tx.len = len;
    hw.tx.off = 0;
    hw.tx.done = 0;
    hw.tx.busy = 1;
    hw.tx.t_start = hw_time_us();
    hw.tx.expect_us = 0;

    if (len == 0)
        hw.tx.done = 1;
    else if (hw.tx_mode == HW_XFER_DMA)
    {
        if (!hw_dma_tx_start(buf, len))
            hw_uart_demote(TRUE);               /* sends the whole block the other way */
    }
    else if (hw.tx_mode == HW_XFER_IRQ)
    {
        Disable();
        if (hw_pio_tx_fill(&hw, 0))
            hw.tx.done = 1;
        else
            hw_u_int_enable(HW_UI_TX, TRUE);
        Enable();
    }
    else
    {
        if (hw_pio_tx_fill(&hw, 200))
            hw.tx.done = 1;
    }

    hw_uart_kick();
}

void hw_uart_receive_block(UBYTE *buf, UWORD len)
{
    if (!(hw.flags & HWF_UART_OPEN) || (hw.flags & HWF_QUIESCED))
        return;

    if (hw.rx.pending)
    {
        hw.stats.proto_errors++;
        HW_LOG(BTLOG_WARN, "receive_block while a receive is pending (replaced)");
    }

    hw.rx.buf = buf;
    hw.rx.len = len;
    hw.rx.got = 0;
    hw.rx.pending = 1;

    hw_uart_kick();
}

void hw_set_realtime(BOOL on)
{
    hw.realtime = on ? 1 : 0;
    if (on)
        hw.flags |= HWF_REALTIME;
    else
        hw.flags &= ~HWF_REALTIME;

    if (hw.flags & HWF_UART_OPEN)
        hw_timer_schedule();
}

/* ---- Run loop hooks ---- */

ULONG hw_signals(void)
{
    ULONG mask = 0;

    if (!(hw.flags & HWF_UART_OPEN))
        return 0;

    if (hw.sig_kick >= 0)
        mask |= 1UL << hw.sig_kick;
    if (hw.tport != NULL)
        mask |= 1UL << hw.tport->mp_SigBit;

    return mask;
}

/* TX part of the service loop: advance the transmitter and report whether the
   block in hw.tx is complete at the hardware level (hw.tx.done). Does not
   call back. Also used by hw_uart_set_baud(). */
BOOL hw_tx_progress(void)
{
    if (!hw.tx.busy)
        return FALSE;

    if (!hw.tx.done)
    {
        if (hw.tx_mode == HW_XFER_DMA)
        {
            if (hw_dma_tx_poll())
                hw.tx.done = 1;
            else if (hw.dma.tx_error)
                hw_uart_demote(TRUE);
        }
        else if (hw.tx_mode == HW_XFER_POLL)
        {
            if (hw_pio_tx_fill(&hw, HW_POLL_TX_SPIN_US))
                hw.tx.done = 1;
        }
        /* HW_XFER_IRQ: the handler sets tx.done */

        if (!hw.tx.done && (ULONG)(hw_time_us() - hw.tx.t_start) > HW_TX_STALL_MS * 1000UL)
        {
            /* The chip stopped reading: report the block as sent, P2's HCI
               timeout recovers */
            hw.stats.tx_timeouts++;
            HW_LOG(BTLOG_ERROR, "TX stalled for %u ms (%u of %u bytes), block abandoned", (unsigned)HW_TX_STALL_MS,
                   (unsigned)hw.tx.off, (unsigned)hw.tx.len);

            if (hw.tx_mode == HW_XFER_IRQ)
            {
                Disable();
                hw_u_int_enable(HW_UI_TX, FALSE);
                Enable();
            }

            hw.tx.done = 1;
        }
    }

    return hw.tx.done != 0;
}

static void hw_reset_answer(void)
{
    if (hw.kreq != NULL)
    {
        hw.kreq->io_Command = KBD_RESETHANDLERDONE;
        DoIO((struct IORequest *)hw.kreq);
    }

    hw.reset_pending = 0;
}

void hw_service(ULONG sigs)
{
    UBYTE i;
    BOOL progress;

    UNUSED(sigs);

    if (!(hw.flags & HWF_UART_OPEN))
        return;

    hw.stats.service_calls++;

    if (hw.t_armed)
        hw_timer_collect();

    if (hw.reset_pending)
    {
        /* The hardware is quiet already; let keyboard.device go on */
        hw_reset_answer();
        return;
    }

    if (hw.flags & HWF_QUIESCED)
        return;

    for (i = 0; i < HW_SERVICE_LOOPS; i++)
    {
        progress = FALSE;

        /* Transmit */
        if (hw_tx_progress())
        {
            hw.tx.busy = 0;
            hw.tx.done = 0;
            hw.stats.tx_bytes += hw.tx.off;
            if (hw.sent_cb != NULL)
                hw.sent_cb();
            progress = TRUE;
        }

        /* Receive */
        if (hw.rx_mode == HW_XFER_POLL)
            hw_pio_rx_drain(&hw);

        if (hw.rx.pending)
        {
            UWORD want = (UWORD)(hw.rx.len - hw.rx.got);
            UWORD n;

            if (hw.rx_mode == HW_XFER_DMA)
            {
                n = hw_dma_rx_collect(hw.rx.buf + hw.rx.got, want);
                if (hw.dma.rx_error)
                    hw_uart_demote(FALSE);
            }
            else
                n = hw_pio_rx_copy(hw.rx.buf + hw.rx.got, want);

            hw.rx.got = (UWORD)(hw.rx.got + n);
            hw.stats.rx_bytes += n;

            if (hw.rx.got == hw.rx.len)
            {
                hw.rx.pending = 0;
                if (hw.received_cb != NULL)
                    hw.received_cb();
                progress = TRUE;
            }
            else if (n != 0)
                progress = TRUE;
        }

        /* Interrupt receive: make room known to the handler */
        if (hw.rx_mode == HW_XFER_IRQ && hw.rx_masked && hw_pio_rx_free() >= HW_SOFTRING_SIZE / 4)
        {
            Disable();
            hw_u_int_enable(HW_UI_RX, TRUE);
            hw.rx_masked = 0;
            Enable();
        }

        if (!progress)
            break;
    }

    if (i == HW_SERVICE_LOOPS)
        hw_uart_kick();                         /* yield to the rest of the run loop */

    if (hw.cts_probe_pending)
        hw_power_cts_probe();

    hw_timer_schedule();
}
