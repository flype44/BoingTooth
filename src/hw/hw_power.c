/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * Chip power (BT_REG_ON): the GPIO expander behind the firmware mailbox, a
 * SoC GPIO or the BCM2712 gio block, the shared-line rule, and the CTS probe
 * that confirms the flow control lines (design P1-hardware.md section 8).
 *
 * The chip must see RTS deasserted while BT_REG_ON rises: with RTS asserted a
 * Broadcom chip starts in its autobaud boot mode and then answers HCI_Reset
 * and the download commands only (measured on a CM5 Lite; Linux hci_bcm.c
 * bcm_open() deasserts RTS around the power-on for the same reason). While
 * the UART is open, RTS is held for the power-on.
 *
 * A line that Bluetooth shares with Wi-Fi (Raspberry Pi 3A+) is raised and
 * never lowered: lowering it would also cut the Wi-Fi chip.
 */

#include <proto/exec.h>

#include "hw_private.h"

/* Physical level of a line for "on" */
static BOOL hw_power_level(const struct HWPowerLine *l, BOOL on)
{
    return l->active_high ? on : !on;
}

/* TRUE if the line is read and is at its "on" level */
static BOOL hw_power_line_get(const struct HWPowerLine *l, BOOL *on)
{
    BOOL level;

    if (l->kind == HW_PWR_EXPANDER)
    {
        ULONG state;

        if (!hw_mbox_exp_get(l->pin, &state))
            return FALSE;
        level = state != 0;
    }
    else if (l->kind == HW_PWR_SOCGPIO)
        level = hw_gpio_read(l->pin);
    else if (l->kind == HW_PWR_GIO)
        level = hw_gio_read(l->pin);
    else
        return FALSE;

    *on = (level == hw_power_level(l, TRUE));
    return TRUE;
}

static BTErr hw_power_line_set(const struct HWPowerLine *l, BOOL on)
{
    BOOL level = hw_power_level(l, on);

    if (l->kind == HW_PWR_EXPANDER)
        return hw_mbox_exp_set(l->pin, level ? 1UL : 0UL) ? BT_OK : BTERR_HWFAIL;

    if (l->kind == HW_PWR_SOCGPIO)
    {
        /* Level before function: no glitch when the pin becomes an output */
        hw_gpio_write(l->pin, level);
        hw_gpio_set_function(l->pin, GPIO_FSEL_OUTPUT);
        return BT_OK;
    }

    if (l->kind == HW_PWR_GIO)
    {
        hw_gio_write(l->pin, level);            /* level before direction */
        return BT_OK;
    }

    return BTERR_HWFAIL;
}

/* P1 T3: the state of expander pins 0..7 around a power change, to see which line
   brings the chip up and whether a set the firmware did not confirm took effect.
   '-' = could not be read. */
static void hw_power_log_pins(const char *when)
{
    char buf[9];
    UBYTE pin;
    ULONG state;

    for (pin = 0; pin < 8; pin++)
    {
        if (!hw_mbox_exp_get(pin, &state))
            buf[pin] = '-';
        else
            buf[pin] = state ? '1' : '0';
    }
    buf[8] = '\0';
    HW_LOG(BTLOG_INFO, "power: expander pins 0..7 %s: %s", when, buf);
}

static BOOL hw_power_uses_expander(void)
{
    return hw.plat.power.kind == HW_PWR_EXPANDER || hw.plat.power_alt.kind == HW_PWR_EXPANDER;
}

BOOL hw_power_shared(void)
{
    return hw.plat.power.shared || hw.plat.power_alt.kind != HW_PWR_NONE;
}

BTErr hw_power(BOOL on)
{
    const struct HWPowerLine *pri = &hw.plat.power;
    const struct HWPowerLine *alt = &hw.plat.power_alt;
    BOOL changed = FALSE;
    BOOL cur = FALSE;
    BTErr err = BT_OK;

    if (!(hw.flags & HWF_INIT))
        return BTERR_NOTREADY;

    ObtainSemaphore(&hw.guard);

    /* RTS deasserted while the line rises (see above); a closed UART has it so */
    if (on && (hw.flags & HWF_UART_OPEN) && !(hw.flags & HWF_QUIESCED))
        hw.u->mode((UWORD)(hw.umode | HW_UM_HOLD));

    if (on)
    {
        /* The oscillator before the line goes high (hci_bcm does the same) */
        hw_lpo_ensure();

        if (hw_power_uses_expander())
            hw_power_log_pins("before power-on");

        /* A line that cannot be read is treated as low and set anyway; only a
           failed set is an error */
        if (!hw_power_line_get(pri, &cur))
            cur = FALSE;
        else if (cur && hw.power_state == HW_PSTATE_UNKNOWN)
            hw.flags |= HWF_POWER_WAS_ON;       /* high before our first power-on */

        if (!cur)
        {
            err = hw_power_line_set(pri, TRUE);
            if (err == BT_OK)
                changed = TRUE;
            else
            {
                hw.power_state = HW_PSTATE_UNKNOWN;
                HW_LOG(BTLOG_ERROR, "power: cannot raise the power line");
                if (hw_power_uses_expander())
                    hw_power_log_pins("after the failed power-on");
            }
        }

        /* Second candidate (3A+): raised too, only a warning if it fails */
        if (err == BT_OK && alt->kind != HW_PWR_NONE)
        {
            BOOL alt_on = FALSE;

            if (hw_power_line_get(alt, &alt_on) && alt_on)
                hw.power_alt_raised = 1;
            else if (hw_power_line_set(alt, TRUE) == BT_OK)
            {
                hw.power_alt_raised = 1;
                changed = TRUE;
            }
            else
                HW_LOG(BTLOG_WARN, "power: cannot raise the second power line");

            if (hw.power_alt_raised)
                hw.flags |= HWF_POWER_ALT;
        }

        if (err == BT_OK)
        {
            if (changed)
                hw_delay_ms(HW_POWER_SETTLE_MS);

            if (hw_power_uses_expander())
                hw_power_log_pins("after power-on");
            hw.power_state = HW_PSTATE_ON;
            hw.cts_probe_pending = 1;
        }
    }
    else
    {
        if (hw_power_shared())
        {
            /* One line for Bluetooth and Wi-Fi: it stays high */
            HW_LOG(BTLOG_INFO, "power: shared line left on");
            hw.power_state = HW_PSTATE_ON;
        }
        else
        {
            err = hw_power_line_set(pri, FALSE);
            if (err == BT_OK)
            {
                hw_delay_ms(HW_POWER_OFF_HOLD_MS);
                hw.power_state = HW_PSTATE_OFF;
            }
            else
            {
                hw.power_state = HW_PSTATE_UNKNOWN;
                HW_LOG(BTLOG_ERROR, "power: cannot lower the power line");
                if (hw_power_uses_expander())
                    hw_power_log_pins("after the failed power-off");
            }
        }
    }

    if (on && (hw.flags & HWF_UART_OPEN) && !(hw.flags & HWF_QUIESCED))
        hw.u->mode(hw.umode);

    ReleaseSemaphore(&hw.guard);

    /* With the chip up and the UART open the flow control lines can be checked now */
    if (on && err == BT_OK && (hw.flags & HWF_UART_OPEN))
        hw_power_cts_probe();

    return err;
}

/* The same rule as hw_uart.c: what P2 may request with the current setup */
static ULONG hw_power_max_baud(void)
{
    ULONG limit = hw.plat.max_speed != 0 ? hw.plat.max_speed : HW_BAUD_LIMIT;

    if (limit > HW_BAUD_LIMIT)
        limit = HW_BAUD_LIMIT;
    if (hw.u->clock_target != 0 && limit > HW_UART_CLOCK_MAX / 16)
        limit = HW_UART_CLOCK_MAX / 16;

    if (!hw.flow_active)
    {
        ULONG cap = (hw.rx_mode == HW_XFER_DMA) ? 460800UL : HW_BAUD_INIT;

        if (limit > cap)
            limit = cap;
    }

    return limit;
}

void hw_power_cts_probe(void)
{
    UWORD i;

    if (!hw.cts_probe_pending)
        return;

    if (!(hw.flags & HWF_UART_OPEN) || (hw.flags & HWF_QUIESCED) || hw.power_state != HW_PSTATE_ON)
        return;                                 /* stays pending until the UART is open and the chip is on */

    hw.cts_probe_pending = 0;

    if (!hw.plat.flow_wired || !hw.flow_active)
        return;

    /* The chip asserts its RTS (our CTS) once it runs */
    for (i = 0; i < HW_CTS_PROBE_MS; i++)
    {
        if (hw.u->cts())
        {
            hw.flags |= HWF_FLOW_CONFIRMED;
            HW_LOG(BTLOG_INFO, "CTS asserted after %u ms: hardware flow control on", (unsigned)i);
            return;
        }

        hw_delay_us(1000);
    }

    if (hw.u->cts())
    {
        hw.flags |= HWF_FLOW_CONFIRMED;
        return;
    }

    /* The lines are not there (or the chip does not drive them): flow control
       off, and our RTS held asserted for a chip that does look at it */
    hw.flow_active = 0;
    hw.flags &= ~HWF_FLOW_ACTIVE;
    hw.umode = (UWORD)((hw.umode & ~HW_UM_FLOW) | HW_UM_RTS);
    hw.u->mode(hw.umode);
    hw.max_baud = hw_power_max_baud();

    HW_LOG(BTLOG_WARN, "CTS never asserted in %u ms: flow control off, max baud %lu", (unsigned)HW_CTS_PROBE_MS,
           (unsigned long)hw.max_baud);
}
