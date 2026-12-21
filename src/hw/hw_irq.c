/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * Interrupt back end of the UART (design P1-hardware.md section 11.3, user
 * decision D16). How the UART interrupt reaches the 68k depends on the SoC:
 *
 *   BCM2711, BCM2712         a SPI of the GIC-400, delivered to a 68k handler
 *   (HW_IRQ_GIC)             by gic400.library (>= 1.3); the 16550 of the
 *                            BCM2712 is GIC id 308.
 *   BCM2837 (HW_IRQ_ARMCTRL) a GPU interrupt of the legacy ARM controller;
 *                            Emu68 turns any ARM interrupt into INTB_EXTER, so
 *                            the handler is a server of that chain and the
 *                            interrupt is enabled in the controller. This is
 *                            the same path VideoCore.card uses for the HDMI
 *                            vertical blank.
 *
 * The UART raises nothing while its mask is 0, so the server may be installed
 * before anything is enabled. Whether the interrupt really arrives is decided
 * by the self-test in hw_uart.c, not here.
 */

#define __NOLIBBASE__
#include <proto/exec.h>
#include <proto/gic400.h>
#include <hardware/intbits.h>

#include "hw_private.h"

#define GIC400_NAME         "gic400.library"
#define GIC400_MIN_VERSION  1
#define GIC400_MIN_REVISION 3

static struct Library *GIC400_Base;

static BOOL hw_irq_allowed(void)
{
    if (hw.policy & HW_POLICY_NO_IRQ)
        return FALSE;
    if (hw.plat.irq_kind == HW_IRQ_ARMCTRL && (hw.policy & HW_POLICY_NO_LEGACY_IRQ))
        return FALSE;
    return TRUE;
}

BOOL hw_irq_attach(void)
{
    UWORD irq = hw.plat.irq_number;

    if (hw.irq_attached)
        return TRUE;

    if (hw.plat.irq_kind == HW_IRQ_NONE || irq == 0 || !hw_irq_allowed())
        return FALSE;

    hw.irq_int.is_Node.ln_Type = NT_INTERRUPT;
    hw.irq_int.is_Node.ln_Pri = 0;
    hw.irq_int.is_Node.ln_Name = (char *)"BoingTooth.uart";
    hw.irq_int.is_Code = (void (*)())hw_irq_stub;
    hw.irq_int.is_Data = &hw;

    if (hw.plat.irq_kind == HW_IRQ_GIC)
    {
        struct Library *lib = OpenLibrary((CONST_STRPTR)GIC400_NAME, 0);

        if (lib == NULL)
        {
            HW_LOG(BTLOG_INFO, "no %s: no interrupts", GIC400_NAME);
            return FALSE;
        }

        if (lib->lib_Version < GIC400_MIN_VERSION ||
            (lib->lib_Version == GIC400_MIN_VERSION && lib->lib_Revision < GIC400_MIN_REVISION))
        {
            HW_LOG(BTLOG_INFO, "%s %u.%u is too old (need 1.3)", GIC400_NAME, (unsigned)lib->lib_Version,
                   (unsigned)lib->lib_Revision);
            CloseLibrary(lib);
            return FALSE;
        }

        GIC400_Base = lib;

        /* Level triggered, priority 0; returns 0 on success */
        if (AddIntServerEx(irq, 0, FALSE, &hw.irq_int) != 0)
        {
            HW_LOG(BTLOG_WARN, "cannot register GIC interrupt %u", (unsigned)irq);
            GIC400_Base = NULL;
            CloseLibrary(lib);
            return FALSE;
        }

        hw.gic_base = lib;
        hw.flags |= HWF_GIC400;
    }
    else
    {
        UBYTE bank = (UBYTE)(irq >> 5);

        if (!hw.plat.armctrl_ok || (bank != 1 && bank != 2) || hw.plat.armctrl_cpu == 0)
            return FALSE;

        /* The server first, then the controller */
        AddIntServer(INTB_EXTER, &hw.irq_int);
        wr32le(HW_ARMCTRL_REG(ARMCTRL_ENABLE_REG(irq)), ARMCTRL_BIT(irq));
    }

    hw.irq_attached = 1;
    return TRUE;
}

void hw_irq_detach(void)
{
    UWORD irq = hw.plat.irq_number;

    if (!hw.irq_attached)
        return;

    hw.u->int_set(0);

    if (hw.plat.irq_kind == HW_IRQ_GIC)
    {
        if (hw.gic_base != NULL)
        {
            GIC400_Base = hw.gic_base;
            RemIntServerEx(irq, &hw.irq_int);
            CloseLibrary(hw.gic_base);
            hw.gic_base = NULL;
            GIC400_Base = NULL;
        }
        hw.flags &= ~HWF_GIC400;
    }
    else
    {
        wr32le(HW_ARMCTRL_REG(ARMCTRL_DISABLE_REG(irq)), ARMCTRL_BIT(irq));
        RemIntServer(INTB_EXTER, &hw.irq_int);
    }

    hw.irq_attached = 0;
}

void hw_irq_quiesce(void)
{
    UWORD irq = hw.plat.irq_number;

    if (!hw.irq_attached)
        return;

    if (hw.plat.irq_kind == HW_IRQ_GIC)
    {
        if (hw.gic_base != NULL)
        {
            GIC400_Base = hw.gic_base;
            DisableInt(irq);
        }
    }
    else
        wr32le(HW_ARMCTRL_REG(ARMCTRL_DISABLE_REG(irq)), ARMCTRL_BIT(irq));
}

/*
 * The handler, in interrupt context: registers and the soft ring only. It
 * returns 0 for the chain; the stub below turns that into the Z flag.
 */
ULONG hw_irq_handler(REGARG(struct HWState *hs, "a1"))
{
    ULONG raw = hs->u->int_raw();
    UWORD src;

    if (raw == 0)
        return 0;                       /* not ours: INTB_EXTER is a shared chain */

    hs->stats.irq_count++;
    src = hs->u->int_sources(raw);

    if (src & HW_UI_RX)
    {
        hw_pio_rx_drain(hs);

        if (hw_pio_rx_free() == 0)
        {
            /* The ring is full: stop the receive interrupts until the task has
               made room (it unmasks them) */
            hw_u_int_enable(HW_UI_RX, FALSE);
            hs->rx_masked = 1;
        }
    }

    if (src & HW_UI_TX)
    {
        if (!hs->tx.busy || hs->tx.done)
            hw_u_int_enable(HW_UI_TX, FALSE);
        else if (hw_pio_tx_fill(hs, 0))
        {
            hw_u_int_enable(HW_UI_TX, FALSE);
            hs->tx.done = 1;
        }
    }

    hs->u->int_ack(raw);

    if (hs->task != NULL && hs->sig_kick >= 0)
        Signal(hs->task, 1UL << hs->sig_kick);

    return 0;
}

/*
 * The server of INTB_EXTER, and the handler gic400.library calls: is_Data is
 * in a1 already. exec tests the Z flag after each server of the chain, which C
 * code does not set, and the chain is shared with the CIA-B and the other ARM
 * interrupts, so it always goes on: d0 = 0 sets Z. gic400.library ignores the
 * return value.
 */
asm(
    "       .text                       \n"
    "       .even                       \n"
    "       .globl  _hw_irq_stub        \n"
    "_hw_irq_stub:                      \n"
    "       jsr     _hw_irq_handler     \n"
    "       moveq   #0,d0               \n"
    "       rts                         \n"
);
