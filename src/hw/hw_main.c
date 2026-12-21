/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * P1 entry points: platform discovery (device tree first, per-model table
 * second, constants last), shutdown, policy, board information, the BD_ADDR
 * seed, hw_quiesce() and the keyboard reset handler (design
 * P1-hardware.md sections 5, 12, 13 and 14.1).
 *
 * hw_init() touches no hardware register except to read: the PL011
 * identity, and CR to see whether somebody enabled the UART before us.
 */

#include <proto/exec.h>
#include <devices/keyboard.h>

#include "hw_private.h"
#include "common/libc_min.h"

struct HWState hw;

#define PIN_NONE    HW_NO_CHANNEL

/* ---- Reset handler ---- */

BTErr hw_reset_handler_add(void)
{
    if (hw.flags & HWF_RESET_HANDLER)
        return BT_OK;

    hw.kport = CreateMsgPort();
    if (hw.kport == NULL)
        return BTERR_NOMEM;

    hw.kreq = (struct IOStdReq *)CreateIORequest(hw.kport, sizeof(struct IOStdReq));
    if (hw.kreq == NULL)
    {
        DeleteMsgPort(hw.kport);
        hw.kport = NULL;
        return BTERR_NOMEM;
    }

    if (OpenDevice((CONST_STRPTR)"keyboard.device", 0, (struct IORequest *)hw.kreq, 0) != 0)
    {
        DeleteIORequest((struct IORequest *)hw.kreq);
        DeleteMsgPort(hw.kport);
        hw.kreq = NULL;
        hw.kport = NULL;
        return BTERR_HWFAIL;
    }

    hw.reset_int.is_Node.ln_Type = NT_INTERRUPT;
    hw.reset_int.is_Node.ln_Pri = 0;
    hw.reset_int.is_Node.ln_Name = (char *)"BoingTooth.reset";
    hw.reset_int.is_Code = (void (*)())hw_reset_stub;
    hw.reset_int.is_Data = &hw;

    hw.kreq->io_Command = KBD_ADDRESETHANDLER;
    hw.kreq->io_Data = &hw.reset_int;
    hw.kreq->io_Length = sizeof(struct Interrupt);
    DoIO((struct IORequest *)hw.kreq);

    if (hw.kreq->io_Error != 0)
    {
        CloseDevice((struct IORequest *)hw.kreq);
        DeleteIORequest((struct IORequest *)hw.kreq);
        DeleteMsgPort(hw.kport);
        hw.kreq = NULL;
        hw.kport = NULL;
        return BTERR_HWFAIL;
    }

    hw.flags |= HWF_RESET_HANDLER;
    return BT_OK;
}

void hw_reset_handler_remove(void)
{
    if (hw.kreq == NULL)
        return;

    if (hw.flags & HWF_RESET_HANDLER)
    {
        hw.kreq->io_Command = KBD_REMRESETHANDLER;
        hw.kreq->io_Data = &hw.reset_int;
        hw.kreq->io_Length = sizeof(struct Interrupt);
        DoIO((struct IORequest *)hw.kreq);
        hw.flags &= ~HWF_RESET_HANDLER;
    }

    CloseDevice((struct IORequest *)hw.kreq);
    DeleteIORequest((struct IORequest *)hw.kreq);
    DeleteMsgPort(hw.kport);
    hw.kreq = NULL;
    hw.kport = NULL;
}

/* Interrupt context at a reset: stop DMA and interrupts, wake the BT task so
   that it answers keyboard.device. No Wait, no DoIO, no allocation. */
ULONG hw_reset_handler_c(REGARG(struct HWState *hs, "a1"))
{
    hw_quiesce();
    hs->reset_pending = 1;

    if (hs->task != NULL && hs->sig_kick >= 0)
        Signal(hs->task, 1UL << hs->sig_kick);

    return 0;
}

/* a1 = is_Data already; the return value is ignored by keyboard.device */
asm(
    "       .text                       \n"
    "       .even                       \n"
    "       .globl  _hw_reset_stub      \n"
    "_hw_reset_stub:                    \n"
    "       jsr     _hw_reset_handler_c \n"
    "       moveq   #0,d0               \n"
    "       rts                         \n"
);

void hw_quiesce(void)
{
    if (!(hw.flags & HWF_UART_OPEN) || (hw.flags & HWF_QUIESCED))
        return;

    /* Registers and system-timer waits only */
    hw.u->int_set(0);
    hw.u->dma_ctl(0);
    hw_dma_abort_all();
    hw_irq_quiesce();
    hw.u->mode(0);
    hw.flags |= HWF_QUIESCED;
}

/* ---- Discovery ---- */

/* CPU address of a bus address: the device tree ranges, else the constant window */
static ULONG hw_cpu_addr(const struct HWPlatform *p, ULONG bus)
{
    ULONG v = hw_dt_bus_to_cpu(p, bus);

    return v != 0 ? v : p->periph_cpu + (bus - HW_BUS_PERIPH_BASE);
}

/*
 * BCM2712: the addresses come from the device tree alone (Emu68's windows);
 * the table gives the rest. No LPO, no DMA, no firmware clock: the 16550 runs
 * from the clock the tree names.
 */
static void hw_merge_bcm2712(const struct HWModelEntry *e)
{
    struct HWPlatform *p = &hw.plat;
    BOOL table = FALSE;

    if (p->fifo_depth == 0)
        p->fifo_depth = NS_FIFO_SIZE;

    if (p->src_irq != HW_SRC_DT)
    {
        p->irq_kind = HW_IRQ_GIC;
        p->irq_number = (e != NULL) ? e->irq_number : HW_IRQ_UART_BCM2712;
        p->src_irq = (e != NULL) ? HW_SRC_TABLE : HW_SRC_CONST;
        table = table || e != NULL;
    }

    if (p->power.kind == HW_PWR_NONE && e != NULL && e->power_kind == HW_PWR_GIO && p->gio_cpu != 0)
    {
        p->power.kind = HW_PWR_GIO;
        p->power.pin = e->power_pin;
        p->power.active_high = 1;
        p->src_power = HW_SRC_TABLE;
        table = TRUE;
    }

    if (e != NULL && e->flow_wired && !p->flow_wired)
    {
        p->flow_wired = 1;
        if (p->src_flow == HW_SRC_NONE)
            p->src_flow = HW_SRC_TABLE;
        table = TRUE;
    }

    p->lpo_needed = 0;
    p->dma_mask = 0;
    p->dma_cpu = 0;

    if (p->dt_max_speed != 0)
        p->max_speed = p->dt_max_speed;
    else if (e != NULL)
    {
        p->max_speed = e->max_speed;
        table = TRUE;
    }
    else
        p->max_speed = HW_BAUD_LIMIT;

    if (table)
        hw.flags |= HWF_TABLE;
}

/* Fill what the device tree left open: table first, constants last. */
static void hw_merge(const struct HWModelEntry *e)
{
    struct HWPlatform *p = &hw.plat;
    BOOL table = FALSE;
    ULONG mb_mask = 0;

    if (p->soc == HW_SOC_UNKNOWN && e != NULL)
        p->soc = e->soc;

    if (p->soc == HW_SOC_BCM2712)
    {
        hw_merge_bcm2712(e);
        return;
    }

    /* Peripheral window and blocks */
    if (p->periph_cpu == 0)
    {
        p->periph_cpu = HW_CPU_PERIPH_FALLBACK;
        if (p->src_uart == HW_SRC_NONE)
            p->src_uart = HW_SRC_CONST;
    }

    if (p->gpio_cpu == 0)
        p->gpio_cpu = hw_cpu_addr(p, HW_BUS_GPIO);
    if (p->cprman_cpu == 0)
        p->cprman_cpu = hw_cpu_addr(p, HW_BUS_CPRMAN);
    if (p->stimer_cpu == 0)
        p->stimer_cpu = hw_cpu_addr(p, HW_BUS_STIMER);
    if (p->armctrl_cpu == 0)
        p->armctrl_cpu = hw_cpu_addr(p, HW_BUS_ARMCTRL);

    if (p->uart_bus == 0)
    {
        p->uart_bus = HW_BUS_UART0;
        p->src_uart = HW_SRC_CONST;
    }
    if (p->uart_cpu == 0)
        p->uart_cpu = hw_cpu_addr(p, p->uart_bus);

    if (p->dma_bus == 0)
        p->dma_bus = HW_BUS_DMA;
    if (p->dma_cpu == 0)
        p->dma_cpu = hw_cpu_addr(p, p->dma_bus);

    /* FIFO depth */
    if (p->fifo_depth == 0)
    {
        p->fifo_depth = (e != NULL) ? e->fifo_depth : 16;
        table = table || e != NULL;
    }

    /* Interrupt: a tree that names the interrupt decides, even for "none" */
    if (p->src_irq != HW_SRC_DT)
    {
        if (e != NULL)
        {
            p->irq_kind = e->irq_kind;
            p->irq_number = e->irq_number;
            p->src_irq = HW_SRC_TABLE;
            table = TRUE;
        }
        else if (p->soc == HW_SOC_BCM2711)
        {
            p->irq_kind = HW_IRQ_GIC;
            p->irq_number = 153;
            p->src_irq = HW_SRC_CONST;
        }
        else if (p->soc == HW_SOC_BCM2837)
        {
            p->irq_kind = HW_IRQ_ARMCTRL;
            p->irq_number = HW_IRQ_UART0_ARMCTRL;
            p->src_irq = HW_SRC_CONST;
        }

        if (p->irq_kind == HW_IRQ_ARMCTRL)
            p->armctrl_ok = 1;      /* the BCM2837 has the legacy controller */
    }

    /* Power line: device tree, else table */
    if (p->power.kind == HW_PWR_NONE && e != NULL && e->power_kind != HW_PWR_NONE)
    {
        p->power.kind = e->power_kind;
        p->power.pin = e->power_pin;
        p->power.active_high = 1;
        p->src_power = HW_SRC_TABLE;
        table = TRUE;
    }

    /* The table also knows lines the device tree does not: the 3A+ shares one
       line between Bluetooth and Wi-Fi and its second candidate is line 1 */
    if (e != NULL)
    {
        if (e->power_shared)
        {
            p->power.shared = 1;
            table = TRUE;
        }

        if (e->power_alt_pin != PIN_NONE && p->power.kind == HW_PWR_EXPANDER && e->power_alt_pin != p->power.pin)
        {
            p->power_alt.kind = HW_PWR_EXPANDER;
            p->power_alt.pin = e->power_alt_pin;
            p->power_alt.active_high = 1;
            p->power_alt.shared = 1;
            table = TRUE;
        }
    }

    /* Flow control and LPO: either source can say yes */
    if (e != NULL)
    {
        if (e->flow_wired && !p->flow_wired)
        {
            p->flow_wired = 1;
            if (p->src_flow == HW_SRC_NONE)
                p->src_flow = HW_SRC_TABLE;
            table = TRUE;
        }
        if (e->lpo_needed && !p->lpo_needed)
        {
            p->lpo_needed = 1;
            if (p->src_lpo == HW_SRC_NONE)
                p->src_lpo = HW_SRC_TABLE;
            table = TRUE;
        }
    }

    /* DMA channels: device tree, firmware, table; then the restrictions */
    if (p->src_dma != HW_SRC_DT)
    {
        if (hw_mbox_get_dma_channels(&mb_mask) && (mb_mask & 0xFFFFUL) != 0)
        {
            p->dma_mask = (UWORD)mb_mask;
            p->src_dma = HW_SRC_CONST;      /* from the firmware */
        }
        else if (e != NULL)
        {
            p->dma_mask = e->dma_mask;
            p->src_dma = HW_SRC_TABLE;
            table = TRUE;
        }
        else
            p->dma_mask = (p->soc == HW_SOC_BCM2711) ? 0x07F5 : 0x7F35;
    }

    p->dma_mask &= (UWORD)~DMA_BIT15_MASK;              /* channel 15 is elsewhere */
    if (p->soc == HW_SOC_BCM2711)
        p->dma_mask &= (UWORD)~DMA_BCM2711_DMA4_MASK;   /* DMA4 layout */

    if (p->osc_hz == 0)
        p->osc_hz = (p->soc == HW_SOC_BCM2711) ? HW_OSC_HZ_2711 : HW_OSC_HZ_2837;

    /* Highest baud the chip accepts */
    if (p->dt_max_speed != 0)
        p->max_speed = p->dt_max_speed;
    else if (e != NULL)
    {
        p->max_speed = e->max_speed;
        table = TRUE;
    }
    else
        p->max_speed = HW_BAUD_LIMIT;

    if (table)
        hw.flags |= HWF_TABLE;
}

static const char *hw_src_name(UBYTE src)
{
    switch (src)
    {
        case HW_SRC_DT:
            return "dt";
        case HW_SRC_TABLE:
            return "table";
        case HW_SRC_CONST:
            return "const";
        default:
            return "-";
    }
}

BTErr hw_init(void)
{
    struct HWPlatform *p;
    const struct HWModelEntry *entry;
    ULONG policy, rev = 0;
    BTErr err;

    if (hw.flags & HWF_INIT)
        return BT_OK;

    policy = hw.policy;
    memset(&hw, 0, sizeof(hw));
    hw.policy = policy & HW_POLICY_MASK;
    hw.sig_kick = -1;
    hw.dma.tx_ch = HW_NO_CHANNEL;
    hw.dma.rx_ch = HW_NO_CHANNEL;
    hw.dma.tail = HW_NO_CHANNEL;
    p = &hw.plat;

    /* Single instance */
    Forbid();
    if (FindSemaphore((CONST_STRPTR)HW_GUARD_NAME) != NULL)
    {
        Permit();
        return BTERR_BUSY;
    }
    InitSemaphore(&hw.guard);
    hw.guard.ss_Link.ln_Name = (char *)HW_GUARD_NAME;
    hw.guard.ss_Link.ln_Pri = 0;
    AddSemaphore(&hw.guard);
    Permit();

    /* Resources. mailbox.resource is needed on the BCM2837 and BCM2711 only
       (PL011 clock, GPIO expander, DMA channels): the BCM2712 path takes
       everything from the device tree, and its Emu68 ROM may not hold it. */
    hw_mbox_open();
    hw.dt_base = OpenResource((CONST_STRPTR)"devicetree.resource");

    /* Board: the revision from the device tree, else from the firmware */
    if (hw_dt_get_revision(&rev) || hw_mbox_get_revision(&rev))
        p->revision = rev;
    else
        HW_LOG(BTLOG_WARN, "board revision not available (device tree, mailbox)");

    entry = (rev != 0) ? hw_model_lookup(rev) : NULL;
    if (entry != NULL)
    {
        p->model = entry->model;
        p->model_name = entry->name;
        p->soc = entry->soc;
    }
    else
    {
        p->model = HW_MODEL_UNKNOWN;
        p->model_name = hw_model_name(HW_MODEL_UNKNOWN);
        p->soc = hw_model_soc_from_revision(rev);
    }

    /* Device tree */
    if (hw.dt_base != NULL && hw_dt_probe(p) == BT_OK)
        hw.flags |= HWF_DT;

    hw_merge(entry);

    if (p->soc != HW_SOC_BCM2712 && hw.mb_base == NULL)
    {
        HW_LOG(BTLOG_ERROR, "mailbox.resource not found");
        err = BTERR_NOMEM;
        goto fail;
    }

    if (p->soc == HW_SOC_BCM2712)
    {
        hw.u = &hw_ns16550_ops;
        p->uart_kind = HW_UART_16550;
        hw_bcm2712_init(p);
    }
    else
    {
        hw.u = &hw_pl011_ops;
        p->uart_kind = HW_UART_PL011;
    }

    if (p->src_uart == HW_SRC_DT)
        hw.flags |= HWF_DT_UART;
    if (p->src_power == HW_SRC_DT)
        hw.flags |= HWF_DT_POWER;
    if (p->src_irq == HW_SRC_DT)
        hw.flags |= HWF_DT_IRQ;
    if (p->src_dma == HW_SRC_DT)
        hw.flags |= HWF_DT_DMA;
    if (p->flow_wired)
        hw.flags |= HWF_FLOW_WIRED;
    if (p->power.shared)
        hw.flags |= HWF_POWER_SHARED;

    HW_LOG(BTLOG_INFO, "board %s, revision 0x%08lx (type 0x%02lx), SoC %s, device tree %s",
           (const char *)p->model_name, (unsigned long)rev, (unsigned long)HW_REV_TYPE(rev),
           p->soc == HW_SOC_BCM2712 ? "BCM2712" : p->soc == HW_SOC_BCM2711 ? "BCM2711" :
           p->soc == HW_SOC_BCM2837 ? "BCM2837" : "unknown",
           (hw.flags & HWF_DT) ? "yes" : "no");
    HW_LOG(BTLOG_INFO, "UART %s bus 0x%08lx cpu 0x%08lx (%s), FIFO %u, GPIO 0x%08lx, timer 0x%08lx",
           hw.u->name, (unsigned long)p->uart_bus, (unsigned long)p->uart_cpu, hw_src_name(p->src_uart),
           (unsigned)p->fifo_depth, (unsigned long)(p->gio_cpu != 0 ? p->gio_cpu : p->gpio_cpu),
           (unsigned long)p->stimer_cpu);
    if (p->soc == HW_SOC_BCM2712)
        HW_LOG(BTLOG_INFO, "BCM2712: UART clock %lu Hz, pin controller 0x%08lx (%c0)",
               (unsigned long)p->uart_clock_dt, (unsigned long)p->pinctrl_cpu, (int)p->stepping);
    HW_LOG(BTLOG_INFO, "power: kind %u pin %u %s%s (%s), second line %u; LPO %s; flow wired %d (%s)",
           (unsigned)p->power.kind, (unsigned)p->power.pin, p->power.active_high ? "active high" : "active low",
           p->power.shared ? ", shared" : "", hw_src_name(p->src_power), (unsigned)p->power_alt.kind,
           p->lpo_needed ? "needed" : "not needed", (int)p->flow_wired, hw_src_name(p->src_flow));
    HW_LOG(BTLOG_INFO, "interrupt: kind %u number %u (%s); DMA mask 0x%04x (%s) at bus 0x%08lx; max speed %lu",
           (unsigned)p->irq_kind, (unsigned)p->irq_number, hw_src_name(p->src_irq), (unsigned)p->dma_mask,
           hw_src_name(p->src_dma), (unsigned long)p->dma_bus, (unsigned long)p->max_speed);

    if (p->power.kind == HW_PWR_NONE || p->uart_cpu == 0)
    {
        HW_LOG(BTLOG_ERROR, "no usable Bluetooth hardware (power line %u, UART 0x%08lx)", (unsigned)p->power.kind,
               (unsigned long)p->uart_cpu);
        err = BTERR_HWFAIL;
        goto fail;
    }

    if (!hw.u->identify())
    {
        err = BTERR_HWFAIL;
        goto fail;
    }

    if (hw.u->was_enabled())
    {
        hw.flags |= HWF_UART_BUSY_AT_INIT;
        HW_LOG(BTLOG_WARN, "the UART was already enabled before hw_init()");
    }

    hw.lpo_state = p->lpo_needed ? HW_LPO_UNCHECKED : HW_LPO_NOT_NEEDED;
    hw.power_state = HW_PSTATE_UNKNOWN;
    hw.flags |= HWF_INIT;
    return BT_OK;

fail:
    Forbid();
    RemSemaphore(&hw.guard);
    Permit();
    hw.flags = 0;
    return err;
}

void hw_shutdown(void)
{
    if (!(hw.flags & HWF_INIT))
        return;

    hw_uart_close();

    Forbid();
    RemSemaphore(&hw.guard);
    Permit();

    hw_mbox_close();
    hw.dt_base = NULL;
    hw.flags = 0;
}

void hw_set_policy(ULONG policy)
{
    hw.policy = policy & HW_POLICY_MASK;
}

/* ---- Information ---- */

void hw_get_info(struct HWInfo *info)
{
    const struct HWPlatform *p = &hw.plat;

    memset(info, 0, sizeof(*info));

    Forbid();

    info->flags = hw.flags;
    if (hw.flow_active)
        info->flags |= HWF_FLOW_ACTIVE;
    else
        info->flags &= ~HWF_FLOW_ACTIVE;
    if (hw_power_shared())
        info->flags |= HWF_POWER_SHARED;

    info->model = p->model;
    info->soc = p->soc;
    info->power_kind = p->power.kind;
    info->power_state = hw.power_state;
    info->board_revision = p->revision;
    info->model_name = p->model_name;
    info->periph_cpu = p->periph_cpu;
    info->uart_cpu = p->uart_cpu;
    info->uart_bus = p->uart_bus;
    info->uart_clock = hw.uart_clock;
    info->baud = (hw.flags & HWF_UART_OPEN) ? hw.baud : 0;
    info->max_baud = hw.max_baud;
    info->power_pin = p->power.pin;
    info->power_pin_alt = (p->power_alt.kind != HW_PWR_NONE) ? p->power_alt.pin : HW_NO_CHANNEL;
    info->lpo_state = hw.lpo_state;
    info->fifo_depth = p->fifo_depth;
    info->irq_kind = hw.irq_attached ? p->irq_kind : HW_IRQ_NONE;
    info->tx_mode = hw.tx_mode;
    info->rx_mode = hw.rx_mode;
    info->bdaddr_source = hw.bdaddr_source;
    info->irq_number = p->irq_number;
    info->dma_mask = p->dma_mask;
    info->dma_tx_ch = hw.dma.tx_ch;
    info->dma_rx_ch = hw.dma.rx_ch;
    info->policy = (UBYTE)hw.policy;
    info->realtime = hw.realtime;
    info->uart_kind = p->uart_kind;
    info->stepping = p->stepping;
    info->stats = hw.stats;

    Permit();

    if (info->model_name == NULL)
        info->model_name = hw_model_name(HW_MODEL_UNKNOWN);
}

/* True if the six bytes are neither all zero nor all 0xFF */
static BOOL hw_addr_usable(const UBYTE *a)
{
    UBYTE zero = 0, ones = 0, i;

    for (i = 0; i < 6; i++)
    {
        if (a[i] == 0x00)
            zero++;
        if (a[i] == 0xFF)
            ones++;
    }

    return zero != 6 && ones != 6;
}

BTErr hw_get_bdaddr_seed(UBYTE out[6])
{
    UBYTE mac[6];
    ULONG hi = 0, lo = 0;

    if (!(hw.flags & HWF_INIT))
        return BTERR_NOTREADY;

    /* 1. local-bd-address of the bluetooth node */
    if (hw.plat.bd_dt_valid)
    {
        memcpy(out, hw.plat.bd_dt, 6);
        hw.bdaddr_source = HW_BDSRC_DT;
        return BT_OK;
    }

    /* 2. Board MAC, low three bytes XOR 0xAA (Raspberry Pi OS btuart rule) */
    if (hw_mbox_get_mac(mac) && hw_addr_usable(mac))
    {
        memcpy(out, mac, 6);
        out[3] ^= 0xAA;
        out[4] ^= 0xAA;
        out[5] ^= 0xAA;
        hw.bdaddr_source = HW_BDSRC_MAC;
        return BT_OK;
    }

    /* 3. B8:27:EB and the low three bytes of the board serial XOR 0xAA */
    if (hw_mbox_get_serial(&hi, &lo) && (hi | lo) != 0)
    {
        out[0] = 0xB8;
        out[1] = 0x27;
        out[2] = 0xEB;
        out[3] = (UBYTE)((lo >> 16) & 0xFF) ^ 0xAA;
        out[4] = (UBYTE)((lo >> 8) & 0xFF) ^ 0xAA;
        out[5] = (UBYTE)(lo & 0xFF) ^ 0xAA;
        hw.bdaddr_source = HW_BDSRC_SERIAL;
        return BT_OK;
    }

    return BTERR_NOTFOUND;
}
