/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

#ifndef BT_HW_H
#define BT_HW_H

#include <exec/types.h>

#include "common/errors.h"

/*
 * P1 - Raspberry Pi hardware platform. Public interface for P2 (port) and
 * P7 (device, INFO). Design: docs/design/P1-hardware.md, amended by
 * docs/design/INTEGRATION.md (binding).
 *
 * Tasks: hw_init, hw_shutdown, hw_set_policy, hw_power, hw_power_shared,
 * hw_get_info, hw_get_bdaddr_seed run on any task; hw_quiesce runs in any
 * context (interrupts and reset handlers included); every hw_uart_*,
 * hw_signals, hw_service and hw_set_realtime call belongs to the BT task.
 *
 * Errors are the canonical BTERR_* codes of common/errors.h:
 *   BTERR_HWFAIL      no usable board / peripheral, mailbox failure
 *   BTERR_NOMEM       missing resource (mailbox.resource), no signal, no timer
 *   BTERR_NOTREADY    called before hw_init() / UART not open
 *   BTERR_BUSY        second instance, UART already open
 *   BTERR_TIMEOUT     UART did not drain
 *   BTERR_UNSUPPORTED baud rate not reachable
 *   BTERR_NOTFOUND    no BD_ADDR seed source
 *
 * hw_init() reads no settings: P7 maps the configuration to hw_set_policy()
 * before it.
 */

/* ---- Board models (HWInfo.model) ---- */
#define HW_MODEL_UNKNOWN    0
#define HW_MODEL_PI3B       1
#define HW_MODEL_PI3BPLUS   2
#define HW_MODEL_PI3APLUS   3
#define HW_MODEL_PIZERO2W   4
#define HW_MODEL_PI4B       5
#define HW_MODEL_CM4        6
#define HW_MODEL_PI5B       7
#define HW_MODEL_CM5        8
#define HW_MODEL_CM5LITE    9
#define HW_MODEL_PI500      10

/* ---- SoC (HWInfo.soc) ---- */
#define HW_SOC_UNKNOWN      0
#define HW_SOC_BCM2837      1   /* Pi 3B, 3B+, 3A+, RP3A0 of the Zero 2 W */
#define HW_SOC_BCM2711      2   /* Pi 4B, CM4 */
#define HW_SOC_BCM2712      3   /* Pi 5, CM5, CM5 Lite, Pi 500 */

/* ---- Bluetooth UART (HWInfo.uart_kind) ---- */
#define HW_UART_PL011       0   /* BCM2837, BCM2711: ARM PL011 UART0 */
#define HW_UART_16550       1   /* BCM2712: brcm,bcm7271-uart, a 16550 with auto RTS/CTS */

/* ---- Transport back ends (HWInfo.tx_mode, rx_mode) ---- */
#define HW_XFER_NONE        0   /* UART closed */
#define HW_XFER_POLL        1
#define HW_XFER_IRQ         2
#define HW_XFER_DMA         3

/* ---- Interrupt controller in use (HWInfo.irq_kind) ---- */
#define HW_IRQ_NONE         0
#define HW_IRQ_GIC          1   /* BCM2711 GIC-400 through gic400.library */
#define HW_IRQ_ARMCTRL      2   /* BCM2837 legacy ARM controller, INTB_EXTER server */

/* ---- Chip power line (HWInfo.power_kind) ---- */
#define HW_PWR_NONE         0
#define HW_PWR_EXPANDER     1   /* firmware GPIO expander, through the mailbox */
#define HW_PWR_SOCGPIO      2   /* SoC GPIO, direct register access */
#define HW_PWR_GIO          3   /* BCM2712 brcmstb "gio" GPIO block, direct register access */

/* ---- Power state (HWInfo.power_state) ---- */
#define HW_PSTATE_UNKNOWN   0
#define HW_PSTATE_OFF       1
#define HW_PSTATE_ON        2

/* ---- LPO 32.768 kHz state (HWInfo.lpo_state) ---- */
#define HW_LPO_UNCHECKED    0
#define HW_LPO_NOT_NEEDED   1   /* the model has no LPO on GPIO 43 (Pi 4, CM4, BCM2712) */
#define HW_LPO_RUNNING      2   /* found running, left alone */
#define HW_LPO_PROGRAMMED   3   /* programmed by BoingTooth */
#define HW_LPO_FAILED       4   /* programming did not take (GPCLK2 never busy) */

/* ---- BD_ADDR seed source (HWInfo.bdaddr_source) ---- */
#define HW_BDSRC_NONE       0
#define HW_BDSRC_DT         1   /* local-bd-address of the bluetooth node */
#define HW_BDSRC_MAC        2   /* board MAC, low 3 bytes XOR 0xAA */
#define HW_BDSRC_SERIAL     3   /* B8:27:EB + board serial low 3 bytes XOR 0xAA */

/* ---- HWInfo.flags ---- */
#define HWF_INIT            (1UL << 0)  /* hw_init() succeeded */
#define HWF_DT              (1UL << 1)  /* devicetree.resource was available */
#define HWF_DT_UART         (1UL << 2)  /* UART address from the device tree */
#define HWF_DT_POWER        (1UL << 3)  /* power line from shutdown-gpios */
#define HWF_DT_IRQ          (1UL << 4)  /* interrupt from the device tree */
#define HWF_DT_DMA          (1UL << 5)  /* DMA controller and mask from the device tree */
#define HWF_TABLE           (1UL << 6)  /* the per-model table supplied at least one value */
#define HWF_FLOW_WIRED      (1UL << 7)  /* CTS/RTS lines exist on this board */
#define HWF_FLOW_ACTIVE     (1UL << 8)  /* hardware RTS/CTS currently enabled */
#define HWF_FLOW_CONFIRMED  (1UL << 9)  /* CTS seen asserted by the powered chip */
#define HWF_POWER_SHARED    (1UL << 10) /* BT and Wi-Fi share the power line */
#define HWF_POWER_WAS_ON    (1UL << 11) /* line already high at our first power-on */
#define HWF_POWER_ALT       (1UL << 12) /* a second candidate line is driven (3A+) */
#define HWF_UART_OPEN       (1UL << 13)
#define HWF_UART_BUSY_AT_INIT (1UL << 14) /* the UART was enabled before hw_init() */
#define HWF_SELFTEST_DONE   (1UL << 15)
#define HWF_ST_LOOPBACK     (1UL << 16) /* CPU loopback test passed */
#define HWF_ST_IRQ          (1UL << 17) /* interrupt test passed */
#define HWF_ST_DMA_TX       (1UL << 18) /* DMA TX test passed */
#define HWF_ST_DMA_RX       (1UL << 19) /* DMA RX test passed */
#define HWF_GIC400          (1UL << 20) /* gic400.library >= 1.3 present */
#define HWF_RESET_HANDLER   (1UL << 21) /* keyboard.device reset handler installed */
#define HWF_QUIESCED        (1UL << 22) /* hw_quiesce() ran; reopen needed */
#define HWF_REALTIME        (1UL << 23) /* hw_set_realtime(TRUE) in force */

/* ---- hw_set_policy() flags ----
   All back ends are on by default (STUDY D16). The START switch NODMA sets
   NO_DMA, NOIRQ sets NO_IRQ | NO_LEGACY_IRQ, NOFLOW sets NO_FLOW. */
#define HW_POLICY_NO_DMA        (1UL << 0)  /* never use DMA */
#define HW_POLICY_NO_IRQ        (1UL << 1)  /* never use interrupts */
#define HW_POLICY_NO_LEGACY_IRQ (1UL << 2)  /* no BCM2837 ARMCTRL interrupts (GIC still allowed) */
#define HW_POLICY_NO_FLOW       (1UL << 3)  /* never enable RTS/CTS */
#define HW_POLICY_MASK          0x0FUL
#define HW_POLICY_DEFAULT       0UL

/* ---- Limits ---- */
#define HW_BAUD_INIT        115200UL    /* baud of the first hw_uart_open() */
#define HW_BAUD_LIMIT       3000000UL   /* hw_uart_set_baud() refuses more */
#define HW_NO_CHANNEL       0xFF        /* HWInfo.dma_*_ch, power_pin_alt: none */

/* ---- Statistics (HWInfo.stats); counters only grow until hw_shutdown() ---- */
struct HWStats
{
    ULONG rx_bytes;         /* bytes delivered to receive_block buffers */
    ULONG tx_bytes;         /* bytes accepted by the transmitter */
    ULONG rx_overrun;       /* OE: bytes lost in the FIFO */
    ULONG rx_framing;       /* FE */
    ULONG rx_parity;        /* PE */
    ULONG rx_break;         /* BE (break characters dropped) */
    ULONG rx_ring_full;     /* soft ring full: RX interrupts masked / polling stalled */
    ULONG dma_errors;       /* DMA channel errors (each demotes the direction) */
    ULONG demotions;        /* back-end demotions at run time */
    ULONG irq_count;        /* UART interrupts served */
    ULONG service_calls;    /* hw_service() calls */
    ULONG tx_timeouts;      /* blocks abandoned after HW_TX_STALL_MS */
    ULONG proto_errors;     /* API misuse: send while busy, receive while pending */
};

/* ---- Board and driver information, filled by hw_get_info() ---- */
struct HWInfo
{
    ULONG          flags;           /* HWF_* */
    UBYTE          model;           /* HW_MODEL_* */
    UBYTE          soc;             /* HW_SOC_* */
    UBYTE          power_kind;      /* HW_PWR_* */
    UBYTE          power_state;     /* HW_PSTATE_* */
    ULONG          board_revision;  /* mailbox tag 0x00010002, 0 if unknown */
    CONST_STRPTR   model_name;      /* static string, valid while the device is loaded */
    ULONG          periph_cpu;      /* CPU address of the peripheral window (bus 0x7E000000) */
    ULONG          uart_cpu;        /* Bluetooth UART CPU address */
    ULONG          uart_bus;        /* Bluetooth UART bus address (DMA side) */
    ULONG          uart_clock;      /* Hz: mailbox clock 2 (PL011), device tree (16550) */
    ULONG          baud;            /* current baud, 0 if closed */
    ULONG          max_baud;        /* highest baud P2 should request with the current setup */
    UBYTE          power_pin;       /* expander offset (0..7) or SoC GPIO number */
    UBYTE          power_pin_alt;   /* second candidate (3A+), 0xFF if none */
    UBYTE          lpo_state;       /* HW_LPO_* */
    UBYTE          fifo_depth;      /* 16 or 32 */
    UBYTE          irq_kind;        /* HW_IRQ_* */
    UBYTE          tx_mode;         /* HW_XFER_* */
    UBYTE          rx_mode;         /* HW_XFER_* */
    UBYTE          bdaddr_source;   /* HW_BDSRC_* */
    UWORD          irq_number;      /* GIC id, or bank << 5 | bit for ARMCTRL; 0 if none */
    UWORD          dma_mask;        /* channels BoingTooth may use (after restrictions) */
    UBYTE          dma_tx_ch;       /* 0xFF if none */
    UBYTE          dma_rx_ch;       /* 0xFF if none */
    UBYTE          policy;          /* HW_POLICY_* in force */
    UBYTE          realtime;        /* hw_set_realtime() state */
    UBYTE          uart_kind;       /* HW_UART_* */
    UBYTE          stepping;        /* BCM2712 pin controller layout: 'C' (C0), 'D' (D0), 0 other SoCs */
    struct HWStats stats;
};

/* Completion callback, BTstack block_handler shape. */
typedef void (*HWUartCallback)(void);

/* Platform: locate peripherals (device tree, per-model table), identify the
   board. Touches no hardware register except reads. Any task. Idempotent. */
BTErr hw_init(void);

/* Undo hw_init(): closes the UART if still open, removes everything. Does not
   change the power line. Any task. */
void  hw_shutdown(void);

/* Restrict the back ends (HW_POLICY_*); takes effect at the next
   hw_uart_open(). Call before hw_init() or between close and open. Any task. */
void  hw_set_policy(ULONG policy);

/* Chip power line (BT_REG_ON). on=TRUE: LPO first, line(s) high, 120 ms settle.
   on=FALSE: line low and 50 ms hold, except on a shared line, which is left
   high (returns BT_OK; check hw_power_shared()). Any task; blocks. */
BTErr hw_power(BOOL on);
BOOL  hw_power_shared(void);

/* The Bluetooth UART (PL011 or 16550). hw_uart_open must be called on the BT task (allocates signals there).
   The first open runs the loopback self-test and picks DMA, interrupts or
   polling per direction. */
BTErr hw_uart_open(ULONG baud);
BTErr hw_uart_set_baud(ULONG baud);
void  hw_uart_close(void);

/* Block transfers, BTstack style. Completion callbacks run only inside
   hw_service(), on the BT task, never from inside these calls. One send and
   one receive may be outstanding at a time. buf must stay valid until the
   callback. */
void  hw_uart_set_callbacks(HWUartCallback sent, HWUartCallback received);
void  hw_uart_send_block(const UBYTE *buf, UWORD len);
void  hw_uart_receive_block(UBYTE *buf, UWORD len);

/* Run-loop hooks: the signal mask to wait for (0 while closed), and the
   service routine to call with the signals received (any subset; extra bits
   are ignored). */
ULONG hw_signals(void);
void  hw_service(ULONG sigs);

/* While on (SCO active) the RX poll period is at most 1 ms; with DMA or
   interrupt receive it does nothing. BT task. */
void  hw_set_realtime(BOOL on);

/* Snapshot of the board and driver state. Any task (quick-safe). */
void  hw_get_info(struct HWInfo *info);

/* Six bytes, most significant first (BTstack bd_addr_t order). BTERR_NOTFOUND
   if no source gives one. Any task. */
BTErr hw_get_bdaddr_seed(UBYTE out[6]);

/* Stop DMA and interrupts at once, from any context including interrupts and
   reset handlers. No callbacks, no Wait(). The UART must be closed and
   reopened afterwards. P4 calls it immediately before ColdReboot(). */
void  hw_quiesce(void);

#endif /* BT_HW_H */
