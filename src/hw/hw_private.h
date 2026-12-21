/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

#ifndef BT_HW_PRIVATE_H
#define BT_HW_PRIVATE_H

#include <exec/types.h>
#include <exec/execbase.h>
#include <exec/libraries.h>
#include <exec/interrupts.h>
#include <exec/semaphores.h>
#include <exec/ports.h>
#include <exec/tasks.h>
#include <exec/io.h>
#include <devices/timer.h>

#include "common/compiler.h"
#include "common/errors.h"
#include "common/log.h"
#include "common/mmio.h"
#include "hw.h"
#include "hw_regs.h"

/*
 * Internal state, structures and prototypes shared by the files of src/hw/.
 * Nothing outside src/hw/ includes this header. Design: P1-hardware.md
 * sections 4 and 14.
 *
 * Context rules: functions marked "any context" touch only registers and the
 * system timer (no Wait, no allocation, no BT_LOG) and may run in an
 * interrupt, a reset handler or under Disable(). Everything else runs on a
 * task; the UART and transport functions on the BT task.
 */

#define HW_LOG(level, ...)  BT_LOG((level), BTMOD_HW, __VA_ARGS__)

/* ---- Timing and limits ---- */
#define HW_GUARD_NAME           "BoingTooth.hw"
#define HW_POWER_SETTLE_MS      120
#define HW_POWER_OFF_HOLD_MS    50
#define HW_CTS_PROBE_MS         50
#define HW_TX_STALL_MS          2000
#define HW_SERVICE_LOOPS        32
#define HW_POLL_TX_SPIN_US      2000
#define HW_BAUD_DRAIN_MS        100
#define HW_GPIO_PULL_WAIT_US    2

/* ---- Where a platform value came from ---- */
#define HW_SRC_NONE   0
#define HW_SRC_DT     1
#define HW_SRC_TABLE  2
#define HW_SRC_CONST  3

/* ---- Platform description (result of discovery) ---- */

struct HWRange          /* one /soc ranges or dma-ranges entry, 32-bit view */
{
    ULONG child;        /* bus side */
    ULONG parent;       /* CPU (ranges) or physical (dma-ranges) side, low 32 bits */
    ULONG size;
};

struct HWMemRange { ULONG base; ULONG size; };   /* /memory reg entries below 4 GiB */

struct HWPowerLine
{
    UBYTE kind;         /* HW_PWR_* */
    UBYTE pin;          /* expander offset or SoC GPIO */
    UBYTE active_high;  /* from the GPIO flags cell: 0 = GPIO_ACTIVE_HIGH */
    UBYTE shared;       /* line also powers Wi-Fi */
};

struct HWPinCfg { UBYTE pin; UBYTE fsel; UBYTE pull; UBYTE valid; };  /* pull: DT encoding */

#define HW_PINCFG_CTS   0       /* indices into HWPlatform.pins[] */
#define HW_PINCFG_RTS   1
#define HW_PINCFG_TXD   2
#define HW_PINCFG_RXD   3
#define HW_PINCFG_LPO   4
#define HW_PINCFG_COUNT 5

#define HW_MAX_RANGES       4
#define HW_MAX_DMA_RANGES   2
#define HW_MAX_MEM          8

struct HWPlatform
{
    UBYTE  model, soc, src_uart, src_power, src_irq, src_dma, src_lpo, src_flow;
    UBYTE  uart_kind;       /* HW_UART_*, from the SoC */
    ULONG  revision;
    CONST_STRPTR model_name;

    struct HWRange ranges[HW_MAX_RANGES];         UBYTE n_ranges;     /* /soc ranges (Emu68-rewritten) */
    struct HWRange dma_ranges[HW_MAX_DMA_RANGES]; UBYTE n_dma_ranges; /* /soc dma-ranges */
    struct HWMemRange mem[HW_MAX_MEM];            UBYTE n_mem;        /* /memory reg */

    ULONG  periph_cpu;      /* CPU address of bus 0x7E000000 */
    ULONG  uart_bus, uart_cpu;
    ULONG  gpio_cpu, cprman_cpu, dma_bus, dma_cpu, stimer_cpu, armctrl_cpu;
    ULONG  osc_hz;          /* /clocks/clk-osc clock-frequency */
    UWORD  dma_mask;
    UBYTE  irq_kind; UWORD irq_number;
    UBYTE  fifo_depth;
    UBYTE  flow_wired;
    ULONG  dt_periphid;     /* UART node arm,primecell-periphid, 0 if absent */
    ULONG  dt_max_speed;    /* bluetooth node max-speed, 0 if absent */
    ULONG  max_speed;       /* dt_max_speed, else table, else HW_BAUD_LIMIT */
    UBYTE  lpo_needed;      /* GPIO 43 GPCLK2 is the chip's LPO */
    UBYTE  armctrl_ok;      /* interrupt controller node is brcm,bcm2836-armctrl-ic */
    struct HWPowerLine power, power_alt;   /* power_alt.kind == HW_PWR_NONE if absent */
    struct HWPinCfg pins[HW_PINCFG_COUNT]; /* 30 CTS, 31 RTS, 32 TXD, 33 RXD, 43 LPO */
    UBYTE  bd_dt[6]; UBYTE bd_dt_valid;    /* local-bd-address, converted to MSB-first */

    /* BCM2712 only (hw_dt.c probe through /emu68/bcm2712-mmio, hw_bcm2712.c) */
    ULONG  uart_clock_dt;   /* clock-frequency of the UART node: the 16550's fixed clock */
    ULONG  gio_cpu;         /* brcmstb gio block that holds BT_ON */
    ULONG  pinctrl_cpu;     /* pin controller of GPIO 0..53 */
    UBYTE  pctl_d0_dt;      /* the device tree says D0 (compatible or gio bank widths) */
    UBYTE  stepping;        /* layout in use: 'C' or 'D' (hw_bcm2712_init) */
};

/* ---- Model table entry (hw_models.c) ---- */

struct HWModelEntry
{
    UBYTE  rev_type;        /* board revision bits 11:4 (new-style codes) */
    UBYTE  model;           /* HW_MODEL_* */
    UBYTE  soc;
    CONST_STRPTR name;
    UBYTE  power_kind, power_pin, power_shared;
    UBYTE  power_alt_pin;   /* 0xFF if none */
    UBYTE  lpo_needed;
    UBYTE  flow_wired;
    UWORD  dma_mask;
    UBYTE  irq_kind; UWORD irq_number;
    UBYTE  fifo_depth;
    ULONG  max_speed;
};

/* ---- Driver state ---- */

struct HWRxReq { UBYTE *buf; UWORD len; UWORD got; UBYTE pending; };
struct HWTxReq { const UBYTE *buf; UWORD len; UWORD off; UBYTE busy; volatile UBYTE done;
                 ULONG t_start; ULONG expect_us; };

#define HW_SOFTRING_SIZE  4096          /* power of two, bytes */
#define HW_SOFTRING_MASK  (HW_SOFTRING_SIZE - 1)
struct HWSoftRing { volatile UWORD head; volatile UWORD tail; UBYTE data[HW_SOFTRING_SIZE]; };

#define HW_DMA_SEGS       16
#define HW_DMA_SEG_WORDS  256           /* chars per RX segment, 1 KiB */
#define HW_DMA_TX_WORDS   1024          /* chars per TX DMA run, 4 KiB */
#define HW_DMA_ARMED_MAX  (HW_DMA_SEGS - 1)
#define HW_DMA_CB_TX      HW_DMA_SEGS   /* cb[16] is the TX control block */
#define HW_DMA_N_CB       (HW_DMA_SEGS + 1)
#define HW_DMA_ALIGN      64
#define HW_DMA_MEM_SIZE   (HW_DMA_N_CB * 32 + HW_DMA_SEGS * HW_DMA_SEG_WORDS * 4 + \
                           HW_DMA_TX_WORDS * 4 + HW_DMA_ALIGN)

struct HWDmaCB          /* BCM DMA control block, 32 bytes, 32-byte aligned, stored LE */
{
    ULONG ti, source_ad, dest_ad, txfr_len, stride, nextconbk, reserved[2];
};

struct HWDma
{
    UBYTE  tx_ch, rx_ch;            /* 0xFF if not claimed */
    APTR   mem_raw; ULONG mem_size; APTR mem_mh;  /* allocation (mem_mh != NULL: Allocate()) */
    struct HWDmaCB *cb;             /* cb[0..15] RX segments, cb[16] TX */
    ULONG  cb_bus;                  /* bus address of cb[0] */
    ULONG *rx_ring;  ULONG rx_ring_bus;   /* HW_DMA_SEGS * HW_DMA_SEG_WORDS words */
    ULONG *tx_words; ULONG tx_words_bus;  /* HW_DMA_TX_WORDS words */
    UWORD  rx_cons;                 /* next word to consume, 0 .. SEGS*SEG_WORDS-1 */
    UBYTE  q[HW_DMA_SEGS]; UBYTE q_head, q_count;  /* armed segments in DMA order */
    UBYTE  tail;                    /* last armed segment (its nextconbk = 0) */
    UWORD  tx_chunk;                /* chars in the TX run in flight */
    UBYTE  rx_error;                /* set by hw_dma_rx_collect(): demote RX */
    UBYTE  tx_error;                /* set by hw_dma_tx_poll(): demote TX */
};

/*
 * The two UARTs behind one set of operations (hw_pl011.c, hw_ns16550.c). The
 * transport code (hw_uart.c, hw_pio.c, hw_irq.c) says what it wants with the
 * mode bits, the interrupt sources and the wait conditions below; each UART
 * turns that into its own registers. Functions marked "any context" touch only
 * registers.
 */

/* Line mode (hw.umode, HWUartOps.mode) */
#define HW_UM_ON        0x01    /* transmitter and receiver on; 0 = UART off */
#define HW_UM_FLOW      0x02    /* automatic RTS/CTS */
#define HW_UM_RTS       0x04    /* RTS asserted while automatic flow control is off */
#define HW_UM_HOLD      0x08    /* RTS deasserted, whatever the other bits say */
#define HW_UM_LOOP      0x10    /* internal loopback, the pins see nothing */

/* Interrupt sources, as the transport sees them */
#define HW_UI_RX        0x01    /* data received, receive timeout */
#define HW_UI_RXERR     0x02    /* overrun, break, framing, parity */
#define HW_UI_TX        0x04    /* room in the transmit FIFO */

/* Conditions for hw_u_wait() and HWUartOps.test */
#define HW_UW_NOT_BUSY  0       /* the transmitter shifts nothing out */
#define HW_UW_TX_IDLE   1       /* transmit FIFO empty and not busy */
#define HW_UW_RX_EMPTY  2
#define HW_UW_RX_READY  3

struct HWUartOps
{
    const char *name;
    BOOL  (*identify)(void);                    /* hw_init: is the UART there (logs why not) */
    BOOL  (*was_enabled)(void);                 /* somebody enabled it before hw_init() */
    BOOL  (*reset)(void);                       /* off, interrupts off, FIFOs flushed, 8N1; FALSE: busy */
    BTErr (*clock)(ULONG baud, ULONG *clock);   /* a reference clock that reaches baud */
    BOOL  (*reachable)(ULONG clock, ULONG baud);
    BOOL  (*program)(ULONG clock, ULONG baud);  /* divisors, the UART off */
    void  (*mode)(UWORD um);                    /* HW_UM_*; any context */
    BOOL  (*test)(UBYTE cond);                  /* HW_UW_*; any context */
    ULONG (*rx_get)(void);                      /* data | UART_DR_* error bits; any context */
    BOOL  (*tx_full)(void);                     /* any context */
    void  (*tx_put)(UBYTE c);                   /* any context */
    BOOL  (*cts)(void);                         /* the peer lets us send */
    void  (*int_set)(UWORD ui);                 /* the whole mask, HW_UI_*; any context */
    UWORD (*int_get)(void);                     /* any context */
    ULONG (*int_raw)(void);                     /* interrupt: what is pending, 0 if nothing */
    UWORD (*int_sources)(ULONG raw);            /* HW_UI_* of a raw value */
    void  (*int_ack)(ULONG raw);                /* clear what needs clearing after service */
    void  (*dma_ctl)(ULONG dmacr);              /* PL011 DMACR bits; nothing without DMA */
    ULONG clock_target;                         /* rate to ask the firmware for, 0: fixed clock */
};

extern const struct HWUartOps hw_pl011_ops;
extern const struct HWUartOps hw_ns16550_ops;

struct HWState
{
    ULONG  flags;                   /* HWF_* */
    ULONG  policy;
    struct HWPlatform plat;
    const struct HWUartOps *u;      /* chosen by hw_init() from the SoC */
    APTR   dt_base, mb_base;
    struct Library *gic_base;
    struct SignalSemaphore guard;   /* public "BoingTooth.hw", single instance */

    /* UART */
    struct Task *task;              /* BT task, set by hw_uart_open() */
    BYTE   sig_kick;                /* kick + interrupt signal */
    ULONG  baud, uart_clock, max_baud;
    UBYTE  tx_mode, rx_mode;
    UBYTE  realtime;                /* hw_set_realtime() */
    UBYTE  flow_active;
    UWORD  umode;                   /* HW_UM_* of normal operation: ON, + FLOW or + RTS */
    HWUartCallback sent_cb, received_cb;
    struct HWRxReq rx;
    struct HWTxReq tx;
    struct HWSoftRing soft;         /* POLL and IRQ RX */
    volatile UBYTE rx_masked;       /* IRQ: RX interrupts masked because the soft ring is full */
    ULONG  last_rx_us;              /* system timer at the last received byte */

    /* poll timer (BT task) */
    struct MsgPort *tport; struct timerequest *treq; UBYTE t_armed; ULONG t_deadline;

    /* interrupts */
    struct Interrupt irq_int;       /* is_Code = hw_irq_stub, is_Data = &hw */
    UBYTE  irq_attached;

    /* DMA */
    struct HWDma dma;

    /* power */
    UBYTE  power_state, power_alt_raised, cts_probe_pending;
    UBYTE  lpo_state;

    /* reset handler */
    struct MsgPort *kport; struct IOStdReq *kreq; struct Interrupt reset_int;
    volatile UBYTE reset_pending;

    struct HWStats stats;
    UBYTE  bdaddr_source;
};

extern struct HWState hw;           /* defined in hw_main.c */

/* Global library base provided by P7 (device base file) */
extern struct ExecBase *SysBase;

/* ---- hw_main.c ---- */
BTErr hw_reset_handler_add(void);
void  hw_reset_handler_remove(void);
/* Reset handler in interrupt context: hw_quiesce(), reset_pending = 1, Signal. */
ULONG hw_reset_handler_c(REGARG(struct HWState *hs, "a1"));
extern void hw_reset_stub(void);     /* asm: jsr hw_reset_handler_c; moveq #0,d0; rts */

/* ---- hw_models.c ---- */
const struct HWModelEntry *hw_model_lookup(ULONG revision);
UBYTE        hw_model_soc_from_revision(ULONG revision);
CONST_STRPTR hw_model_name(UBYTE model);

/* ---- hw_dt.c ---- */
BTErr hw_dt_probe(struct HWPlatform *p);        /* any SoC: picks the BCM2712 probe itself */
BOOL  hw_dt_is_bcm2712(void);                   /* /emu68/bcm2712-mmio exists */
BOOL  hw_dt_get_revision(ULONG *rev);           /* /system/linux,revision */
ULONG hw_dt_bus_to_cpu(const struct HWPlatform *p, ULONG bus);
ULONG hw_dt_bus_for_dma(const struct HWPlatform *p, ULONG cpu, ULONG len);

/* ---- hw_mbox.c ---- (BOOL: TRUE = firmware answered, status words OK) ---- */
BOOL  hw_mbox_open(void);
void  hw_mbox_close(void);
BOOL  hw_mbox_get_revision(ULONG *rev);
BOOL  hw_mbox_get_mac(UBYTE mac[6]);
BOOL  hw_mbox_get_serial(ULONG *hi, ULONG *lo);
BOOL  hw_mbox_get_clock_state(ULONG id, ULONG *state);
BOOL  hw_mbox_set_clock_state(ULONG id, ULONG on);
BOOL  hw_mbox_get_clock_rate(ULONG id, ULONG *hz);
BOOL  hw_mbox_set_clock_rate(ULONG id, ULONG hz, ULONG *actual);
BOOL  hw_mbox_get_dma_channels(ULONG *mask);
BOOL  hw_mbox_exp_get(UBYTE pin, ULONG *state);
BOOL  hw_mbox_exp_set(UBYTE pin, ULONG state);

/* ---- hw_time.c ---- */
ULONG  hw_time_us(void);                    /* any context */
void   hw_delay_us(ULONG us);               /* any context, <= 2000 us */
BTErr  hw_delay_ms(ULONG ms);               /* any task; blocks */
BOOL   hw_timer_open(void);                 /* BT task */
void   hw_timer_close(void);
void   hw_timer_schedule(void);
void   hw_timer_collect(void);

/* ---- hw_gpio.c ---- */
void   hw_gpio_set_function(UBYTE pin, UBYTE fsel);
UBYTE  hw_gpio_get_function(UBYTE pin);
void   hw_gpio_set_pulls(const UBYTE *pins, const UBYTE *pulls, UBYTE n);
void   hw_gpio_write(UBYTE pin, BOOL high);
BOOL   hw_gpio_read(UBYTE pin);
void   hw_gpio_setup_uart(BOOL flow);
void   hw_gpio_isolate_tx(BOOL isolate);

/* ---- hw_clock.c ---- */
BTErr  hw_lpo_ensure(void);
UBYTE  hw_lpo_check(void);
BTErr  hw_uart_clock_ensure(ULONG baud, ULONG *clock);
BOOL   hw_baud_divisors(ULONG clock, ULONG baud, UWORD *ibrd, UBYTE *fbrd, ULONG *actual);

/* ---- hw_bcm2712.c ---- (pin controller and gio of the BCM2712) ---- */
void   hw_bcm2712_init(struct HWPlatform *p);  /* checks the stepping on the registers */
void   hw_bcm2712_setup_uart(void);            /* UART pins to uart0, with their pulls */
void   hw_gio_write(UBYTE pin, BOOL high);     /* also makes the pin an output, level first */
BOOL   hw_gio_read(UBYTE pin);                 /* the level, input or output */

/* ---- hw_power.c ---- */
void   hw_power_cts_probe(void);

/* ---- hw_pio.c ---- (soft ring: single producer, single consumer) ---- */
void   hw_pio_rx_drain(struct HWState *hs);                       /* any context */
BOOL   hw_pio_tx_fill(struct HWState *hs, ULONG budget_us);       /* any context; TRUE = block in FIFO */
UWORD  hw_pio_rx_copy(UBYTE *dst, UWORD max);
UWORD  hw_pio_rx_free(void);
void   hw_pio_rx_reset(void);

/* ---- hw_irq.c ---- */
BOOL   hw_irq_attach(void);
void   hw_irq_detach(void);
void   hw_irq_quiesce(void);                                      /* any context */
ULONG  hw_irq_handler(REGARG(struct HWState *hs, "a1"));          /* interrupt context */
extern void hw_irq_stub(void);       /* asm: jsr hw_irq_handler; moveq #0,d0; rts (Z set) */

/* ---- hw_dma.c ---- */
BOOL   hw_dma_setup(void);
void   hw_dma_teardown(void);
void   hw_dma_rx_start(void);
void   hw_dma_rx_stop(void);
UWORD  hw_dma_rx_collect(UBYTE *dst, UWORD max);
BOOL   hw_dma_tx_start(const UBYTE *buf, UWORD len);
BOOL   hw_dma_tx_poll(void);                                      /* TRUE = whole block sent */
UWORD  hw_dma_tx_sent_chars(void);
void   hw_dma_abort_all(void);                                    /* any context */

/* ---- hw_uart.c ---- (hw_uart_open/close/... are public in hw.h) ---- */
BOOL   hw_tx_progress(void);                                      /* TX part of the service loop */
BOOL   hw_u_wait(UBYTE cond, ULONG us);                           /* HW_UW_* within us; any context */

/* Turn interrupt sources on or off in the current mask (caller: Disable() or interrupt) */
static inline void hw_u_int_enable(UWORD ui, BOOL on)
{
    UWORD m = hw.u->int_get();

    hw.u->int_set((UWORD)(on ? (m | ui) : (m & ~ui)));
}

/* ---- Register access helpers (CPU address from the platform) ---- */
#define HW_UART_REG(off)    ((volatile void *)(hw.plat.uart_cpu + (off)))
#define HW_GPIO_REG(off)    ((volatile void *)(hw.plat.gpio_cpu + (off)))
#define HW_CM_REG(off)      ((volatile void *)(hw.plat.cprman_cpu + (off)))
#define HW_DMA_REG(ch, off) ((volatile void *)(hw.plat.dma_cpu + (ULONG)(ch) * DMA_CH_STRIDE + (off)))
#define HW_DMA_GLOBAL(off)  ((volatile void *)(hw.plat.dma_cpu + (off)))
#define HW_ARMCTRL_REG(off) ((volatile void *)(hw.plat.armctrl_cpu + (off)))
#define HW_STIMER_REG(off)  ((volatile void *)(hw.plat.stimer_cpu + (off)))

#define HW_RD(off)          rd32le(HW_UART_REG(off))
#define HW_WR(off, v)       wr32le(HW_UART_REG(off), (v))

#endif /* BT_HW_PRIVATE_H */
