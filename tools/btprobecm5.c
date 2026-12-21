/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * C:BTProbeCM5 - checks, step by step, the Bluetooth hardware of a BCM2712
 * board (Raspberry Pi 5, CM5, CM5 Lite, Pi 500) under Emu68, before
 * boingtooth.device supports it. Experimental branch cm5-experimental.
 *
 * Without switches it only reads: the device tree and the registers of the
 * Bluetooth UART (a 16550, brcm,bcm7271-uart), of the pin controller and of
 * the GPIO block that holds BT_ON. Each switch adds one step that writes:
 *
 *   MUX    GPIO 24..27 to uart0 with the pulls of the Pi 5 device tree
 *   LOOP   16550 internal loopback test (MCR.LOOP), the pins see nothing
 *   POWER  UART open at 115200 with RTS asserted, then BT_ON (GPIO 29) high
 *   HCI    HCI_Reset, Read_Local_Version, Read_BD_ADDR (implies MUX, POWER)
 *   IRQ    the same HCI exchange received by the GIC interrupt through
 *          gic400.library (implies HCI)
 *   BAUD   0xFC18 to that rate, the UART follows, Read_Local_Version again,
 *          then back to 115200 (implies HCI)
 *   OFF    BT_ON low at the end
 *   NOFLOW RTS/CTS off (MCR.AFE clear, RTS held asserted)
 *   CMD    raw H4 packets in hex (CMD=01030C00 CMD=01011000 ...), each sent
 *          after power-up and followed by 3 s of listening; no reset first
 *   DIV    16550 divisor forced for 115200 (default: clock / (16 * baud))
 *   TRACE  every byte sent to and received from the chip, in hex
 *
 * STEPPING=C0|D0 overrides the pin controller layout found by the probe.
 * Facts behind the tables: Linux rpi-6.12.y pinctrl-bcm2712.c (C0 and D0
 * GPIO_REGS and PIN tables), gpio-brcmstb.c (bank layout, IODIR 1 = input),
 * 8250_bcm7271.c and 8250_port.c (PORT_BCM7271: 32-byte FIFO, AFE).
 *
 * Return codes: 0 every step passed, 5 a step failed, 10 the hardware was not
 * found, 20 bad arguments.
 */

#include <exec/types.h>
#include <exec/execbase.h>
#include <exec/interrupts.h>
#include <dos/dos.h>
#include <dos/rdargs.h>
#include <workbench/startup.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <proto/utility.h>
#include <proto/devicetree.h>
#include <proto/gic400.h>

#include "compiler.h"
#include "config.h"
#include "libc_min.h"
#include "mmio.h"

extern struct ExecBase *SysBase;
extern struct DosLibrary *DOSBase;
extern struct Library *UtilityBase;

APTR DeviceTreeBase;
struct Library *GIC400_Base;

#define PR(fmt, ...)    Printf((CONST_STRPTR)(fmt), ##__VA_ARGS__)

static const char version[] __attribute__((used)) = VERSION_STRING;

#define TEMPLATE "MUX/S,LOOP/S,POWER/S,HCI/S,IRQ/S,BAUD/K/N,OFF/S,STEPPING/K,TRACE/S,NOFLOW/S,CMD/K/M,DIV/K/N"
enum { A_MUX, A_LOOP, A_POWER, A_HCI, A_IRQ, A_BAUD, A_OFF, A_STEPPING, A_TRACE, A_NOFLOW, A_CMD, A_DIV, A_COUNT };

/* ---- 16550 (reg-shift 2, 32-bit access) ---- */
#define U_RBR   0x00        /* read, DLAB 0 */
#define U_THR   0x00        /* write, DLAB 0 */
#define U_DLL   0x00        /* DLAB 1 */
#define U_IER   0x04
#define U_DLM   0x04        /* DLAB 1 */
#define U_IIR   0x08        /* read */
#define U_FCR   0x08        /* write */
#define U_LCR   0x0C
#define U_MCR   0x10
#define U_LSR   0x14
#define U_MSR   0x18
#define U_SCR   0x1C

#define IER_RDI     0x01
#define IER_THRI    0x02
#define IER_RLSI    0x04
#define IIR_NO_INT  0x01
#define IIR_ID_MASK 0x0F
#define IIR_RX_TIMEOUT 0x0C
#define FCR_ENABLE  0x01
#define FCR_CLR_RX  0x02
#define FCR_CLR_TX  0x04
#define FCR_TRIG_16 0x80    /* PORT_BCM7271 rxtrig_bytes {1, 8, 16, 30} */
#define LCR_8N1     0x03
#define LCR_DLAB    0x80
#define MCR_DTR     0x01
#define MCR_RTS     0x02
#define MCR_LOOP    0x10
#define MCR_AFE     0x20
#define LSR_DR      0x01
#define LSR_OE      0x02
#define LSR_PE      0x04
#define LSR_FE      0x08
#define LSR_BI      0x10
#define LSR_THRE    0x20
#define LSR_TEMT    0x40
#define MSR_CTS     0x10

/* ---- brcmstb GPIO bank (stride 0x20) ---- */
#define GIO_ODEN    0x00
#define GIO_DATA    0x04
#define GIO_IODIR   0x08    /* 1 = input */
#define GIO_BANK    0x20

/* ---- Pins ---- */
#define PIN_RTS     24
#define PIN_CTS     25
#define PIN_TXD     26
#define PIN_RXD     27
#define PIN_WL_ON   28
#define PIN_BT_ON   29

#define PULL_NONE   0
#define PULL_DOWN   1
#define PULL_UP     2

#define STEP_UNKNOWN 0
#define STEP_C0      1
#define STEP_D0      2

/* Mux and pull registers of GPIO 24..35 (Linux pinctrl-bcm2712.c GPIO_REGS) */
struct PinReg { UBYTE mux_off, mux_shift, pull_off, pull_shift; };

static const struct PinReg c0_regs[12] =
{
    { 0x0C, 0, 0x24, 2 }, { 0x0C, 4, 0x24, 4 }, { 0x0C, 8, 0x24, 6 }, { 0x0C, 12, 0x24, 8 },
    { 0x0C, 16, 0x24, 10 }, { 0x0C, 20, 0x24, 12 }, { 0x0C, 24, 0x24, 14 }, { 0x0C, 28, 0x24, 16 },
    { 0x10, 0, 0x24, 18 }, { 0x10, 4, 0x24, 20 }, { 0x10, 8, 0x24, 22 }, { 0x10, 12, 0x24, 24 },
};

static const struct PinReg d0_regs[12] =
{
    { 0x08, 0, 0x14, 12 }, { 0x08, 4, 0x14, 14 }, { 0x08, 8, 0x14, 16 }, { 0x08, 12, 0x14, 18 },
    { 0x08, 16, 0x14, 20 }, { 0x08, 20, 0x14, 22 }, { 0x08, 24, 0x14, 24 }, { 0x08, 28, 0x14, 26 },
    { 0x0C, 0, 0x14, 28 }, { 0x0C, 4, 0x18, 0 }, { 0x0C, 8, 0x18, 2 }, { 0x0C, 12, 0x18, 4 },
};

/* uart0 function number of GPIO 24..27 (PIN tables: fsel = index + 1) */
static const UBYTE c0_uart0[4] = { 3, 4, 4, 4 };
static const UBYTE d0_uart0[4] = { 4, 4, 4, 4 };
/* sd2 function number of GPIO 30..35, the Wi-Fi SDIO lines, as set by the firmware */
#define C0_SD2      4
#define D0_SD2      1

/* ---- Probe state ---- */

struct Window { ULONG cpu_hi, cpu_lo, m68k, size; };

#define MAX_WINDOWS 8

struct Probe
{
    struct Window win[MAX_WINDOWS]; UBYTE n_win;
    ULONG soc_cpu_hi, soc_cpu_lo;   /* CPU address of soc bus address 0 */
    ULONG uart, pinctrl, gio, stimer;   /* m68k addresses, 0 if not found */
    ULONG uart_bus, pinctrl_bus, gio_bus;
    ULONG uart_clock;
    UWORD irq;                      /* GIC id, 0 if none */
    UBYTE bt_pin;
    UBYTE gio_width1;               /* second bank width of the gio node */
    UBYTE stepping, stepping_dt;
    char  pinctrl_compat[40];
    UBYTE bd_dt[6]; UBYTE bd_dt_ok;
    ULONG max_speed;

    /* interrupt test */
    struct Interrupt isr;
    volatile ULONG irq_count, irq_spurious;
    volatile UWORD ring_head, ring_tail;
    UBYTE ring[512];
    UBYTE use_irq;
    UBYTE trace;
    UBYTE flow;
    UWORD force_div;
};

static struct Probe pr;

/* ---- Small helpers ---- */

static ULONG u_rd(ULONG off)        { return rd32le((volatile void *)(pr.uart + off)) & 0xFFUL; }
static void  u_wr(ULONG off, ULONG v) { wr32le((volatile void *)(pr.uart + off), v & 0xFFUL); }
static ULONG reg_rd(ULONG base, ULONG off) { return rd32le((volatile void *)(base + off)); }
static void  reg_wr(ULONG base, ULONG off, ULONG v) { wr32le((volatile void *)(base + off), v); }

static ULONG now_us(void)
{
    return pr.stimer != 0 ? reg_rd(pr.stimer, 0x04) : 0;
}

static void delay_ms(ULONG ms)
{
    /* 50 ticks a second; at least one tick */
    Delay((ms + 19) / 20);
}

static BOOL broken(void)
{
    return (SetSignal(0, 0) & SIGBREAKF_CTRL_C) != 0;
}

/* ---- Device tree ---- */

static const void *dt_prop(APTR key, const char *name, ULONG *len)
{
    APTR p;

    if (key == NULL)
        return NULL;
    p = DT_FindProperty(key, (CONST_STRPTR)name);
    if (p == NULL)
        return NULL;
    if (len != NULL)
        *len = DT_GetPropLen(p);
    return DT_GetPropValue(p);
}

/* Presence of a property, empty ones included (their value pointer is NULL) */
static BOOL dt_has(APTR key, const char *name)
{
    return key != NULL && DT_FindProperty(key, (CONST_STRPTR)name) != NULL;
}

static BOOL dt_u32(APTR key, const char *name, ULONG idx, ULONG *out)
{
    ULONG len = 0;
    const ULONG *v = (const ULONG *)dt_prop(key, name, &len);

    if (v == NULL || (idx + 1) * 4UL > len)
        return FALSE;
    *out = v[idx];
    return TRUE;
}

static const char *dt_str(APTR key, const char *name)
{
    ULONG len = 0;
    const char *v = (const char *)dt_prop(key, name, &len);

    if (v == NULL || len == 0 || v[len - 1] != '\0')
        return NULL;
    return v;
}

/* TRUE if one string of the list contains needle */
static BOOL dt_list_contains(APTR key, const char *prop, const char *needle)
{
    ULONG len = 0, off = 0, n = (ULONG)strlen(needle);
    const char *v = (const char *)dt_prop(key, prop, &len);

    if (v == NULL)
        return FALSE;
    for (; off + n <= len; off++)
        if (strncmp(v + off, needle, n) == 0)
            return TRUE;
    return FALSE;
}

/* CPU (64-bit) address to the m68k address of an Emu68 window, 0 if none */
static ULONG cpu_to_m68k(ULONG hi, ULONG lo, ULONG len)
{
    UBYTE i;

    for (i = 0; i < pr.n_win; i++)
    {
        const struct Window *w = &pr.win[i];

        if (hi == w->cpu_hi && lo >= w->cpu_lo && lo - w->cpu_lo + len <= w->size)
            return w->m68k + (lo - w->cpu_lo);
    }
    return 0;
}

static ULONG bus_to_m68k(ULONG bus, ULONG len)
{
    ULONG lo = pr.soc_cpu_lo + bus;
    ULONG hi = pr.soc_cpu_hi + (lo < bus ? 1 : 0);

    return cpu_to_m68k(hi, lo, len);
}

static void dt_read_windows(void)
{
    APTR key = DT_OpenKey((CONST_STRPTR)"/emu68/bcm2712-mmio");
    APTR p;

    pr.n_win = 0;
    if (key == NULL)
        return;

    for (p = DT_GetProperty(key, NULL); p != NULL; p = DT_GetProperty(key, p))
    {
        const ULONG *v = (const ULONG *)DT_GetPropValue(p);
        ULONG len = DT_GetPropLen(p);

        if (len == 16 && pr.n_win < MAX_WINDOWS)
        {
            struct Window *w = &pr.win[pr.n_win++];

            w->cpu_hi = v[0];
            w->cpu_lo = v[1];
            w->m68k = v[2];
            w->size = v[3];
            PR("  window %-8s CPU 0x%02lx_%08lx -> m68k 0x%08lx, 0x%08lx bytes\n",
               (LONG)DT_GetPropName(p), (LONG)w->cpu_hi, (LONG)w->cpu_lo, (LONG)w->m68k, (LONG)w->size);
        }
    }
    DT_CloseKey(key);
}

/* Child of parent whose phandle is ph */
static APTR dt_child_by_phandle(APTR parent, ULONG ph)
{
    APTR c;
    ULONG v;

    for (c = DT_GetChild(parent, NULL); c != NULL; c = DT_GetChild(parent, c))
        if (dt_u32(c, "phandle", 0, &v) && v == ph)
            return c;
    return NULL;
}

/* TRUE if hay contains needle (libc_min has no strstr) */
static BOOL str_contains(const char *hay, const char *needle)
{
    ULONG n = (ULONG)strlen(needle);

    for (; *hay != '\0'; hay++)
        if (strncmp(hay, needle, n) == 0)
            return TRUE;
    return FALSE;
}

/* First child of parent whose compatible contains needle and not reject */
static APTR dt_child_by_compat(APTR parent, const char *needle, const char *reject)
{
    APTR c;

    for (c = DT_GetChild(parent, NULL); c != NULL; c = DT_GetChild(parent, c))
        if (dt_list_contains(c, "compatible", needle) &&
            (reject == NULL || !dt_list_contains(c, "compatible", reject)))
            return c;
    return NULL;
}

static BOOL dt_probe(void)
{
    APTR aliases, bt, uart, soc, gio, pc, tm;
    const char *alias;
    char path[96];
    ULONG len = 0, v;
    const ULONG *cells;

    PR("Device tree\n");
    dt_read_windows();
    if (pr.n_win == 0)
    {
        PR("  no /emu68/bcm2712-mmio: this Emu68 is not a BCM2712 build\n");
        return FALSE;
    }

    aliases = DT_OpenKey((CONST_STRPTR)"/aliases");
    alias = dt_str(aliases, "bluetooth");
    if (alias == NULL || strlen(alias) >= sizeof(path))
    {
        PR("  no /aliases/bluetooth\n");
        if (aliases != NULL)
            DT_CloseKey(aliases);
        return FALSE;
    }
    strcpy(path, alias);
    DT_CloseKey(aliases);

    bt = DT_OpenKey((CONST_STRPTR)path);
    uart = bt != NULL ? DT_GetParent(bt) : NULL;
    soc = uart != NULL ? DT_GetParent(uart) : NULL;
    if (bt == NULL || uart == NULL || soc == NULL)
    {
        PR("  %s not found\n", (LONG)path);
        return FALSE;
    }
    PR("  bluetooth  %s\n", (LONG)path);

    /* soc ranges <child(1) parent(2) size(1)>: CPU address of bus 0 */
    cells = (const ULONG *)dt_prop(soc, "ranges", &len);
    if (cells == NULL || len < 16)
    {
        PR("  soc node has no usable ranges\n");
        return FALSE;
    }
    pr.soc_cpu_hi = cells[1];
    pr.soc_cpu_lo = cells[2] - cells[0];
    PR("  soc %s: bus 0 = CPU 0x%02lx_%08lx\n", (LONG)DT_GetKeyName(soc), (LONG)pr.soc_cpu_hi,
       (LONG)pr.soc_cpu_lo);

    /* UART */
    if (!dt_list_contains(uart, "compatible", "brcm,bcm7271-uart"))
        PR("  WARNING: the UART is not brcm,bcm7271-uart (%s)\n", (LONG)dt_str(uart, "compatible"));
    if (dt_u32(uart, "reg", 0, &v))
    {
        pr.uart_bus = v;
        pr.uart = bus_to_m68k(v, 0x20);
    }
    if (!dt_u32(uart, "clock-frequency", 0, &pr.uart_clock))
        pr.uart_clock = 0;
    cells = (const ULONG *)dt_prop(uart, "interrupts", &len);
    if (cells != NULL && len >= 12 && cells[0] == 0)
        pr.irq = (UWORD)(cells[1] + 32);
    PR("  UART %s at bus 0x%08lx -> m68k 0x%08lx, clock %lu Hz, GIC id %lu, rtscts %s, auto-flow %s\n",
       (LONG)DT_GetKeyName(uart), (LONG)pr.uart_bus, (LONG)pr.uart, (LONG)pr.uart_clock, (LONG)pr.irq,
       (LONG)(dt_has(uart, "uart-has-rtscts") ? "yes" : "no"),
       (LONG)(dt_has(uart, "auto-flow-control") ? "yes" : "no"));

    /* bluetooth node */
    if (!dt_u32(bt, "max-speed", 0, &pr.max_speed))
        pr.max_speed = 0;
    {
        const UBYTE *a = (const UBYTE *)dt_prop(bt, "local-bd-address", &len);

        if (a != NULL && len >= 6)
        {
            UBYTE i, z = 0;

            for (i = 0; i < 6; i++)
            {
                pr.bd_dt[i] = a[5 - i];
                z += a[i] == 0;
            }
            pr.bd_dt_ok = z != 6;
        }
    }
    PR("  bluetooth: %s, max-speed %lu, local-bd-address %s %02lx:%02lx:%02lx:%02lx:%02lx:%02lx\n",
       (LONG)dt_str(bt, "compatible"), (LONG)pr.max_speed, (LONG)(pr.bd_dt_ok ? "set" : "empty"),
       (LONG)pr.bd_dt[0], (LONG)pr.bd_dt[1], (LONG)pr.bd_dt[2], (LONG)pr.bd_dt[3], (LONG)pr.bd_dt[4],
       (LONG)pr.bd_dt[5]);

    /* BT_ON: shutdown-gpios <&gio pin flags> */
    cells = (const ULONG *)dt_prop(bt, "shutdown-gpios", &len);
    gio = (cells != NULL && len >= 12) ? dt_child_by_phandle(soc, cells[0]) : NULL;
    if (gio != NULL)
    {
        pr.bt_pin = (UBYTE)cells[1];
        if (dt_u32(gio, "reg", 0, &v))
        {
            pr.gio_bus = v;
            pr.gio = bus_to_m68k(v, 0x40);
        }
        if (dt_u32(gio, "brcm,gpio-bank-widths", 1, &v))
            pr.gio_width1 = (UBYTE)v;
        PR("  BT_ON: %s pin %lu %s, at bus 0x%08lx -> m68k 0x%08lx, bank widths 32/%lu\n",
           (LONG)DT_GetKeyName(gio), (LONG)pr.bt_pin, (LONG)((cells[2] & 1) ? "active low" : "active high"),
           (LONG)pr.gio_bus, (LONG)pr.gio, (LONG)pr.gio_width1);
    }
    else
        PR("  no shutdown-gpios on the bluetooth node\n");

    /* Pin controller (not the always-on one): brcm,bcm2712[c0|d0]-pinctrl */
    pc = dt_child_by_compat(soc, "-pinctrl", "aon");
    if (pc != NULL && !dt_list_contains(pc, "compatible", "bcm2712"))
        pc = NULL;
    if (pc != NULL)
    {
        const char *s = dt_str(pc, "compatible");

        if (s != NULL)
        {
            strncpy(pr.pinctrl_compat, s, sizeof(pr.pinctrl_compat) - 1);
            pr.pinctrl_compat[sizeof(pr.pinctrl_compat) - 1] = '\0';
        }
        if (dt_u32(pc, "reg", 0, &v))
        {
            pr.pinctrl_bus = v;
            pr.pinctrl = bus_to_m68k(v, 0x20);
        }
        PR("  pin controller %s (%s) at bus 0x%08lx -> m68k 0x%08lx\n", (LONG)DT_GetKeyName(pc),
           (LONG)pr.pinctrl_compat, (LONG)pr.pinctrl_bus, (LONG)pr.pinctrl);
    }
    else
        PR("  no bcm2712 pin controller node\n");

    /* System timer, for timeouts */
    tm = dt_child_by_compat(soc, "brcm,bcm2835-system-timer", NULL);
    if (tm != NULL && dt_u32(tm, "reg", 0, &v))
        pr.stimer = bus_to_m68k(v, 0x10);
    PR("  system timer -> m68k 0x%08lx\n", (LONG)pr.stimer);

    /* Stepping as the tree says it: compatible, then the gio override of the D0 tree */
    if (str_contains(pr.pinctrl_compat, "d0-"))
        pr.stepping_dt = STEP_D0;
    else if (pr.gio_width1 == 4)
        pr.stepping_dt = STEP_D0;
    else if (pr.pinctrl_compat[0] != '\0')
        pr.stepping_dt = STEP_C0;

    DT_CloseKey(bt);
    return pr.uart != 0 && pr.gio != 0 && pr.pinctrl != 0 && pr.stimer != 0;
}

/* ---- Pin controller ---- */

static const struct PinReg *pin_regs(UBYTE pin)
{
    const struct PinReg *t = (pr.stepping == STEP_C0) ? c0_regs : d0_regs;

    return (pin >= 24 && pin <= 35) ? &t[pin - 24] : NULL;
}

static UBYTE pin_mux(UBYTE pin)
{
    const struct PinReg *r = pin_regs(pin);

    return r ? (UBYTE)((reg_rd(pr.pinctrl, r->mux_off) >> r->mux_shift) & 0xF) : 0xFF;
}

static UBYTE pin_pull(UBYTE pin)
{
    const struct PinReg *r = pin_regs(pin);

    return r ? (UBYTE)((reg_rd(pr.pinctrl, r->pull_off) >> r->pull_shift) & 3) : 0xFF;
}

/* Under Disable(): the pin controller is shared with every other driver */
static void pin_set(UBYTE pin, UBYTE fsel, UBYTE pull)
{
    const struct PinReg *r = pin_regs(pin);
    ULONG v;

    if (r == NULL)
        return;
    Disable();
    v = reg_rd(pr.pinctrl, r->pull_off);
    v = (v & ~(3UL << r->pull_shift)) | ((ULONG)pull << r->pull_shift);
    reg_wr(pr.pinctrl, r->pull_off, v);
    v = reg_rd(pr.pinctrl, r->mux_off);
    v = (v & ~(0xFUL << r->mux_shift)) | ((ULONG)fsel << r->mux_shift);
    reg_wr(pr.pinctrl, r->mux_off, v);
    Enable();
}

/* The SDIO lines of the Wi-Fi (GPIO 30, 31) read sd2 in exactly one layout */
static BOOL layout_matches(UBYTE step)
{
    const struct PinReg *t = (step == STEP_C0) ? c0_regs : d0_regs;
    UBYTE want = (step == STEP_C0) ? C0_SD2 : D0_SD2;
    UBYTE p;

    for (p = 30; p <= 31; p++)
    {
        const struct PinReg *r = &t[p - 24];

        if (((reg_rd(pr.pinctrl, r->mux_off) >> r->mux_shift) & 0xF) != want)
            return FALSE;
    }
    return TRUE;
}

static const char *step_name(UBYTE s)
{
    return s == STEP_C0 ? "C0" : s == STEP_D0 ? "D0" : "unknown";
}

static void choose_stepping(const char *forced)
{
    BOOL c0 = layout_matches(STEP_C0), d0 = layout_matches(STEP_D0);

    PR("Stepping\n  device tree says %s; SDIO pins read sd2 in layout C0: %s, D0: %s\n",
       (LONG)step_name(pr.stepping_dt), (LONG)(c0 ? "yes" : "no"), (LONG)(d0 ? "yes" : "no"));

    pr.stepping = pr.stepping_dt;
    if (pr.stepping == STEP_C0 && !c0 && d0)
        pr.stepping = STEP_D0;
    else if (pr.stepping == STEP_D0 && !d0 && c0)
        pr.stepping = STEP_C0;
    else if (pr.stepping == STEP_UNKNOWN)
        pr.stepping = d0 ? STEP_D0 : c0 ? STEP_C0 : STEP_D0;

    if (forced != NULL)
    {
        if (Stricmp((CONST_STRPTR)forced, (CONST_STRPTR)"C0") == 0)
            pr.stepping = STEP_C0;
        else if (Stricmp((CONST_STRPTR)forced, (CONST_STRPTR)"D0") == 0)
            pr.stepping = STEP_D0;
        PR("  forced by STEPPING=%s\n", (LONG)forced);
    }
    PR("  layout used: %s%s\n", (LONG)step_name(pr.stepping),
       (LONG)(pr.stepping != pr.stepping_dt ? " (the device tree is wrong about it)" : ""));
}

static const char *pull_name(UBYTE p)
{
    return p == PULL_NONE ? "none" : p == PULL_DOWN ? "down" : p == PULL_UP ? "up" : "?";
}

/* ---- Register dump ---- */

static void dump(const char *when)
{
    ULONG data = reg_rd(pr.gio, GIO_DATA), dir = reg_rd(pr.gio, GIO_IODIR);
    static const char *const names[6] = { "BT_RTS", "BT_CTS", "BT_TXD", "BT_RXD", "WL_ON", "BT_ON" };
    UBYTE p;

    PR("Registers %s\n", (LONG)when);
    PR("  UART  LCR %02lx MCR %02lx LSR %02lx MSR %02lx IER %02lx SCR %02lx\n", u_rd(U_LCR), u_rd(U_MCR),
       u_rd(U_LSR), u_rd(U_MSR), u_rd(U_IER), u_rd(U_SCR));
    PR("  GIO bank 0  DATA %08lx IODIR %08lx ODEN %08lx\n", data, dir, reg_rd(pr.gio, GIO_ODEN));
    for (p = 24; p <= 29; p++)
        PR("  GPIO %2ld %-6s fsel %lu pull %-4s %s %s\n", (LONG)p, (LONG)names[p - 24], (LONG)pin_mux(p),
           (LONG)pull_name(pin_pull(p)), (LONG)((dir >> p) & 1 ? "input " : "output"),
           (LONG)((data >> p) & 1 ? "high" : "low"));
}

/* ---- Steps ---- */

static void do_mux(void)
{
    const UBYTE *fs = (pr.stepping == STEP_C0) ? c0_uart0 : d0_uart0;

    PR("MUX: GPIO 24..27 to uart0 (%s fsel %lu/%lu/%lu/%lu)\n", (LONG)step_name(pr.stepping), (LONG)fs[0],
       (LONG)fs[1], (LONG)fs[2], (LONG)fs[3]);
    /* Pulls of the Pi 5 tree: RTS none, CTS up, TXD none, RXD up */
    pin_set(PIN_CTS, fs[1], PULL_UP);
    pin_set(PIN_RXD, fs[3], PULL_UP);
    pin_set(PIN_RTS, fs[0], PULL_NONE);
    pin_set(PIN_TXD, fs[2], PULL_NONE);
}

static BOOL uart_open(ULONG baud, BOOL flow)
{
    ULONG div;

    if (pr.uart_clock == 0)
        return FALSE;
    div = (pr.uart_clock + baud * 8) / (baud * 16);
    if (pr.force_div != 0 && baud == 115200)
        div = pr.force_div;
    if (div == 0 || div > 0xFFFF)
        return FALSE;

    u_wr(U_IER, 0);
    u_wr(U_LCR, LCR_DLAB);
    u_wr(U_DLL, div & 0xFF);
    u_wr(U_DLM, div >> 8);
    u_wr(U_LCR, LCR_8N1);
    u_wr(U_FCR, FCR_ENABLE | FCR_CLR_RX | FCR_CLR_TX | FCR_TRIG_16);
    u_wr(U_MCR, MCR_DTR | MCR_RTS | (flow ? MCR_AFE : 0));
    while (u_rd(U_LSR) & LSR_DR)
        (void)u_rd(U_RBR);
    if (pr.use_irq)
        u_wr(U_IER, IER_RDI | IER_RLSI);    /* the interrupt test goes on at the new rate */
    PR("  UART %lu baud: divisor %lu, real %lu baud, flow control %s\n", baud, div,
       pr.uart_clock / (16 * div), (LONG)(flow ? "auto (MCR.AFE)" : "off"));
    return TRUE;
}

/* Wait until the transmitter is empty; FALSE after us microseconds */
static BOOL tx_drain(ULONG us)
{
    ULONG t0 = now_us();

    while (!(u_rd(U_LSR) & LSR_TEMT))
        if ((ULONG)(now_us() - t0) > us)
            return FALSE;
    return TRUE;
}

static BOOL send_bytes(const UBYTE *b, UWORD n)
{
    UWORD i;

    for (i = 0; i < n; i++)
    {
        ULONG t0 = now_us();

        while (!(u_rd(U_LSR) & LSR_THRE))
            if ((ULONG)(now_us() - t0) > 100000UL)
            {
                PR("  TX stalled at byte %lu (CTS %s)\n", (LONG)i,
                   (LONG)((u_rd(U_MSR) & MSR_CTS) ? "asserted" : "not asserted"));
                return FALSE;
            }
        u_wr(U_THR, b[i]);
        if (pr.trace)
            PR(" >%02lx", (LONG)b[i]);
    }
    return TRUE;
}

/* One byte, polled or from the interrupt ring; -1 on timeout */
static LONG get_byte(ULONG us)
{
    ULONG t0 = now_us();

    for (;;)
    {
        if (pr.use_irq)
        {
            if (pr.ring_tail != pr.ring_head)
            {
                UBYTE c = pr.ring[pr.ring_tail];

                pr.ring_tail = (UWORD)((pr.ring_tail + 1) & (sizeof(pr.ring) - 1));
                if (pr.trace)
                    PR(" <%02lx", (LONG)c);
                return c;
            }
        }
        else
        {
            ULONG lsr = u_rd(U_LSR);

            if (lsr & (LSR_OE | LSR_PE | LSR_FE | LSR_BI))
                PR("  LSR error bits %02lx\n", lsr);
            if (lsr & LSR_DR)
            {
                LONG c = (LONG)u_rd(U_RBR);

                if (pr.trace)
                    PR(" <%02lx", c);
                return c;
            }
        }
        if ((ULONG)(now_us() - t0) > us)
            return -1;
    }
}

/* ---- Loopback ---- */

static BOOL do_loop(void)
{
    static const UBYTE pat[8] = { 0xA5, 0x5A, 0x00, 0xFF, 0x01, 0x80, 0x7E, 0x04 };
    UBYTE i;
    BOOL ok = TRUE;
    ULONG mcr;

    PR("LOOP: 16550 internal loopback\n");
    if (!uart_open(115200, FALSE))
        return FALSE;
    mcr = u_rd(U_MCR);
    u_wr(U_MCR, mcr | MCR_LOOP);
    for (i = 0; i < sizeof(pat) && ok; i++)
    {
        LONG c;

        if (!send_bytes(&pat[i], 1))
            ok = FALSE;
        c = ok ? get_byte(20000) : -1;
        if (c != pat[i])
        {
            PR("  byte %lu: sent %02lx, got %ld\n", (LONG)i, (LONG)pat[i], c);
            ok = FALSE;
        }
    }
    u_wr(U_MCR, mcr);
    PR("  loopback %s\n", (LONG)(ok ? "PASSED" : "FAILED"));
    return ok;
}

/* ---- Power ---- */

static BOOL bt_on_is_high(void)
{
    ULONG bit = 1UL << pr.bt_pin;

    return !(reg_rd(pr.gio, GIO_IODIR) & bit) && (reg_rd(pr.gio, GIO_DATA) & bit);
}

static void bt_on_set(BOOL high)
{
    ULONG bit = 1UL << pr.bt_pin;

    /* Level first, then direction (gpio-mmio val_first_direct) */
    Disable();
    reg_wr(pr.gio, GIO_DATA, high ? (reg_rd(pr.gio, GIO_DATA) | bit) : (reg_rd(pr.gio, GIO_DATA) & ~bit));
    reg_wr(pr.gio, GIO_IODIR, reg_rd(pr.gio, GIO_IODIR) & ~bit);
    Enable();
}

static BOOL do_power(void)
{
    UWORD i;

    PR("POWER: BT_ON (GPIO %lu)\n", (LONG)pr.bt_pin);
    if (pr.bt_pin > 31)
        return FALSE;

    if (!uart_open(115200, pr.flow))
        return FALSE;

    if (bt_on_is_high())
        PR("  already high: left as it is (OFF first for a clean start)\n");
    else
    {
        /*
         * RTS DEASSERTED while BT_ON rises, asserted afterwards: hci_bcm.c
         * bcm_open() with drive_rts_on_open calls hci_uart_set_flow_control(hu,
         * true) around the power-on, which hci_ldisc.c turns into "CRTSCTS off,
         * clear RTS". A chip that wakes with RTS asserted enters the Broadcom
         * autobaud boot mode: it then answers only HCI_Reset and the download
         * commands (0xFC2E...), measured on a CM5 Lite.
         */
        u_wr(U_MCR, MCR_DTR);
        bt_on_set(TRUE);
        delay_ms(200);
        u_wr(U_MCR, MCR_DTR | MCR_RTS | (pr.flow ? MCR_AFE : 0));
        PR("  raised with RTS deasserted, 200 ms waited, RTS asserted\n");
    }

    for (i = 0; i < 100 && !(u_rd(U_MSR) & MSR_CTS); i++)
        delay_ms(20);
    PR("  CTS from the chip: %s\n", (LONG)((u_rd(U_MSR) & MSR_CTS) ? "asserted" : "NOT asserted"));
    return (u_rd(U_MSR) & MSR_CTS) != 0;
}

/* ---- HCI ---- */

/* Sends one command and waits for its Command Complete; params copied to ret
   (status first). Returns the number of return bytes, -1 on failure. */
static LONG hci_cmd(UWORD opcode, const UBYTE *par, UBYTE plen, UBYTE *ret, UBYTE rmax, ULONG timeout_us)
{
    UBYTE pkt[4 + 16];
    UBYTE i;

    pkt[0] = 0x01;
    pkt[1] = (UBYTE)opcode;
    pkt[2] = (UBYTE)(opcode >> 8);
    pkt[3] = plen;
    for (i = 0; i < plen && i < 16; i++)
        pkt[4 + i] = par[i];
    if (!send_bytes(pkt, (UWORD)(4 + plen)))
        return -1;

    for (;;)
    {
        LONG t = get_byte(timeout_us), code, len, j;
        UBYTE ev[260];

        if (t < 0)
        {
            PR("  no answer to 0x%04lx (LSR %02lx MSR %02lx)\n", (LONG)opcode, u_rd(U_LSR), u_rd(U_MSR));
            return -1;
        }
        if (t != 0x04)
        {
            PR("  unexpected H4 packet type %02lx\n", t);
            continue;
        }
        code = get_byte(timeout_us);
        len = get_byte(timeout_us);
        if (code < 0 || len < 0)
            return -1;
        for (j = 0; j < len; j++)
        {
            LONG c = get_byte(timeout_us);

            if (c < 0)
                return -1;
            ev[j] = (UBYTE)c;
        }
        if (pr.trace)
            PR("\n");
        if (code == 0x0E && len >= 3 && (ev[1] | (ev[2] << 8)) == opcode)
        {
            LONG n = len - 3;

            if (n > rmax)
                n = rmax;
            memcpy(ret, ev + 3, (size_t)n);
            return n;
        }
        if (code == 0x0F && len >= 4 && (ev[2] | (ev[3] << 8)) == opcode)
        {
            PR("  command status %02lx for 0x%04lx\n", (LONG)ev[0], (LONG)opcode);
            return -1;
        }
        PR("  event %02lx (%ld bytes) skipped\n", code, len);
    }
}

static BOOL hci_version(const char *tag)
{
    UBYTE r[16];
    LONG n = hci_cmd(0x1001, NULL, 0, r, sizeof(r), 500000UL);

    if (n < 9 || r[0] != 0)
    {
        PR("  Read_Local_Version %s failed\n", (LONG)tag);
        return FALSE;
    }
    PR("  Read_Local_Version %s: HCI %lu rev 0x%04lx, LMP %lu subversion 0x%04lx, manufacturer 0x%04lx\n",
       (LONG)tag, (LONG)r[1], (LONG)(r[2] | (r[3] << 8)), (LONG)r[4], (LONG)(r[7] | (r[8] << 8)),
       (LONG)(r[5] | (r[6] << 8)));
    return TRUE;
}

static BOOL do_hci(void)
{
    UBYTE r[16];
    LONG n;
    BOOL ok;

    PR("HCI at 115200 baud%s\n", (LONG)(pr.use_irq ? ", received by interrupt" : ", polled"));
    n = hci_cmd(0x0C03, NULL, 0, r, sizeof(r), 2000000UL);
    if (n < 1 || r[0] != 0)
    {
        PR("  HCI_Reset FAILED\n");
        return FALSE;
    }
    PR("  HCI_Reset: status 00\n");
    /* btbcm.c btbcm_reset(): "100 msec delay for module to complete reset
       process"; a command sent earlier is lost and desynchronises the chip's
       H4 parser */
    delay_ms(100);
    ok = hci_version("");
    if (!ok)
    {
        /* Diagnostic: does the chip still answer a reset? (TX or RX lost) */
        n = hci_cmd(0x0C03, NULL, 0, r, sizeof(r), 2000000UL);
        PR("  second HCI_Reset: %s\n", (LONG)(n >= 1 && r[0] == 0 ? "answered" : "NO answer"));
        if (n >= 1)
        {
            delay_ms(100);
            ok = hci_version("after the second reset");
        }
    }

    n = hci_cmd(0x1009, NULL, 0, r, sizeof(r), 500000UL);
    if (n >= 7 && r[0] == 0)
        PR("  Read_BD_ADDR: %02lx:%02lx:%02lx:%02lx:%02lx:%02lx\n", (LONG)r[6], (LONG)r[5], (LONG)r[4],
           (LONG)r[3], (LONG)r[2], (LONG)r[1]);
    else
        ok = FALSE;
    return ok;
}

static BOOL do_baud(ULONG baud)
{
    UBYTE par[6], r[4];
    ULONG div, real;
    BOOL ok;

    div = (pr.uart_clock + baud * 8) / (baud * 16);
    real = div ? pr.uart_clock / (16 * div) : 0;
    PR("BAUD %lu: divisor %lu gives %lu baud\n", baud, div, real);
    if (div == 0 || (real > baud ? real - baud : baud - real) > baud / 50)
    {
        PR("  not reachable from %lu Hz within 2%%\n", pr.uart_clock);
        return FALSE;
    }

    par[0] = 0;
    par[1] = 0;
    par[2] = (UBYTE)baud;
    par[3] = (UBYTE)(baud >> 8);
    par[4] = (UBYTE)(baud >> 16);
    par[5] = (UBYTE)(baud >> 24);
    if (hci_cmd(0xFC18, par, 6, r, sizeof(r), 500000UL) < 1 || r[0] != 0)
    {
        PR("  0xFC18 refused\n");
        return FALSE;
    }
    tx_drain(10000);
    uart_open(baud, pr.flow);
    delay_ms(20);
    ok = hci_version("at the new rate");

    /* back to 115200 for whoever comes next */
    par[2] = (UBYTE)115200UL;
    par[3] = (UBYTE)(115200UL >> 8);
    par[4] = (UBYTE)(115200UL >> 16);
    par[5] = 0;
    if (hci_cmd(0xFC18, par, 6, r, sizeof(r), 500000UL) >= 1 && r[0] == 0)
    {
        tx_drain(10000);
        uart_open(115200, pr.flow);
        delay_ms(20);
        hci_version("back at 115200");
    }
    else
        PR("  could not return to 115200: the chip stays at %lu\n", baud);
    return ok;
}

/* Hex string to bytes; 0 on a bad digit */
static UWORD hex_bytes(const char *h, UBYTE *out, UWORD max)
{
    UWORD n = 0;

    while (h[0] != '\0' && h[1] != '\0' && n < max)
    {
        UBYTE b = 0, k;

        for (k = 0; k < 2; k++)
        {
            char c = h[k];

            b <<= 4;
            if (c >= '0' && c <= '9')
                b |= (UBYTE)(c - '0');
            else if (c >= 'a' && c <= 'f')
                b |= (UBYTE)(c - 'a' + 10);
            else if (c >= 'A' && c <= 'F')
                b |= (UBYTE)(c - 'A' + 10);
            else
                return 0;
        }
        out[n++] = b;
        h += 2;
    }
    return h[0] == '\0' ? n : 0;
}

static BOOL do_raw(const char *hex)
{
    UBYTE b[64];
    UWORD n = hex_bytes(hex, b, sizeof(b)), got = 0;
    UWORD i;

    if (n == 0)
    {
        PR("CMD %s: not hex\n", (LONG)hex);
        return FALSE;
    }
    PR("CMD");
    for (i = 0; i < n; i++)
        PR(" %02lx", (LONG)b[i]);
    PR("\n  answer:");
    if (!send_bytes(b, n))
        return FALSE;
    for (;;)
    {
        LONG c = get_byte(got == 0 ? 3000000UL : 300000UL);

        if (c < 0)
            break;
        if (!pr.trace)
            PR(" %02lx", c);
        got++;
    }
    PR("\n  %lu bytes (LSR %02lx MSR %02lx)\n", (LONG)got, u_rd(U_LSR), u_rd(U_MSR));
    return got != 0;
}

/* ---- Interrupt ---- */

/* Exec server convention of gic400.library: a1 = is_Data, return ignored */
static void irq_server(REGARG(struct Probe *p, "a1"))
{
    ULONG iir = rd32le((volatile void *)(p->uart + U_IIR)) & 0xFF;
    ULONG lsr;

    p->irq_count++;
    if (iir & IIR_NO_INT)
    {
        p->irq_spurious++;
        return;
    }

    lsr = rd32le((volatile void *)(p->uart + U_LSR)) & 0xFF;
    if ((iir & IIR_ID_MASK) == IIR_RX_TIMEOUT && !(lsr & LSR_DR))
    {
        /* 8250_bcm7271.c: timeout without data on some cores, a dummy read clears it */
        (void)rd32le((volatile void *)(p->uart + U_RBR));
        return;
    }

    while (lsr & LSR_DR)
    {
        UWORD next = (UWORD)((p->ring_head + 1) & (sizeof(p->ring) - 1));
        UBYTE c = (UBYTE)rd32le((volatile void *)(p->uart + U_RBR));

        if (next != p->ring_tail)
        {
            p->ring[p->ring_head] = c;
            p->ring_head = next;
        }
        lsr = rd32le((volatile void *)(p->uart + U_LSR)) & 0xFF;
    }
}

static BOOL irq_attach(void)
{
    LONG err;

    GIC400_Base = OpenLibrary((CONST_STRPTR)"gic400.library", 1);
    if (GIC400_Base == NULL)
    {
        PR("  no gic400.library\n");
        return FALSE;
    }
    PR("  gic400.library %lu.%lu\n", (LONG)GIC400_Base->lib_Version, (LONG)GIC400_Base->lib_Revision);

    pr.isr.is_Node.ln_Type = NT_INTERRUPT;
    pr.isr.is_Node.ln_Pri = 0;
    pr.isr.is_Node.ln_Name = (char *)"BTProbeCM5";
    pr.isr.is_Data = &pr;
    pr.isr.is_Code = (void (*)())irq_server;
    pr.ring_head = pr.ring_tail = 0;
    pr.irq_count = pr.irq_spurious = 0;

    err = (LONG)AddIntServerEx(pr.irq, 0, FALSE, &pr.isr);
    if (err != 0)
    {
        PR("  AddIntServerEx(%lu) failed: %ld\n", (LONG)pr.irq, err);
        CloseLibrary(GIC400_Base);
        GIC400_Base = NULL;
        return FALSE;
    }
    pr.use_irq = 1;
    u_wr(U_IER, IER_RDI | IER_RLSI);
    return TRUE;
}

static void irq_detach(void)
{
    if (GIC400_Base == NULL)
        return;
    u_wr(U_IER, 0);
    RemIntServerEx(pr.irq, &pr.isr);
    CloseLibrary(GIC400_Base);
    GIC400_Base = NULL;
    pr.use_irq = 0;
    PR("  interrupts served %lu (spurious %lu)\n", pr.irq_count, pr.irq_spurious);
}

/* ---- Main ---- */

LONG app_main(struct WBStartup *wb)
{
    LONG args[A_COUNT];
    struct RDArgs *rda;
    LONG rc = RETURN_OK;
    BOOL want_hci, want_power, want_mux;

    if (wb)
        return RETURN_FAIL;

    memset(args, 0, sizeof(args));
    rda = ReadArgs((CONST_STRPTR)TEMPLATE, args, NULL);
    if (rda == NULL)
    {
        PR("Usage: BTProbeCM5 [MUX] [LOOP] [POWER] [HCI] [IRQ] [BAUD=<rate>] [OFF] [STEPPING=C0|D0]\n");
        return 20;
    }

    want_hci = args[A_HCI] || args[A_IRQ] || args[A_BAUD];
    want_power = args[A_POWER] || want_hci || args[A_CMD];
    want_mux = args[A_MUX] || want_power;

    memset(&pr, 0, sizeof(pr));
    pr.trace = args[A_TRACE] != 0;
    pr.flow = args[A_NOFLOW] == 0;
    if (args[A_DIV])
        pr.force_div = (UWORD)*(LONG *)args[A_DIV];
    DeviceTreeBase = OpenResource((CONST_STRPTR)"devicetree.resource");
    if (DeviceTreeBase == NULL)
    {
        PR("no devicetree.resource\n");
        FreeArgs(rda);
        return RETURN_ERROR;
    }

    if (!dt_probe())
    {
        PR("The Bluetooth hardware of a BCM2712 was not found.\n");
        FreeArgs(rda);
        return RETURN_ERROR;
    }

    /* Identity: the scratch register of a 16550 keeps what is written */
    {
        ULONG old = u_rd(U_SCR), a, b;

        u_wr(U_SCR, 0xA5);
        a = u_rd(U_SCR);
        u_wr(U_SCR, 0x5A);
        b = u_rd(U_SCR);
        u_wr(U_SCR, old);
        PR("UART identity: scratch register %s\n", (LONG)(a == 0xA5 && b == 0x5A ? "works (16550)" : "FAILED"));
        if (a != 0xA5 || b != 0x5A)
        {
            FreeArgs(rda);
            return RETURN_ERROR;
        }
    }

    choose_stepping((const char *)args[A_STEPPING]);
    dump("at start");

    if (args[A_LOOP] && !do_loop())
        rc = RETURN_WARN;

    if (want_mux && !broken())
        do_mux();

    if (want_power && !broken() && !do_power())
        rc = RETURN_WARN;

    if (args[A_CMD] && !broken() && rc == RETURN_OK)
    {
        char **c;

        for (c = (char **)args[A_CMD]; *c != NULL && !broken(); c++)
            if (!do_raw(*c))
                rc = RETURN_WARN;
    }

    if (want_hci && !broken() && rc == RETURN_OK)
    {
        if (args[A_IRQ])
        {
            PR("IRQ: GIC id %lu\n", (LONG)pr.irq);
            if (!irq_attach())
                rc = RETURN_WARN;
        }
        if (!do_hci())
            rc = RETURN_WARN;
        if (args[A_BAUD] && rc == RETURN_OK && !broken() && !do_baud((ULONG)*(LONG *)args[A_BAUD]))
            rc = RETURN_WARN;
        if (args[A_IRQ])
        {
            if (pr.irq_count == 0)
            {
                PR("  NO interrupt arrived\n");
                rc = RETURN_WARN;
            }
            irq_detach();
        }
    }

    u_wr(U_IER, 0);

    if (args[A_OFF])
    {
        PR("OFF: BT_ON low\n");
        bt_on_set(FALSE);
    }

    dump("at end");
    if (broken())
        PR("*** Break\n");
    PR("Result: %s\n", (LONG)(rc == RETURN_OK ? "every step passed" : "a step FAILED"));

    FreeArgs(rda);
    return rc;
}
