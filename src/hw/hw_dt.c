/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * Device-tree probe (design P1-hardware.md section 5.2). Reads what
 * devicetree.resource knows into a struct HWPlatform; whatever is missing is
 * left at "not found" for hw_main.c to fill from the model table. All cells
 * are big endian in the tree, which is the native order here.
 *
 * Emu68 rewrites the CPU side of /soc "ranges" to its own mapping of the
 * peripherals, so addresses obtained through hw_dt_bus_to_cpu() are the ones
 * the 68k side can use.
 *
 * The BCM2712 is different: its soc node keeps the 40-bit ARM addresses, and
 * Emu68 publishes where it maps them in /emu68/bcm2712-mmio (one property per
 * window: CPU address high, low, 68k address, size). dt_probe_bcm2712() finds
 * the Bluetooth hardware from /aliases/bluetooth and goes through those
 * windows; nothing there is at a fixed path.
 */

#define __NOLIBBASE__
#include <proto/exec.h>
#include <proto/devicetree.h>

#include "hw_private.h"
#include "common/libc_min.h"

static APTR DeviceTreeBase;

#define DT_SOC_PATH         "/soc"
#define DT_GPIO_PATH        "/soc/gpio@7e200000"
#define DT_FW_PATH          "/soc/firmware"
#define DT_UART_PATH        "/soc/serial@7e201000"
#define DT_DMA_PATH         "/soc/dma@7e007000"
#define DT_ARMCTRL_PATH     "/soc/interrupt-controller@7e00b200"
#define DT_OSC_PATH         "/clocks/clk-osc"
#define DT_PATH_MAX         96

/* ---- Property helpers (bounds-checked) ---- */

static const void *dt_prop(APTR key, const char *name, ULONG *len)
{
    APTR prop;

    if (key == NULL)
        return NULL;

    prop = DT_FindProperty(key, (CONST_STRPTR)name);
    if (prop == NULL)
        return NULL;

    if (len != NULL)
        *len = DT_GetPropLen(prop);

    return DT_GetPropValue(prop);
}

static BOOL dt_has_prop(APTR key, const char *name)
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

/* Cell count property with the device-tree default */
static ULONG dt_cells(APTR key, const char *name, ULONG dflt)
{
    ULONG v;

    return dt_u32(key, name, 0, &v) ? v : dflt;
}

/* Value of a string property, NULL if absent or not terminated */
static const char *dt_str(APTR key, const char *name)
{
    ULONG len = 0;
    const char *v = (const char *)dt_prop(key, name, &len);

    if (v == NULL || len == 0 || v[len - 1] != '\0')
        return NULL;

    return v;
}

/* n-th string of a string list into buf; FALSE if the list is shorter */
static BOOL dt_list_string(APTR key, const char *prop, ULONG idx, char *buf, ULONG max)
{
    ULONG len = 0;
    ULONG off = 0;
    const char *v = (const char *)dt_prop(key, prop, &len);

    if (v == NULL)
        return FALSE;

    while (off < len)
    {
        ULONG n = (ULONG)strnlen(v + off, len - off);

        if (n >= len - off)
            return FALSE;               /* not terminated */

        if (idx == 0)
        {
            if (n >= max)
                n = max - 1;
            memcpy(buf, v + off, n);
            buf[n] = '\0';
            return TRUE;
        }

        idx--;
        off += n + 1;
    }

    return FALSE;
}

static BOOL dt_has_string(APTR key, const char *prop, const char *s)
{
    char buf[48];
    ULONG i;

    for (i = 0; dt_list_string(key, prop, i, buf, sizeof(buf)); i++)
        if (strcmp(buf, s) == 0)
            return TRUE;

    return FALSE;
}

/* TRUE if hay contains needle (no strstr in libc_min) */
static BOOL dt_contains(const char *hay, const char *needle)
{
    ULONG n = (ULONG)strlen(needle);

    for (; *hay != '\0'; hay++)
        if (strncmp(hay, needle, n) == 0)
            return TRUE;

    return FALSE;
}

static ULONG dt_phandle(APTR key)
{
    ULONG ph;

    if (dt_u32(key, "phandle", 0, &ph))
        return ph;
    if (dt_u32(key, "linux,phandle", 0, &ph))
        return ph;
    return 0;
}

static APTR dt_find_by_phandle(APTR parent, ULONG ph)
{
    APTR c;

    if (parent == NULL || ph == 0)
        return NULL;

    for (c = DT_GetChild(parent, NULL); c != NULL; c = DT_GetChild(parent, c))
        if (dt_phandle(c) == ph)
            return c;

    return NULL;
}

/* ---- BCM2712 (Pi 5, CM5, Pi 500) ---- */

#define DT_BCM2712_MMIO     "/emu68/bcm2712-mmio"
#define DT_MAX_WINDOWS      8

struct DTWindow
{
    ULONG cpu_hi, cpu_lo, m68k, size;
};

static void dt_read_bt(struct HWPlatform *p, APTR bt);

static struct DTWindow dt_win[DT_MAX_WINDOWS];
static UBYTE dt_n_win;
static ULONG dt_soc_hi, dt_soc_lo;       /* CPU address of bus address 0 under the soc node */

BOOL hw_dt_is_bcm2712(void)
{
    APTR key;

    DeviceTreeBase = hw.dt_base;
    if (DeviceTreeBase == NULL)
        return FALSE;

    key = DT_OpenKey((CONST_STRPTR)DT_BCM2712_MMIO);
    if (key == NULL)
        return FALSE;
    DT_CloseKey(key);
    return TRUE;
}

/* /system/linux,revision: the board revision code that the firmware puts in
   the tree, the same value as the mailbox tag 0x00010002 */
BOOL hw_dt_get_revision(ULONG *rev)
{
    APTR key;
    BOOL ok;

    DeviceTreeBase = hw.dt_base;
    if (DeviceTreeBase == NULL)
        return FALSE;

    key = DT_OpenKey((CONST_STRPTR)"/system");
    if (key == NULL)
        return FALSE;
    ok = dt_u32(key, "linux,revision", 0, rev) && *rev != 0;
    DT_CloseKey(key);
    return ok;
}

static void dt_read_windows(void)
{
    APTR key = DT_OpenKey((CONST_STRPTR)DT_BCM2712_MMIO);
    APTR prop;

    dt_n_win = 0;
    if (key == NULL)
        return;

    for (prop = DT_GetProperty(key, NULL); prop != NULL; prop = DT_GetProperty(key, prop))
    {
        const ULONG *v = (const ULONG *)DT_GetPropValue(prop);

        if (v != NULL && DT_GetPropLen(prop) == 16 && dt_n_win < DT_MAX_WINDOWS)
        {
            struct DTWindow *w = &dt_win[dt_n_win++];

            w->cpu_hi = v[0];
            w->cpu_lo = v[1];
            w->m68k = v[2];
            w->size = v[3];
        }
    }
    DT_CloseKey(key);
}

/* 68k address of len bytes at a soc bus address, 0 if no window holds them */
static ULONG dt_bus_to_m68k(ULONG bus, ULONG len)
{
    ULONG lo = dt_soc_lo + bus;
    ULONG hi = dt_soc_hi + (lo < bus ? 1UL : 0UL);
    UBYTE i;

    for (i = 0; i < dt_n_win; i++)
    {
        const struct DTWindow *w = &dt_win[i];

        if (hi == w->cpu_hi && lo >= w->cpu_lo && lo - w->cpu_lo + len <= w->size)
            return w->m68k + (lo - w->cpu_lo);
    }
    return 0;
}

/* First compatible string of a node contains needle */
static BOOL dt_compat_contains(APTR key, const char *needle)
{
    char buf[48];
    ULONG i;

    for (i = 0; dt_list_string(key, "compatible", i, buf, sizeof(buf)); i++)
        if (dt_contains(buf, needle))
            return TRUE;
    return FALSE;
}

/* 68k address of the first reg of a node, 0 if not mapped */
static ULONG dt_node_m68k(APTR key, ULONG len, ULONG *bus)
{
    ULONG v;

    if (!dt_u32(key, "reg", 0, &v))
        return 0;
    if (bus != NULL)
        *bus = v;
    return dt_bus_to_m68k(v, len);
}

static BTErr dt_probe_bcm2712(struct HWPlatform *p)
{
    char path[DT_PATH_MAX];
    APTR aliases, bt, uart, soc, c;
    const char *alias;
    const ULONG *cells;
    ULONG len = 0, v;

    dt_read_windows();
    if (dt_n_win == 0)
        return BTERR_NOTFOUND;

    aliases = DT_OpenKey((CONST_STRPTR)"/aliases");
    alias = dt_str(aliases, "bluetooth");
    if (alias == NULL || alias[0] != '/' || strlen(alias) >= sizeof(path))
    {
        if (aliases != NULL)
            DT_CloseKey(aliases);
        return BTERR_NOTFOUND;
    }
    strcpy(path, alias);
    DT_CloseKey(aliases);

    bt = DT_OpenKey((CONST_STRPTR)path);
    uart = (bt != NULL) ? DT_GetParent(bt) : NULL;
    soc = (uart != NULL) ? DT_GetParent(uart) : NULL;
    if (soc == NULL)
    {
        if (bt != NULL)
            DT_CloseKey(bt);
        return BTERR_NOTFOUND;
    }

    /* soc ranges <child(1) parent(2) size(1)>: where bus address 0 is */
    cells = (const ULONG *)dt_prop(soc, "ranges", &len);
    if (cells != NULL && len >= 16)
    {
        dt_soc_hi = cells[1];
        dt_soc_lo = cells[2] - cells[0];
    }

    p->soc = HW_SOC_BCM2712;

    /* The UART: a 16550 with a fixed clock */
    if (dt_compat_contains(uart, "bcm7271-uart") || dt_compat_contains(uart, "ns16550"))
    {
        p->uart_cpu = dt_node_m68k(uart, 0x20, &p->uart_bus);
        if (p->uart_cpu != 0)
            p->src_uart = HW_SRC_DT;
        if (dt_u32(uart, "clock-frequency", 0, &v))
            p->uart_clock_dt = v;
        p->fifo_depth = NS_FIFO_SIZE;

        cells = (const ULONG *)dt_prop(uart, "interrupts", &len);
        if (cells != NULL && len >= 3 * 4UL && cells[0] == 0)
        {
            p->irq_kind = HW_IRQ_GIC;
            p->irq_number = (UWORD)(cells[1] + HW_GIC_SPI_BASE);
            p->src_irq = HW_SRC_DT;
        }

        if (dt_has_prop(uart, "uart-has-rtscts") || dt_has_prop(bt, "uart-has-rtscts"))
        {
            p->flow_wired = 1;
            p->src_flow = HW_SRC_DT;
        }
    }

    /* BT_ON: shutdown-gpios <&gio pin flags> on the brcmstb GPIO block */
    cells = (const ULONG *)dt_prop(bt, "shutdown-gpios", &len);
    c = (cells != NULL && len >= 3 * 4UL) ? dt_find_by_phandle(soc, cells[0]) : NULL;
    if (c != NULL && dt_compat_contains(c, "brcmstb-gpio") && cells[1] <= GIO_MAX_PIN)
    {
        p->gio_cpu = dt_node_m68k(c, 2 * GIO_BANK_STRIDE, NULL);
        if (p->gio_cpu != 0)
        {
            p->power.kind = HW_PWR_GIO;
            p->power.pin = (UBYTE)cells[1];
            p->power.active_high = (cells[2] & 1UL) ? 0 : 1;
            p->src_power = HW_SRC_DT;
        }
        /* The D0 tree overrides the bank widths to <32 4> */
        if (dt_u32(c, "brcm,gpio-bank-widths", 1, &v) && v == 4)
            p->pctl_d0_dt = 1;
    }

    /* The pin controller of GPIO 0..53, not the always-on one */
    for (c = DT_GetChild(soc, NULL); c != NULL; c = DT_GetChild(soc, c))
    {
        if (dt_compat_contains(c, "bcm2712") && dt_compat_contains(c, "-pinctrl") && !dt_compat_contains(c, "aon"))
        {
            p->pinctrl_cpu = dt_node_m68k(c, 0x20, NULL);
            if (dt_compat_contains(c, "d0-"))
                p->pctl_d0_dt = 1;
            break;
        }
    }

    /* System timer, for hw_time.c */
    for (c = DT_GetChild(soc, NULL); c != NULL; c = DT_GetChild(soc, c))
    {
        if (dt_has_string(c, "compatible", "brcm,bcm2835-system-timer"))
        {
            p->stimer_cpu = dt_node_m68k(c, 0x10, NULL);
            break;
        }
    }

    dt_read_bt(p, bt);
    DT_CloseKey(bt);
    return BT_OK;
}

/* ---- Address translation ---- */

ULONG hw_dt_bus_to_cpu(const struct HWPlatform *p, ULONG bus)
{
    UBYTE i;

    for (i = 0; i < p->n_ranges; i++)
        if (bus >= p->ranges[i].child && (bus - p->ranges[i].child) < p->ranges[i].size)
            return bus - p->ranges[i].child + p->ranges[i].parent;

    return 0;
}

ULONG hw_dt_bus_for_dma(const struct HWPlatform *p, ULONG cpu, ULONG len)
{
    ULONG last;
    UBYTE i;

    if (len == 0)
        return 0;

    last = cpu + len - 1;
    if (last < cpu)
        return 0;

    /* The block must be Pi DRAM */
    if (p->n_mem != 0)
    {
        BOOL inside = FALSE;

        for (i = 0; i < p->n_mem; i++)
        {
            ULONG b = p->mem[i].base;

            if (p->mem[i].size != 0 && cpu >= b && last <= b + (p->mem[i].size - 1))
            {
                inside = TRUE;
                break;
            }
        }

        if (!inside)
            return 0;
    }

    if (p->n_dma_ranges != 0)
    {
        for (i = 0; i < p->n_dma_ranges; i++)
        {
            const struct HWRange *r = &p->dma_ranges[i];

            if (r->size != 0 && cpu >= r->parent && last <= r->parent + (r->size - 1))
                return cpu - r->parent + r->child;
        }

        return 0;
    }

    /* No dma-ranges in the tree: the uncached alias of the first GiB */
    {
        ULONG window = (p->soc == HW_SOC_BCM2711) ? HW_DMA_WINDOW_2711 : HW_DMA_WINDOW_2837;

        if (last < window)
            return HW_DMA_BUS_ALIAS | cpu;
    }

    return 0;
}

/* ---- Tables of cells ---- */

/* ranges and dma-ranges: <child parent size> with the given cell counts; the
   last cell of each part is kept (the parent cell Emu68 rewrites is the last) */
static void dt_read_range_table(APTR key, const char *name, ULONG ac, ULONG pc, ULONG sc,
                                struct HWRange *out, UBYTE *count, UBYTE max)
{
    ULONG len = 0;
    const ULONG *v = (const ULONG *)dt_prop(key, name, &len);
    ULONG per = ac + pc + sc;
    ULONG n, i;

    *count = 0;
    if (v == NULL || ac == 0 || pc == 0 || sc == 0 || per == 0)
        return;

    n = len / (per * 4UL);
    if (n > max)
        n = max;

    for (i = 0; i < n; i++)
    {
        const ULONG *e = v + i * per;

        out[i].child = e[ac - 1];
        out[i].parent = e[ac + pc - 1];
        out[i].size = e[per - 1];
    }

    *count = (UBYTE)n;
}

static void dt_read_memory(struct HWPlatform *p, APTR root)
{
    ULONG ac = dt_cells(root, "#address-cells", 2);
    ULONG sc = dt_cells(root, "#size-cells", 1);
    static const char *const paths[] = { "/memory", "/memory@0" };
    ULONG k;

    p->n_mem = 0;
    if (ac == 0 || ac > 2 || sc == 0 || sc > 2)
        return;

    for (k = 0; k < 2 && p->n_mem == 0; k++)
    {
        APTR node = DT_OpenKey((CONST_STRPTR)paths[k]);
        ULONG len = 0;
        const ULONG *v;
        ULONG per = ac + sc;
        ULONG n, i;

        v = (const ULONG *)dt_prop(node, "reg", &len);
        if (v == NULL)
        {
            if (node != NULL)
                DT_CloseKey(node);
            continue;
        }

        n = len / (per * 4UL);
        for (i = 0; i < n && p->n_mem < HW_MAX_MEM; i++)
        {
            const ULONG *e = v + i * per;
            ULONG base, size;

            if (ac == 2 && e[0] != 0)
                continue;                       /* above 4 GiB */
            base = e[ac - 1];

            if (sc == 2 && e[ac] != 0)
                size = 0xFFFFFFFFUL - base;     /* clamp to 4 GiB */
            else
                size = e[per - 1];

            if (size == 0)
                continue;
            if (base + size < base)
                size = 0xFFFFFFFFUL - base;     /* wrap: clamp */

            p->mem[p->n_mem].base = base;
            p->mem[p->n_mem].size = size;
            p->n_mem++;
        }

        DT_CloseKey(node);
    }
}

/* ---- Steps ---- */

/* Parent path of a node path ("/a/b/c" -> "/a/b"); FALSE for the root */
static BOOL dt_parent_path(const char *path, char *out, ULONG max)
{
    ULONG n = (ULONG)strlen(path);

    while (n > 0 && path[n - 1] != '/')
        n--;
    if (n <= 1)
        return FALSE;

    n--;                                        /* drop the '/' */
    if (n >= max)
        return FALSE;
    memcpy(out, path, n);
    out[n] = '\0';
    return TRUE;
}

/* UART node and its bluetooth child. *uart_out and *bt_out are open keys. */
static void dt_find_uart(APTR *uart_out, APTR *bt_out, BOOL *bt_opened)
{
    char path[DT_PATH_MAX];
    APTR aliases = DT_OpenKey((CONST_STRPTR)"/aliases");
    const char *alias = dt_str(aliases, "bluetooth");
    APTR uart = NULL, bt = NULL;

    *bt_opened = FALSE;

    if (alias != NULL && alias[0] == '/' && strlen(alias) < DT_PATH_MAX)
    {
        bt = DT_OpenKey((CONST_STRPTR)alias);
        *bt_opened = (bt != NULL);
        if (bt != NULL && dt_parent_path(alias, path, sizeof(path)))
            uart = DT_OpenKey((CONST_STRPTR)path);
    }

    if (aliases != NULL)
        DT_CloseKey(aliases);

    if (uart == NULL || !dt_has_string(uart, "compatible", "arm,pl011"))
    {
        if (bt != NULL)
            DT_CloseKey(bt);
        bt = NULL;
        *bt_opened = FALSE;
        uart = DT_OpenKey((CONST_STRPTR)DT_UART_PATH);
    }

    if (uart != NULL && bt == NULL)
    {
        APTR c;

        for (c = DT_GetChild(uart, NULL); c != NULL; c = DT_GetChild(uart, c))
        {
            CONST_STRPTR name = DT_GetKeyName(c);

            if (name != NULL && strncmp((const char *)name, "bluetooth", 9) == 0)
            {
                bt = c;
                break;
            }
        }
    }

    *uart_out = uart;
    *bt_out = bt;
}

static void dt_read_uart(struct HWPlatform *p, APTR uart, APTR bt, ULONG soc_ac)
{
    ULONG v, len = 0;
    const ULONG *cells;

    if (uart == NULL || !dt_has_string(uart, "compatible", "arm,pl011"))
        return;

    /* reg */
    cells = (const ULONG *)dt_prop(uart, "reg", &len);
    if (cells != NULL && soc_ac != 0 && len >= soc_ac * 4UL)
        p->uart_bus = cells[soc_ac - 1];

    /* arm,primecell-periphid: revision in bits 23:20; kept for hw_init()'s identity check */
    if (dt_u32(uart, "arm,primecell-periphid", 0, &v))
    {
        p->fifo_depth = (((v >> 20) & 0xFUL) < 3) ? 16 : 32;
        p->dt_periphid = v;
    }

    /* interrupts */
    cells = (const ULONG *)dt_prop(uart, "interrupts", &len);
    if (cells != NULL)
    {
        p->src_irq = HW_SRC_DT;                 /* the tree speaks: no table fallback */
        p->irq_kind = HW_IRQ_NONE;
        p->irq_number = 0;

        if (len >= 3 * 4UL && cells[0] == 0)
        {
            p->irq_kind = HW_IRQ_GIC;
            p->irq_number = (UWORD)(cells[1] + HW_GIC_SPI_BASE);
        }
        else if (len >= 2 * 4UL && (cells[0] == 1 || cells[0] == 2) && cells[1] < 32)
        {
            APTR ic = DT_OpenKey((CONST_STRPTR)DT_ARMCTRL_PATH);

            p->armctrl_ok = (UBYTE)dt_has_string(ic, "compatible", "brcm,bcm2836-armctrl-ic");
            if (ic != NULL)
                DT_CloseKey(ic);

            if (p->armctrl_ok)
            {
                p->irq_kind = HW_IRQ_ARMCTRL;
                p->irq_number = (UWORD)ARMCTRL_IRQ(cells[0], cells[1]);
            }
        }
    }

    /* uart-has-rtscts on the UART or the bluetooth node */
    if (dt_has_prop(uart, "uart-has-rtscts") || dt_has_prop(bt, "uart-has-rtscts"))
    {
        p->flow_wired = 1;
        p->src_flow = HW_SRC_DT;
    }
}

/* pinctrl-0 of the UART: one entry of the pin table per pin P1 cares about */
static void dt_read_pinctrl(struct HWPlatform *p, APTR uart)
{
    static const UBYTE pin_of[HW_PINCFG_COUNT] =
        { HW_PIN_CTS, HW_PIN_RTS, HW_PIN_TXD, HW_PIN_RXD, HW_PIN_LPO };
    ULONG len = 0;
    const ULONG *phs = (const ULONG *)dt_prop(uart, "pinctrl-0", &len);
    APTR gpio;
    ULONG k;

    if (phs == NULL)
        return;

    gpio = DT_OpenKey((CONST_STRPTR)DT_GPIO_PATH);
    if (gpio == NULL)
        return;

    p->src_flow = HW_SRC_DT;
    p->src_lpo = HW_SRC_DT;

    for (k = 0; k < len / 4UL; k++)
    {
        APTR node = dt_find_by_phandle(gpio, phs[k]);
        ULONG plen = 0, flen = 0, ulen = 0;
        const ULONG *pins, *fn, *pull;
        ULONG npins, i;

        if (node == NULL)
            continue;

        pins = (const ULONG *)dt_prop(node, "brcm,pins", &plen);
        fn = (const ULONG *)dt_prop(node, "brcm,function", &flen);
        pull = (const ULONG *)dt_prop(node, "brcm,pull", &ulen);
        if (pins == NULL)
            continue;

        npins = plen / 4UL;
        for (i = 0; i < npins; i++)
        {
            UBYTE j;

            for (j = 0; j < HW_PINCFG_COUNT; j++)
            {
                if (pins[i] != pin_of[j])
                    continue;

                p->pins[j].pin = pin_of[j];
                p->pins[j].valid = 1;
                p->pins[j].fsel = 0xFF;
                p->pins[j].pull = 0xFF;

                if (fn != NULL && flen >= 4)
                    p->pins[j].fsel = (UBYTE)fn[(i * 4UL < flen) ? i : (flen / 4UL - 1)];
                if (pull != NULL && ulen >= 4)
                    p->pins[j].pull = (UBYTE)pull[(i * 4UL < ulen) ? i : (ulen / 4UL - 1)];
            }
        }
    }

    DT_CloseKey(gpio);

    if (p->pins[HW_PINCFG_CTS].valid && p->pins[HW_PINCFG_CTS].fsel == GPIO_FSEL_ALT3 &&
        p->pins[HW_PINCFG_RTS].valid && p->pins[HW_PINCFG_RTS].fsel == GPIO_FSEL_ALT3)
        p->flow_wired = 1;

    if (p->pins[HW_PINCFG_LPO].valid && p->pins[HW_PINCFG_LPO].fsel == GPIO_FSEL_ALT0)
        p->lpo_needed = 1;
}

/* shutdown-gpios of the bluetooth node, line names, wifi-pwrseq */
static void dt_read_power(struct HWPlatform *p, APTR bt)
{
    ULONG len = 0;
    const ULONG *g = (const ULONG *)dt_prop(bt, "shutdown-gpios", &len);
    ULONG ph, pin, flags;
    APTR fw, node, gpio;
    BOOL shared = FALSE;

    if (g == NULL || len < 3 * 4UL)
        return;

    ph = g[0];
    pin = g[1];
    flags = g[2];
    if (pin > 0xFF)
        return;

    fw = DT_OpenKey((CONST_STRPTR)DT_FW_PATH);
    node = dt_find_by_phandle(fw, ph);

    if (node != NULL && dt_has_string(node, "compatible", "raspberrypi,firmware-gpio"))
    {
        char name[32];

        p->power.kind = HW_PWR_EXPANDER;
        if (dt_list_string(node, "gpio-line-names", pin, name, sizeof(name)) && dt_contains(name, "WL"))
            shared = TRUE;
    }
    else
    {
        gpio = DT_OpenKey((CONST_STRPTR)DT_GPIO_PATH);
        if (gpio != NULL && dt_phandle(gpio) == ph)
            p->power.kind = HW_PWR_SOCGPIO;
        if (gpio != NULL)
            DT_CloseKey(gpio);
    }

    if (fw != NULL)
        DT_CloseKey(fw);

    if (p->power.kind == HW_PWR_NONE)
        return;

    p->power.pin = (UBYTE)pin;
    p->power.active_high = (flags & 1UL) ? 0 : 1;

    /* The Wi-Fi power sequence names the same line */
    {
        APTR seq = DT_OpenKey((CONST_STRPTR)"/wifi-pwrseq");
        ULONG slen = 0;
        const ULONG *r = (const ULONG *)dt_prop(seq, "reset-gpios", &slen);

        if (r != NULL && slen >= 2 * 4UL && r[0] == ph && r[1] == pin)
            shared = TRUE;
        if (seq != NULL)
            DT_CloseKey(seq);
    }

    p->power.shared = shared ? 1 : 0;
    p->src_power = HW_SRC_DT;
}

static void dt_read_bt(struct HWPlatform *p, APTR bt)
{
    ULONG len = 0;
    const UBYTE *a;
    ULONG v;

    if (bt == NULL)
        return;

    if (dt_u32(bt, "max-speed", 0, &v))
        p->dt_max_speed = v;

    /* local-bd-address: six bytes, least significant first */
    a = (const UBYTE *)dt_prop(bt, "local-bd-address", &len);
    if (a != NULL && len >= 6)
    {
        UBYTE zero = 0, ones = 0, i;

        for (i = 0; i < 6; i++)
        {
            p->bd_dt[i] = a[5 - i];
            if (a[i] == 0x00)
                zero++;
            if (a[i] == 0xFF)
                ones++;
        }

        p->bd_dt_valid = (zero != 6 && ones != 6) ? 1 : 0;
    }
}

static void dt_read_dma(struct HWPlatform *p)
{
    APTR dma = DT_OpenKey((CONST_STRPTR)DT_DMA_PATH);
    ULONG v, len = 0;
    const ULONG *reg;

    if (dma == NULL || !dt_has_string(dma, "compatible", "brcm,bcm2835-dma"))
    {
        if (dma != NULL)
            DT_CloseKey(dma);
        return;
    }

    reg = (const ULONG *)dt_prop(dma, "reg", &len);
    if (reg != NULL && len >= 4)
        p->dma_bus = reg[0];

    if (dt_u32(dma, "brcm,dma-channel-mask", 0, &v))
    {
        p->dma_mask = (UWORD)v;
        p->src_dma = HW_SRC_DT;
    }

    DT_CloseKey(dma);
}

static void dt_read_soc_kind(struct HWPlatform *p, APTR root)
{
    if (p->soc != HW_SOC_UNKNOWN)
        return;

    if (dt_has_string(root, "compatible", "brcm,bcm2711"))
        p->soc = HW_SOC_BCM2711;
    else if (dt_has_string(root, "compatible", "brcm,bcm2837") ||
             dt_has_string(root, "compatible", "brcm,bcm2710"))
        p->soc = HW_SOC_BCM2837;
}

BTErr hw_dt_probe(struct HWPlatform *p)
{
    APTR root, soc, uart = NULL, bt = NULL;
    BOOL bt_opened = FALSE;
    ULONG soc_ac, soc_sc, root_ac, v;

    DeviceTreeBase = hw.dt_base;
    if (DeviceTreeBase == NULL)
        return BTERR_NOTFOUND;

    if (hw_dt_is_bcm2712())
        return dt_probe_bcm2712(p);

    soc = DT_OpenKey((CONST_STRPTR)DT_SOC_PATH);
    if (soc == NULL)
        return BTERR_NOTFOUND;

    root = DT_OpenKey((CONST_STRPTR)"/");
    root_ac = dt_cells(root, "#address-cells", 2);
    soc_ac = dt_cells(soc, "#address-cells", 2);
    soc_sc = dt_cells(soc, "#size-cells", 1);

    dt_read_soc_kind(p, root);

    /* Steps 1 to 3: ranges, dma-ranges, memory */
    dt_read_range_table(soc, "ranges", soc_ac, root_ac, soc_sc, p->ranges, &p->n_ranges, HW_MAX_RANGES);
    dt_read_range_table(soc, "dma-ranges", soc_ac, root_ac, soc_sc, p->dma_ranges, &p->n_dma_ranges,
                        HW_MAX_DMA_RANGES);
    dt_read_memory(p, root);

    /* Step 4: peripheral blocks */
    if (p->n_ranges != 0)
    {
        p->periph_cpu = hw_dt_bus_to_cpu(p, HW_BUS_PERIPH_BASE);
        p->gpio_cpu = hw_dt_bus_to_cpu(p, HW_BUS_GPIO);
        p->cprman_cpu = hw_dt_bus_to_cpu(p, HW_BUS_CPRMAN);
        p->stimer_cpu = hw_dt_bus_to_cpu(p, HW_BUS_STIMER);
        p->armctrl_cpu = hw_dt_bus_to_cpu(p, HW_BUS_ARMCTRL);
    }

    /* Steps 5 to 9 */
    dt_find_uart(&uart, &bt, &bt_opened);
    dt_read_uart(p, uart, bt, soc_ac);
    if (p->uart_bus != 0)
    {
        p->src_uart = HW_SRC_DT;
        if (p->n_ranges != 0)
            p->uart_cpu = hw_dt_bus_to_cpu(p, p->uart_bus);
    }
    if (uart != NULL)
        dt_read_pinctrl(p, uart);

    /* Steps 10 to 12 */
    dt_read_power(p, bt);
    dt_read_bt(p, bt);

    /* Steps 13 and 14 */
    dt_read_dma(p);
    if (p->dma_bus != 0 && p->n_ranges != 0)
        p->dma_cpu = hw_dt_bus_to_cpu(p, p->dma_bus);

    {
        APTR osc = DT_OpenKey((CONST_STRPTR)DT_OSC_PATH);

        if (dt_u32(osc, "clock-frequency", 0, &v))
            p->osc_hz = v;
        if (osc != NULL)
            DT_CloseKey(osc);
    }

    if (bt_opened)
        DT_CloseKey(bt);
    if (uart != NULL)
        DT_CloseKey(uart);
    if (root != NULL)
        DT_CloseKey(root);
    DT_CloseKey(soc);

    return BT_OK;
}
