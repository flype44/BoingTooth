/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * BCM2712 pins: the pin controller that muxes the Bluetooth UART onto GPIO
 * 24..27, and the brcmstb "gio" block that drives BT_ON (GPIO 29).
 *
 * The C0 and D0 steppings place the mux and pull fields of these pins in
 * different registers (Linux pinctrl-bcm2712.c, bcm2712_c0_gpio_pin_regs and
 * bcm2712_d0_gpio_pin_regs), and the uart0 function number of GPIO 24 differs.
 * The firmware device tree may name the wrong one (a CM5 Lite with D0 silicon
 * got "brcm,bcm2712c0-pinctrl"), so hw_bcm2712_init() checks the choice on the
 * registers: the firmware leaves the Wi-Fi SDIO pins 30 and 31 on sd2, which
 * is function 4 on C0 and function 1 on D0.
 *
 * Read-modify-write sequences run under Disable(): other drivers share these
 * registers.
 */

#include <proto/exec.h>

#include "hw_private.h"

#define PCTL_FIRST_PIN  24
#define PCTL_LAST_PIN   31

struct PctlField
{
    UBYTE mux_off, mux_shift, pull_off, pull_shift;
};

/* GPIO 24..31 */
static const struct PctlField pctl_c0[8] =
{
    { 0x0C, 0, 0x24, 2 }, { 0x0C, 4, 0x24, 4 }, { 0x0C, 8, 0x24, 6 }, { 0x0C, 12, 0x24, 8 },
    { 0x0C, 16, 0x24, 10 }, { 0x0C, 20, 0x24, 12 }, { 0x0C, 24, 0x24, 14 }, { 0x0C, 28, 0x24, 16 },
};

static const struct PctlField pctl_d0[8] =
{
    { 0x08, 0, 0x14, 12 }, { 0x08, 4, 0x14, 14 }, { 0x08, 8, 0x14, 16 }, { 0x08, 12, 0x14, 18 },
    { 0x08, 16, 0x14, 20 }, { 0x08, 20, 0x14, 22 }, { 0x08, 24, 0x14, 24 }, { 0x08, 28, 0x14, 26 },
};

/* uart0 function of GPIO 24..27 */
static const UBYTE uart0_c0[4] = { 3, 4, 4, 4 };
static const UBYTE uart0_d0[4] = { 4, 4, 4, 4 };

#define SD2_C0  4
#define SD2_D0  1

#define PCTL_REG(off)   ((volatile void *)(hw.plat.pinctrl_cpu + (off)))
#define GIO_REG(pin, r) ((volatile void *)(hw.plat.gio_cpu + (ULONG)((pin) >> 5) * GIO_BANK_STRIDE + (r)))

static const struct PctlField *pctl_field(UBYTE stepping, UBYTE pin)
{
    if (pin < PCTL_FIRST_PIN || pin > PCTL_LAST_PIN)
        return NULL;
    return &(stepping == 'C' ? pctl_c0 : pctl_d0)[pin - PCTL_FIRST_PIN];
}

static UBYTE pctl_get_mux(UBYTE stepping, UBYTE pin)
{
    const struct PctlField *f = pctl_field(stepping, pin);

    if (f == NULL || hw.plat.pinctrl_cpu == 0)
        return 0xFF;
    return (UBYTE)((rd32le(PCTL_REG(f->mux_off)) >> f->mux_shift) & 0xFUL);
}

static void pctl_rmw(UBYTE off, UBYTE shift, ULONG mask, ULONG value)
{
    volatile void *reg = PCTL_REG(off);

    Disable();
    wr32le(reg, (rd32le(reg) & ~(mask << shift)) | ((value & mask) << shift));
    Enable();
}

/* Does the layout of this stepping read sd2 on both SDIO pins? */
static BOOL pctl_layout_matches(UBYTE stepping)
{
    UBYTE want = (stepping == 'C') ? SD2_C0 : SD2_D0;

    return pctl_get_mux(stepping, 30) == want && pctl_get_mux(stepping, 31) == want;
}

void hw_bcm2712_init(struct HWPlatform *p)
{
    UBYTE dt = p->pctl_d0_dt ? 'D' : 'C';
    UBYTE other = (dt == 'D') ? 'C' : 'D';

    p->stepping = dt;
    if (p->pinctrl_cpu == 0)
        return;

    if (pctl_layout_matches(dt))
        HW_LOG(BTLOG_INFO, "BCM2712 pin controller: %c0 layout, as the device tree says", (int)dt);
    else if (pctl_layout_matches(other))
    {
        p->stepping = other;
        HW_LOG(BTLOG_WARN, "BCM2712 pin controller: the device tree says %c0, the registers are %c0: using %c0",
               (int)dt, (int)other, (int)other);
    }
    else
        HW_LOG(BTLOG_WARN, "BCM2712 pin controller: SDIO pins not on sd2, %c0 layout from the device tree", (int)dt);
}

void hw_bcm2712_setup_uart(void)
{
    static const UBYTE pins[4] =
        { HW_PIN_BCM2712_RTS, HW_PIN_BCM2712_CTS, HW_PIN_BCM2712_TXD, HW_PIN_BCM2712_RXD };
    /* Raspberry Pi 5 device tree: pull-up on the inputs, none on the outputs */
    static const UBYTE pulls[4] = { GPIO_PULL_NONE, GPIO_PULL_UP, GPIO_PULL_NONE, GPIO_PULL_UP };
    const UBYTE *fsel = (hw.plat.stepping == 'C') ? uart0_c0 : uart0_d0;
    UBYTE i;

    if (hw.plat.pinctrl_cpu == 0)
        return;

    /* Pulls first, then the functions: no pin floats as a UART input */
    for (i = 0; i < 4; i++)
    {
        const struct PctlField *f = pctl_field(hw.plat.stepping, pins[i]);

        pctl_rmw(f->pull_off, f->pull_shift, PCTL_PULL_MASK, pulls[i]);
    }
    for (i = 0; i < 4; i++)
    {
        const struct PctlField *f = pctl_field(hw.plat.stepping, pins[i]);

        pctl_rmw(f->mux_off, f->mux_shift, 0xFUL, fsel[i]);
    }
}

void hw_gio_write(UBYTE pin, BOOL high)
{
    volatile void *data, *dir;
    ULONG bit = 1UL << (pin & 31);

    if (pin > GIO_MAX_PIN || hw.plat.gio_cpu == 0)
        return;

    data = GIO_REG(pin, GIO_DATA);
    dir = GIO_REG(pin, GIO_IODIR);

    /* Level before direction: no glitch when the pin becomes an output */
    Disable();
    wr32le(data, high ? (rd32le(data) | bit) : (rd32le(data) & ~bit));
    wr32le(dir, rd32le(dir) & ~bit);
    Enable();
}

BOOL hw_gio_read(UBYTE pin)
{
    if (pin > GIO_MAX_PIN || hw.plat.gio_cpu == 0)
        return FALSE;
    return (rd32le(GIO_REG(pin, GIO_DATA)) >> (pin & 31)) & 1UL ? TRUE : FALSE;
}
