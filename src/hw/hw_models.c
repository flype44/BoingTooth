/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

/*
 * Per-model fallback table and board revision decoding. The device tree has
 * the first word; this table fills in what the device tree does not say
 * (design P1-hardware.md section 5.3). The revision type codes are the ones
 * of the Raspberry Pi new-style revision code; the real value is logged by
 * hw_init() at every start.
 */

#include "hw_private.h"

#define PIN_NONE    HW_NO_CHANNEL

static const struct HWModelEntry hw_models[] =
{
    /* rev_type, model, soc, name,
       power kind, pin, shared, alt pin, lpo, flow, dma mask, irq kind, irq, fifo, max speed */
    { HW_REVTYPE_PI3B,     HW_MODEL_PI3B,     HW_SOC_BCM2837, (CONST_STRPTR)"Raspberry Pi 3 Model B",
      HW_PWR_EXPANDER, 0, 0, PIN_NONE, 1, 0, 0x7F35, HW_IRQ_ARMCTRL, HW_IRQ_UART0_ARMCTRL, 16, 921600UL },

    { HW_REVTYPE_PI3BPLUS, HW_MODEL_PI3BPLUS, HW_SOC_BCM2837, (CONST_STRPTR)"Raspberry Pi 3 Model B+",
      HW_PWR_EXPANDER, 0, 0, PIN_NONE, 1, 1, 0x7F35, HW_IRQ_ARMCTRL, HW_IRQ_UART0_ARMCTRL, 16, 3000000UL },

    /* The firmware has no 3A+ device tree and passes the 3B+ one, which names
       line 0 "BT_ON". Mainline names line 1 "BT_WL_ON", one line for Bluetooth
       and Wi-Fi: both are raised, neither is ever lowered. */
    { HW_REVTYPE_PI3APLUS, HW_MODEL_PI3APLUS, HW_SOC_BCM2837, (CONST_STRPTR)"Raspberry Pi 3 Model A+",
      HW_PWR_EXPANDER, 0, 1, 1, 1, 1, 0x7F35, HW_IRQ_ARMCTRL, HW_IRQ_UART0_ARMCTRL, 16, 3000000UL },

    { HW_REVTYPE_ZERO2W,   HW_MODEL_PIZERO2W, HW_SOC_BCM2837, (CONST_STRPTR)"Raspberry Pi Zero 2 W",
      HW_PWR_SOCGPIO, HW_PIN_ZERO2W_BT, 0, PIN_NONE, 1, 1, 0x7F35, HW_IRQ_ARMCTRL, HW_IRQ_UART0_ARMCTRL, 16,
      3000000UL },

    { HW_REVTYPE_PI4B,     HW_MODEL_PI4B,     HW_SOC_BCM2711, (CONST_STRPTR)"Raspberry Pi 4 Model B",
      HW_PWR_EXPANDER, 0, 0, PIN_NONE, 0, 1, 0x07F5, HW_IRQ_GIC, 153, 32, 3000000UL },

    { HW_REVTYPE_CM4,      HW_MODEL_CM4,      HW_SOC_BCM2711, (CONST_STRPTR)"Raspberry Pi Compute Module 4",
      HW_PWR_EXPANDER, 0, 0, PIN_NONE, 0, 1, 0x07F5, HW_IRQ_GIC, 153, 32, 3000000UL },

    /* BCM2712: a 16550 UART (32-byte FIFOs), BT_ON on GPIO 29 of the brcmstb
       "gio" block, separate from WL_ON (GPIO 28); no LPO to start, no DMA (the
       DMA4 engine is not used); GIC SPI 276 = id 308. The device tree gives the
       pin, the interrupt and the addresses; the rows are the fallback. */
    { HW_REVTYPE_PI5B,     HW_MODEL_PI5B,     HW_SOC_BCM2712, (CONST_STRPTR)"Raspberry Pi 5",
      HW_PWR_GIO, HW_PIN_BCM2712_BT, 0, PIN_NONE, 0, 1, 0, HW_IRQ_GIC, HW_IRQ_UART_BCM2712, 32, 3000000UL },

    { HW_REVTYPE_CM5,      HW_MODEL_CM5,      HW_SOC_BCM2712, (CONST_STRPTR)"Raspberry Pi Compute Module 5",
      HW_PWR_GIO, HW_PIN_BCM2712_BT, 0, PIN_NONE, 0, 1, 0, HW_IRQ_GIC, HW_IRQ_UART_BCM2712, 32, 3000000UL },

    { HW_REVTYPE_CM5LITE,  HW_MODEL_CM5LITE,  HW_SOC_BCM2712, (CONST_STRPTR)"Raspberry Pi Compute Module 5 Lite",
      HW_PWR_GIO, HW_PIN_BCM2712_BT, 0, PIN_NONE, 0, 1, 0, HW_IRQ_GIC, HW_IRQ_UART_BCM2712, 32, 3000000UL },

    { HW_REVTYPE_PI500,    HW_MODEL_PI500,    HW_SOC_BCM2712, (CONST_STRPTR)"Raspberry Pi 500",
      HW_PWR_GIO, HW_PIN_BCM2712_BT, 0, PIN_NONE, 0, 1, 0, HW_IRQ_GIC, HW_IRQ_UART_BCM2712, 32, 3000000UL },
};

#define HW_N_MODELS ((UBYTE)(sizeof(hw_models) / sizeof(hw_models[0])))

const struct HWModelEntry *hw_model_lookup(ULONG revision)
{
    UBYTE i;
    ULONG type;

    if (!(revision & HW_REV_NEWSTYLE))
        return NULL;                    /* Pi 1 and Pi 2 codes: no Bluetooth */

    type = HW_REV_TYPE(revision);
    for (i = 0; i < HW_N_MODELS; i++)
        if (hw_models[i].rev_type == type)
            return &hw_models[i];

    return NULL;
}

UBYTE hw_model_soc_from_revision(ULONG revision)
{
    if (!(revision & HW_REV_NEWSTYLE))
        return HW_SOC_UNKNOWN;

    switch (HW_REV_PROCESSOR(revision))
    {
        case HW_REV_PROC_BCM2837:
            return HW_SOC_BCM2837;
        case HW_REV_PROC_BCM2711:
            return HW_SOC_BCM2711;
        case HW_REV_PROC_BCM2712:
            return HW_SOC_BCM2712;
        default:
            return HW_SOC_UNKNOWN;
    }
}

CONST_STRPTR hw_model_name(UBYTE model)
{
    UBYTE i;

    for (i = 0; i < HW_N_MODELS; i++)
        if (hw_models[i].model == model)
            return hw_models[i].name;

    return (CONST_STRPTR)"unknown";
}
