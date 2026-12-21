/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */

#ifndef BT_HW_REGS_H
#define BT_HW_REGS_H

/*
 * Register offsets and bit fields of the Raspberry Pi blocks P1 drives
 * (design P1-hardware.md section 6). Offsets are relative to the CPU address
 * of each block, which hw_dt.c derives from /soc ranges. Registers are 32-bit
 * little endian: access only with rd32le()/wr32le() of common/mmio.h.
 * Values marked "datasheet" are not confirmed in an Emu68 source; the run-time
 * self-test (hw_uart.c) checks the behaviour they imply.
 */

/* ---- Bus addresses (VideoCore view) and last-resort constants ---- */
#define HW_BUS_PERIPH_BASE      0x7E000000UL
#define HW_BUS_STIMER           0x7E003000UL
#define HW_BUS_DMA              0x7E007000UL
#define HW_BUS_ARMCTRL          0x7E00B200UL
#define HW_BUS_CPRMAN           0x7E101000UL
#define HW_BUS_GPIO             0x7E200000UL
#define HW_BUS_UART0            0x7E201000UL

#define HW_CPU_PERIPH_FALLBACK  0xF2000000UL    /* Emu68's first peripheral mapping */
#define HW_DMA_BUS_ALIAS        0xC0000000UL    /* uncached alias, bus view of RAM */
#define HW_DMA_WINDOW_2837      0x3F000000UL
#define HW_DMA_WINDOW_2711      0x40000000UL
#define HW_OSC_HZ_2837          19200000UL
#define HW_OSC_HZ_2711          54000000UL

/* ---- PL011 UART0 ---- */
#define UART_DR         0x00
#define UART_RSRECR     0x04
#define UART_FR         0x18
#define UART_IBRD       0x24
#define UART_FBRD       0x28
#define UART_LCRH       0x2C
#define UART_CR         0x30
#define UART_IFLS       0x34
#define UART_IMSC       0x38
#define UART_RIS        0x3C
#define UART_MIS        0x40
#define UART_ICR        0x44
#define UART_DMACR      0x48
#define UART_PERIPHID0  0xFE0
#define UART_PERIPHID1  0xFE4
#define UART_PERIPHID2  0xFE8
#define UART_PERIPHID3  0xFEC

#define UART_PART_PL011 0x011

/* DR (read): data and error flags */
#define UART_DR_DATA    0x000000FFUL
#define UART_DR_FE      (1UL << 8)
#define UART_DR_PE      (1UL << 9)
#define UART_DR_BE      (1UL << 10)
#define UART_DR_OE      (1UL << 11)
#define UART_DR_ERRORS  0x00000F00UL
/* A DR word read by DMA has bits 31:12 clear; this value marks "not written" */
#define UART_DR_SENTINEL 0xFFFFFFFFUL

/* FR */
#define UART_FR_CTS     (1UL << 0)      /* 1 = nUARTCTS low = chip ready */
#define UART_FR_BUSY    (1UL << 3)
#define UART_FR_RXFE    (1UL << 4)
#define UART_FR_TXFF    (1UL << 5)
#define UART_FR_RXFF    (1UL << 6)
#define UART_FR_TXFE    (1UL << 7)

/* LCRH */
#define UART_LCRH_FEN   (1UL << 4)
#define UART_LCRH_WLEN8 (3UL << 5)
#define UART_LCRH_8N1_FIFO  (UART_LCRH_WLEN8 | UART_LCRH_FEN)   /* 0x70 */

/* CR */
#define UART_CR_UARTEN  (1UL << 0)
#define UART_CR_LBE     (1UL << 7)
#define UART_CR_TXE     (1UL << 8)
#define UART_CR_RXE     (1UL << 9)
#define UART_CR_RTS     (1UL << 11)
#define UART_CR_RTSEN   (1UL << 14)
#define UART_CR_CTSEN   (1UL << 15)

/* IFLS: TX 1/2 and RX 1/2 */
#define UART_IFLS_1_8   0UL
#define UART_IFLS_1_4   1UL
#define UART_IFLS_1_2   2UL
#define UART_IFLS_3_4   3UL
#define UART_IFLS_7_8   4UL
#define UART_IFLS_TX(x) ((x) & 7UL)
#define UART_IFLS_RX(x) (((x) & 7UL) << 3)
#define UART_IFLS_HALF  (UART_IFLS_TX(UART_IFLS_1_2) | UART_IFLS_RX(UART_IFLS_1_2))  /* 0x12 */

/* IMSC / RIS / MIS / ICR */
#define UART_INT_RXIM   (1UL << 4)
#define UART_INT_TXIM   (1UL << 5)
#define UART_INT_RTIM   (1UL << 6)
#define UART_INT_FEIM   (1UL << 7)
#define UART_INT_PEIM   (1UL << 8)
#define UART_INT_BEIM   (1UL << 9)
#define UART_INT_OEIM   (1UL << 10)
#define UART_INT_ALL    0x7FFUL
#define UART_INT_RX_SET (UART_INT_RXIM | UART_INT_RTIM | UART_INT_OEIM | UART_INT_BEIM)
#define UART_INT_RX_ANY (UART_INT_RXIM | UART_INT_RTIM | UART_INT_OEIM | \
                         UART_INT_BEIM | UART_INT_FEIM | UART_INT_PEIM)
#define UART_INT_EDGE   (UART_INT_RTIM | UART_INT_OEIM | UART_INT_BEIM | \
                         UART_INT_FEIM | UART_INT_PEIM)     /* cleared with ICR */

/* DMACR */
#define UART_DMACR_RXDMAE   (1UL << 0)
#define UART_DMACR_TXDMAE   (1UL << 1)
#define UART_DMACR_ONERR    (1UL << 2)

/* ---- 16550 UART of the BCM2712 (brcm,bcm7271-uart): reg-shift 2, 32-bit
   access, 8 registers in 0x20 bytes (Linux 8250_bcm7271.c, 8250_port.c
   PORT_BCM7271: 32-byte FIFOs, auto RTS/CTS through MCR.AFE) ---- */
#define NS_RBR          0x00    /* read, DLAB 0 */
#define NS_THR          0x00    /* write, DLAB 0 */
#define NS_DLL          0x00    /* DLAB 1 */
#define NS_IER          0x04    /* DLAB 0 */
#define NS_DLM          0x04    /* DLAB 1 */
#define NS_IIR          0x08    /* read */
#define NS_FCR          0x08    /* write */
#define NS_LCR          0x0C
#define NS_MCR          0x10
#define NS_LSR          0x14
#define NS_MSR          0x18
#define NS_SCR          0x1C
#define NS_FIFO_SIZE    32

#define NS_IER_RDI      0x01    /* receive data and character timeout */
#define NS_IER_THRI     0x02    /* transmitter FIFO empty */
#define NS_IER_RLSI     0x04    /* receiver line status (errors) */
#define NS_IIR_NO_INT   0x01
#define NS_IIR_ID       0x0E
#define NS_IIR_RLS      0x06
#define NS_IIR_RDA      0x04
#define NS_IIR_TIMEOUT  0x0C
#define NS_IIR_THRE     0x02
#define NS_FCR_ENABLE   0x01
#define NS_FCR_CLR_RX   0x02
#define NS_FCR_CLR_TX   0x04
#define NS_FCR_TRIG_16  0x80    /* rxtrig_bytes {1, 8, 16, 30}: 16, half of the FIFO */
#define NS_LCR_8N1      0x03
#define NS_LCR_DLAB     0x80
#define NS_MCR_DTR      0x01
#define NS_MCR_RTS      0x02
#define NS_MCR_LOOP     0x10
#define NS_MCR_AFE      0x20
#define NS_LSR_DR       0x01
#define NS_LSR_OE       0x02
#define NS_LSR_PE       0x04
#define NS_LSR_FE       0x08
#define NS_LSR_BI       0x10
#define NS_LSR_THRE     0x20
#define NS_LSR_TEMT     0x40
#define NS_LSR_ERRORS   0x1E
#define NS_MSR_CTS      0x10

/* ---- BCM2712 brcmstb "gio" GPIO block (Linux gpio-brcmstb.c): banks of 32
   pins at a stride of 0x20; IODIR 1 = input ---- */
#define GIO_ODEN        0x00
#define GIO_DATA        0x04
#define GIO_IODIR       0x08
#define GIO_BANK_STRIDE 0x20
#define GIO_MAX_PIN     63

/* ---- BCM2712 pin controller (Linux pinctrl-bcm2712.c): 4-bit function
   fields, 8 pins a register; 2-bit pulls, encoded as GPIO_PULL_* below. The
   C0 and D0 steppings place the fields differently (hw_bcm2712.c). ---- */
#define PCTL_FSEL_GPIO  0
#define PCTL_PULL_MASK  3UL

/* ---- GPIO ---- */
#define GPIO_GPFSEL0    0x00
#define GPIO_GPFSEL3    0x0C
#define GPIO_GPFSEL4    0x10
#define GPIO_GPSET0     0x1C
#define GPIO_GPSET1     0x20
#define GPIO_GPCLR0     0x28
#define GPIO_GPCLR1     0x2C
#define GPIO_GPLEV0     0x34
#define GPIO_GPLEV1     0x38
#define GPIO_GPPUD      0x94    /* BCM2837 */
#define GPIO_GPPUDCLK0  0x98    /* BCM2837 */
#define GPIO_GPPUDCLK1  0x9C    /* BCM2837 */
#define GPIO_PUP_PDN0   0xE4    /* BCM2711, four registers 0xE4..0xF0 */

/* FSEL codes */
#define GPIO_FSEL_INPUT  0
#define GPIO_FSEL_OUTPUT 1
#define GPIO_FSEL_ALT0   4
#define GPIO_FSEL_ALT1   5
#define GPIO_FSEL_ALT2   6
#define GPIO_FSEL_ALT3   7
#define GPIO_FSEL_ALT4   3
#define GPIO_FSEL_ALT5   2

/* Pull, device-tree encoding (brcm,pull) */
#define GPIO_PULL_NONE   0
#define GPIO_PULL_DOWN   1
#define GPIO_PULL_UP     2
/* BCM2711 PUP_PDN field values */
#define GPIO_PUP_PDN_NONE 0
#define GPIO_PUP_PDN_UP   1
#define GPIO_PUP_PDN_DOWN 2

/* Pins P1 touches */
#define HW_PIN_CTS      30
#define HW_PIN_RTS      31
#define HW_PIN_TXD      32
#define HW_PIN_RXD      33
#define HW_PIN_LPO      43
#define HW_PIN_ZERO2W_BT 42     /* Zero 2 W BT_REG_ON */

/* BCM2712: the Bluetooth UART on GPIO 24..27 (uart0), BT_ON on gio GPIO 29 */
#define HW_PIN_BCM2712_RTS  24
#define HW_PIN_BCM2712_CTS  25
#define HW_PIN_BCM2712_TXD  26
#define HW_PIN_BCM2712_RXD  27
#define HW_PIN_BCM2712_BT   29

/* ---- CPRMAN, GPCLK2 (LPO 32.768 kHz) ---- */
#define CM_GP2CTL       0x80
#define CM_GP2DIV       0x84
#define CM_PASSWD       0x5A000000UL
#define CM_CTL_SRC_OSC  1UL
#define CM_CTL_ENAB     (1UL << 4)
#define CM_CTL_KILL     (1UL << 5)
#define CM_CTL_BUSY     (1UL << 7)
#define CM_CTL_FLIP     (1UL << 8)
#define CM_CTL_MASH(x)  (((x) & 3UL) << 9)
#define CM_CTL_SRC_MASK 0x0FUL
#define CM_CTL_KEEP     0x00FFFFFFUL    /* bits kept when rewriting with PASSWD */
#define CM_DIV_DIVI(x)  (((x) & 0xFFFUL) << 12)
#define CM_DIV_DIVF(x)  ((x) & 0xFFFUL)
#define CM_DIV_DIVI_GET(v) (((v) >> 12) & 0xFFFUL)
#define CM_DIV_DIVF_GET(v) ((v) & 0xFFFUL)
#define HW_LPO_HZ       32768UL

/* ---- DMA controller (channel n at n * 0x100) ---- */
#define DMA_CH_STRIDE   0x100
#define DMA_CS          0x00
#define DMA_CONBLK_AD   0x04
#define DMA_TI          0x08
#define DMA_SOURCE_AD   0x0C
#define DMA_DEST_AD     0x10
#define DMA_TXFR_LEN    0x14
#define DMA_NEXTCONBK   0x1C
#define DMA_DEBUG       0x20
#define DMA_INT_STATUS  0xFE0
#define DMA_ENABLE      0xFF0

#define DMA_CS_ACTIVE   (1UL << 0)
#define DMA_CS_END      (1UL << 1)
#define DMA_CS_INT      (1UL << 2)
#define DMA_CS_DREQ     (1UL << 3)
#define DMA_CS_PAUSED   (1UL << 4)
#define DMA_CS_WAITING_FOR_WRITES (1UL << 6)
#define DMA_CS_ERROR    (1UL << 8)
#define DMA_CS_PRIORITY(x)       (((x) & 0xFUL) << 16)
#define DMA_CS_PANIC_PRIORITY(x) (((x) & 0xFUL) << 20)
#define DMA_CS_WAIT_FOR_WRITES   (1UL << 28)
#define DMA_CS_ABORT    (1UL << 30)
#define DMA_CS_RESET    (1UL << 31)

#define DMA_DEBUG_READ_LAST_NOT_SET (1UL << 0)
#define DMA_DEBUG_FIFO_ERROR        (1UL << 1)
#define DMA_DEBUG_READ_ERROR        (1UL << 2)
#define DMA_DEBUG_ERRORS            0x7UL       /* write 1 to clear */
#define DMA_DEBUG_LITE              (1UL << 28)

#define DMA_TI_INTEN        (1UL << 0)
#define DMA_TI_WAIT_RESP    (1UL << 3)
#define DMA_TI_DEST_INC     (1UL << 4)
#define DMA_TI_DEST_WIDTH   (1UL << 5)
#define DMA_TI_DEST_DREQ    (1UL << 6)
#define DMA_TI_SRC_INC      (1UL << 8)
#define DMA_TI_SRC_WIDTH    (1UL << 9)
#define DMA_TI_SRC_DREQ     (1UL << 10)
#define DMA_TI_BURST(x)     (((x) & 0xFUL) << 12)
#define DMA_TI_PERMAP(x)    (((x) & 0x1FUL) << 16)
#define DMA_TI_NO_WIDE_BURSTS (1UL << 26)

/* DREQ (PERMAP) numbers */
#define DMA_DREQ_UART0_TX   12
#define DMA_DREQ_UART0_RX   14

/* TI of the two control-block kinds: one 32-bit word per character */
#define DMA_TI_TX   (DMA_TI_WAIT_RESP | DMA_TI_SRC_INC | DMA_TI_DEST_DREQ | \
                     DMA_TI_PERMAP(DMA_DREQ_UART0_TX) | DMA_TI_NO_WIDE_BURSTS)
#define DMA_TI_RX   (DMA_TI_WAIT_RESP | DMA_TI_DEST_INC | DMA_TI_SRC_DREQ | \
                     DMA_TI_PERMAP(DMA_DREQ_UART0_RX) | DMA_TI_NO_WIDE_BURSTS)

/* CS value that starts a loaded channel */
#define DMA_CS_START (DMA_CS_ACTIVE | DMA_CS_PRIORITY(8) | DMA_CS_PANIC_PRIORITY(8) | \
                      DMA_CS_WAIT_FOR_WRITES)

#define DMA_CHANNEL_MAX     14      /* channels 0..14 exist; 15 is elsewhere */
#define DMA_BCM2711_DMA4_MASK 0x7800U   /* channels 11..14, other register layout */
#define DMA_BIT15_MASK      0x8000U

/* ---- Legacy ARM interrupt controller (BCM2837) ---- */
#define ARMCTRL_PENDING_BASIC   0x00
#define ARMCTRL_PENDING1        0x04
#define ARMCTRL_PENDING2        0x08
#define ARMCTRL_ENABLE1         0x10
#define ARMCTRL_ENABLE2         0x14
#define ARMCTRL_DISABLE1        0x1C
#define ARMCTRL_DISABLE2        0x20
/* ENABLE register of interrupt irq = bank << 5 | bit (bank 1 or 2) */
#define ARMCTRL_ENABLE_REG(irq)  (ARMCTRL_ENABLE1 + ((((irq) >> 5) - 1) << 2))
#define ARMCTRL_DISABLE_REG(irq) (ARMCTRL_DISABLE1 + ((((irq) >> 5) - 1) << 2))
#define ARMCTRL_BIT(irq)         (1UL << ((irq) & 31))
#define ARMCTRL_IRQ(bank, bit)   ((((bank) & 3U) << 5) | ((bit) & 31U))
#define HW_IRQ_UART0_ARMCTRL     ARMCTRL_IRQ(2, 25)     /* 0x59 */
#define HW_IRQ_UART_BCM2712      308                    /* GIC SPI 276 */
#define HW_GIC_SPI_BASE          32U                    /* GIC id = cell1 + 32 */

/* ---- System timer ---- */
#define STIMER_CLO      0x04    /* free-running 1 MHz */

/* ---- Mailbox property tags (arguments in the order P1 passes them) ---- */
#define MBTAG_GET_BOARD_REVISION    0x00010002UL    /* -> rev */
#define MBTAG_GET_BOARD_MAC         0x00010003UL    /* -> 2 words, 6 bytes network order */
#define MBTAG_GET_BOARD_SERIAL      0x00010004UL    /* -> low, high */
#define MBTAG_GET_CLOCK_STATE       0x00030001UL    /* id -> id, state */
#define MBTAG_GET_CLOCK_RATE        0x00030002UL    /* id -> id, Hz (programmed rate) */
#define MBTAG_GET_GPIO_STATE        0x00030041UL    /* 128+pin -> status, state */
#define MBTAG_GET_GPIO_CONFIG       0x00030043UL    /* 128+pin -> status, dir, pol, term_en, term_pu, state */
#define MBTAG_SET_CLOCK_STATE       0x00038001UL    /* id, state -> id, state */
#define MBTAG_SET_CLOCK_RATE        0x00038002UL    /* id, Hz, skip_turbo -> id, Hz */
#define MBTAG_SET_GPIO_STATE        0x00038041UL    /* 128+pin, state -> status, state */
#define MBTAG_SET_GPIO_CONFIG       0x00038043UL    /* 128+pin, dir, pol, term_en, term_pu, state -> status... */
#define MBTAG_GET_DMA_CHANNELS      0x00060001UL    /* -> mask */

#define MB_CLOCK_UART               2UL
#define MB_CLOCK_STATE_ON           (1UL << 0)
#define MB_CLOCK_STATE_MISSING      (1UL << 1)
#define MB_EXPANDER_BASE            128UL           /* expander pin = 128 + offset */
#define MB_REQUEST                  0x00000000UL
#define MB_RESPONSE_OK              0x80000000UL
#define MB_TAG_RESPONSE             0x80000000UL
#define MB_ERROR_PARSE              0xFFFFFFFFUL
#define MB_GPIO_DIR_OUTPUT          1UL

/* ---- Board revision (new-style codes, bit 23 set) ---- */
#define HW_REV_NEWSTYLE             (1UL << 23)
#define HW_REV_TYPE(r)              (((r) >> 4) & 0xFFUL)
#define HW_REV_PROCESSOR(r)         (((r) >> 12) & 0xFUL)
#define HW_REV_PROC_BCM2835         0
#define HW_REV_PROC_BCM2836         1
#define HW_REV_PROC_BCM2837         2
#define HW_REV_PROC_BCM2711         3
#define HW_REV_PROC_BCM2712         4

#define HW_REVTYPE_PI3B             0x08
#define HW_REVTYPE_PI3BPLUS         0x0D
#define HW_REVTYPE_PI3APLUS         0x0E
#define HW_REVTYPE_PI4B             0x11
#define HW_REVTYPE_ZERO2W           0x12
#define HW_REVTYPE_CM4              0x14
#define HW_REVTYPE_PI5B             0x17
#define HW_REVTYPE_CM5              0x18
#define HW_REVTYPE_PI500            0x19
#define HW_REVTYPE_CM5LITE          0x1A

/* ---- UART clock ---- */
#define HW_UART_CLOCK_MAX           48000000UL      /* never request more */
#define HW_UART_CLOCK_TARGET        48000000UL
#define HW_BAUD_TOLERANCE_PERMILLE  15

#endif /* BT_HW_REGS_H */
