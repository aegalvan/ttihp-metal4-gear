/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * Vitis Bare-Metal PS7 Firmware for Metal Gear HIL on Digilent Zybo Z7-10.
 * Bridges 115200-baud USB-UART commands (tools/zybo_hil.py) to EMIO GPIO SPI
 * Mode-0 transactions against tt_um_metal4_gear @ 60 MHz FCLK_CLK0.
 *
 * EMIO GPIO Bank 2 Pin Map (logical XGpioPs pin = 54 + EMIO_IDX):
 *   Outputs (PS -> PL):
 *     54 (EMIO[0]) : HOST_SCK
 *     55 (EMIO[1]) : HOST_CS_N (idle = 1)
 *     56 (EMIO[2]) : HOST_MOSI
 *     57 (EMIO[3]) : SOFT_RST_N (0 = hold reset, 1 = release ASIC)
 *     58 (EMIO[4]) : ASIC_ENA_OVERRIDE_N (0 = ena asserted)
 *   Inputs (PL -> PS):
 *     62 (EMIO[8])     : HOST_MISO
 *     63 (EMIO[9])     : HOST_IRQ
 *     64..69 (EMIO[15:10]) : O[5:0]
 */

#include <ctype.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "xparameters.h"
#include "xgpiops.h"
#include "xuartps.h"
#include "sleep.h"

#define EMIO_BASE_PIN     54U
#define PIN_HOST_SCK      (EMIO_BASE_PIN + 0U)
#define PIN_HOST_CS_N     (EMIO_BASE_PIN + 1U)
#define PIN_HOST_MOSI     (EMIO_BASE_PIN + 2U)
#define PIN_SOFT_RST_N    (EMIO_BASE_PIN + 3U)
#define PIN_ENA_OVRD_N    (EMIO_BASE_PIN + 4U)

#define PIN_HOST_MISO     (EMIO_BASE_PIN + 8U)
#define PIN_HOST_IRQ      (EMIO_BASE_PIN + 9U)
#define PIN_PROTO_O_BASE  (EMIO_BASE_PIN + 10U)

#ifndef XPAR_PS7_UART_1_DEVICE_ID
#define UART_DEV_ID XPAR_XUARTPS_0_DEVICE_ID
#else
#define UART_DEV_ID XPAR_PS7_UART_1_DEVICE_ID
#endif

#ifndef XPAR_XGPIOPS_0_DEVICE_ID
#define GPIO_DEV_ID 0U
#else
#define GPIO_DEV_ID XPAR_XGPIOPS_0_DEVICE_ID
#endif

static XGpioPs g_gpio;
static XUartPs g_uart;

/* Half-period delay for EMIO SPI: ~1 us -> ~500 kHz SCK (safely < 60 MHz / 6) */
static inline void spi_half_delay(void) {
    usleep(1);
}

static uint64_t spi_xfer48(uint64_t mosi_frame) {
    uint64_t miso_frame = 0ULL;

    /* Set first MOSI bit before dropping CS_N cleanly in Mode 0 */
    XGpioPs_WritePin(&g_gpio, PIN_HOST_SCK, 0U);
    XGpioPs_WritePin(&g_gpio, PIN_HOST_MOSI, (uint32_t)((mosi_frame >> 47) & 1ULL));
    spi_half_delay();
    XGpioPs_WritePin(&g_gpio, PIN_HOST_CS_N, 0U);
    spi_half_delay();

    for (int bit = 47; bit >= 0; --bit) {
        uint32_t mosi = (uint32_t)((mosi_frame >> bit) & 1ULL);
        XGpioPs_WritePin(&g_gpio, PIN_HOST_MOSI, mosi);
        spi_half_delay();

        /* Rising edge: target samples MOSI; host samples MISO */
        XGpioPs_WritePin(&g_gpio, PIN_HOST_SCK, 1U);
        spi_half_delay();
        uint32_t miso = XGpioPs_ReadPin(&g_gpio, PIN_HOST_MISO) & 1U;
        miso_frame = (miso_frame << 1) | (uint64_t)miso;

        /* Falling edge: target shifts next MISO bit */
        XGpioPs_WritePin(&g_gpio, PIN_HOST_SCK, 0U);
        spi_half_delay();
    }

    XGpioPs_WritePin(&g_gpio, PIN_HOST_CS_N, 1U);
    XGpioPs_WritePin(&g_gpio, PIN_HOST_MOSI, 0U);
    spi_half_delay();
    return miso_frame;
}

static int uart_readline(char *buf, int max_len) {
    int idx = 0;
    while (idx < (max_len - 1)) {
        u8 ch = XUartPs_RecvByte(g_uart.Config.BaseAddress);
        if (ch == '\r') {
            continue;
        }
        if (ch == '\n') {
            buf[idx] = '\0';
            return idx;
        }
        buf[idx++] = (char)ch;
    }
    buf[idx] = '\0';
    return idx;
}

static void uart_puts(const char *s) {
    while (*s != '\0') {
        XUartPs_SendByte(g_uart.Config.BaseAddress, (u8)(*s++));
    }
}

static int parse_hex48(const char *s, uint64_t *out) {
    uint64_t val = 0ULL;
    int digits = 0;
    while (*s != '\0' && isspace((int)(unsigned char)*s)) {
        s++;
    }
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        s += 2;
    }
    while (*s != '\0' && isxdigit((int)(unsigned char)*s)) {
        char c = *s++;
        uint64_t nib = (uint64_t)((c <= '9') ? (c - '0') : ((toupper((int)(unsigned char)c) - 'A') + 10));
        val = (val << 4) | nib;
        digits++;
    }
    if (digits == 0 || digits > 12) {
        return -1;
    }
    *out = val;
    return 0;
}

static int init_peripherals(void) {
    XUartPs_Config *ucfg = XUartPs_LookupConfig(UART_DEV_ID);
    if (ucfg == NULL) {
        return -1;
    }
    if (XUartPs_CfgInitialize(&g_uart, ucfg, ucfg->BaseAddress) != XST_SUCCESS) {
        return -1;
    }
    XUartPs_SetBaudRate(&g_uart, 115200U);

    XGpioPs_Config *gcfg = XGpioPs_LookupConfig(GPIO_DEV_ID);
    if (gcfg == NULL) {
        return -1;
    }
    if (XGpioPs_CfgInitialize(&g_gpio, gcfg, gcfg->BaseAddr) != XST_SUCCESS) {
        return -1;
    }

    /* Configure EMIO[4:0] as outputs; leave EMIO[15:8] as inputs */
    for (uint32_t pin = PIN_HOST_SCK; pin <= PIN_ENA_OVRD_N; ++pin) {
        XGpioPs_SetDirectionPin(&g_gpio, pin, 1U);
        XGpioPs_SetOutputEnablePin(&g_gpio, pin, 1U);
    }
    for (uint32_t pin = PIN_HOST_MISO; pin <= (EMIO_BASE_PIN + 15U); ++pin) {
        XGpioPs_SetDirectionPin(&g_gpio, pin, 0U);
        XGpioPs_SetOutputEnablePin(&g_gpio, pin, 0U);
    }

    /* Clean synchronous reset pulse at boot: CS_N=1, ENA=1, pulse SOFT_RST_N low->high */
    XGpioPs_WritePin(&g_gpio, PIN_HOST_SCK, 0U);
    XGpioPs_WritePin(&g_gpio, PIN_HOST_CS_N, 1U);
    XGpioPs_WritePin(&g_gpio, PIN_HOST_MOSI, 0U);
    XGpioPs_WritePin(&g_gpio, PIN_ENA_OVRD_N, 0U);
    XGpioPs_WritePin(&g_gpio, PIN_SOFT_RST_N, 0U);
    usleep(10);
    XGpioPs_WritePin(&g_gpio, PIN_SOFT_RST_N, 1U);
    usleep(10);
    return 0;
}

int main(void) {
    char cmd[128];
    char out[128];

    if (init_peripherals() != 0) {
        return -1;
    }

    uart_puts("READY WF-ZYBO\n");

    for (;;) {
        int n = uart_readline(cmd, sizeof(cmd));
        if (n <= 0) {
            continue;
        }

        if (strcmp(cmd, "PING") == 0) {
            uart_puts("PONG WF-ZYBO\n");
        } else if (strncmp(cmd, "RST ", 4) == 0) {
            uint32_t val = (atoi(&cmd[4]) != 0) ? 1U : 0U;
            XGpioPs_WritePin(&g_gpio, PIN_SOFT_RST_N, val);
            snprintf(out, sizeof(out), "OK RST %lu\n", (unsigned long)val);
            uart_puts(out);
        } else if (strncmp(cmd, "SPI ", 4) == 0) {
            uint64_t mosi = 0ULL;
            if (parse_hex48(&cmd[4], &mosi) != 0) {
                uart_puts("ERR BAD_HEX\n");
            } else {
                uint64_t miso = spi_xfer48(mosi);
                uint32_t hi = (uint32_t)(miso >> 32) & 0xFFFFU;
                uint32_t lo = (uint32_t)(miso & 0xFFFFFFFFULL);
                snprintf(out, sizeof(out), "OK %04lX%08lX\n",
                         (unsigned long)hi, (unsigned long)lo);
                uart_puts(out);
            }
        } else if (strcmp(cmd, "STAT") == 0) {
            uint32_t irq = XGpioPs_ReadPin(&g_gpio, PIN_HOST_IRQ) & 1U;
            uint32_t o_pins = 0U;
            for (uint32_t k = 0U; k < 6U; ++k) {
                o_pins |= (XGpioPs_ReadPin(&g_gpio, PIN_PROTO_O_BASE + k) & 1U) << k;
            }
            snprintf(out, sizeof(out), "OK IRQ=%lu O=0x%02lX\n",
                     (unsigned long)irq, (unsigned long)o_pins);
            uart_puts(out);
        } else {
            uart_puts("ERR UNKNOWN_CMD\n");
        }
    }
    return 0;
}
