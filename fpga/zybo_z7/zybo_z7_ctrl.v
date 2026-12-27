/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * zybo_z7_ctrl.v — Pure combinational pin routing, reset conditioning, and LED
 * telemetry mapping between Zynq PS7 EMIO / Zybo Z7-10 Pmods and tt_um_metal4_gear.
 */

`default_nettype none

module zybo_z7_ctrl (
    input  wire       rst_n_i,
    input  wire [15:0] emio_gpio_o_i,
    output wire [15:0] emio_gpio_i_o,

    input  wire [3:0]  btn_sync2_i,
    input  wire        hb_led_i,
    input  wire [19:0] spi_act_cnt_i,

    output wire [3:0] led_o,

    // Pmod interfaces (split I/O/OE; board wrapper inserts Xilinx IOBUF on JC/JE)
    input  wire [7:0] jc_in_i,
    output wire [7:0] jc_out_o,
    output wire [7:0] jc_oe_o,
    output wire [7:0] jd_out_o,
    input  wire [4:0] je_in_i,
    output wire [2:0] je_spi_probe_o,

    // Connections to tt_um_metal4_gear ASIC core (under SYNTH_FPGA BRAM macros)
    output wire       asic_rst_n_o,
    output wire       asic_ena_o,
    output wire [7:0] asic_ui_in_o,
    input  wire [7:0] asic_uo_out_i,
    output wire [7:0] asic_uio_in_o,
    input  wire [7:0] asic_uio_out_i,
    input  wire [7:0] asic_uio_oe_i,

    output wire       spi_cs_n_o
);

    // EMIO GPIO[7:0] output bit assignments from Zynq PS7 ARM:
    //   [0] = HOST_SCK
    //   [1] = HOST_CS_N (idle high; held high cleanly while reset asserted via CS_N OR gate)
    //   [2] = HOST_MOSI
    //   [3] = SOFT_RST_N (active-high release from PS7 main.c)
    //   [4] = ASIC_ENA_OVERRIDE_N (0 -> ena=1; btn[1] forces hardware enable check)
    wire host_sck   = emio_gpio_o_i[0];
    wire host_cs_n  = emio_gpio_o_i[1];
    wire host_mosi  = emio_gpio_o_i[2];
    wire ps_rst_n   = emio_gpio_o_i[3];

    // Combined synchronous reset: PS7 FCLK_RESET0_N & PS7 EMIO SOFT_RST_N & ~btn[0]
    assign asic_rst_n_o = rst_n_i && ps_rst_n && !btn_sync2_i[0];
    assign asic_ena_o   = !emio_gpio_o_i[4];
    assign spi_cs_n_o   = host_cs_n;

    // Dedicated ASIC inputs: ui_in[2:0]=Host SPI, ui_in[7:3]=Pmod JE[4:0] (I[4:0])
    assign asic_ui_in_o = {je_in_i[4:0], host_mosi, host_cs_n, host_sck};

    // Bidirectional protocol pins P[7:0] mapped 1:1 to High-Speed Pmod JC[7:0]
    assign asic_uio_in_o = jc_in_i;
    assign jc_out_o      = asic_uio_out_i;
    assign jc_oe_o       = asic_uio_oe_i;

    // High-Speed Pmod JD[7:0] logic analyzer header:
    //   JD[5:0] = O[5:0] (uo_out[7:2])
    //   JD[6]   = HOST_MISO (uo_out[0])
    //   JD[7]   = HOST_IRQ  (uo_out[1])
    assign jd_out_o = {asic_uo_out_i[1], asic_uo_out_i[0], asic_uo_out_i[7:2]};

    // Standard Pmod JE[7:5] SPI probe outputs (mirroring internal EMIO Host SPI bus)
    assign je_spi_probe_o = {host_mosi, host_cs_n, host_sck};

    // EMIO GPIO[15:8] input readback back into Zynq PS7 ARM (pins 62..69):
    //   [8]     = HOST_MISO
    //   [9]     = HOST_IRQ
    //   [15:10] = O[5:0] live status
    //   [7:0]   = loopback of EMIO outputs for self-check
    assign emio_gpio_i_o = {asic_uo_out_i[7:2], asic_uo_out_i[1], asic_uo_out_i[0], emio_gpio_o_i[7:0]};

    // Zybo Z7-10 user LEDs:
    //   led[0] = ~0.89 Hz 60 MHz clock heartbeat (proves FCLK_CLK0 = 60 MHz)
    //   led[1] = ASIC out of reset & enabled
    //   led[2] = Host SPI CS_N activity stretcher (~17.5 ms pulse)
    //   led[3] = HOST_IRQ live status
    assign led_o[0] = hb_led_i;
    assign led_o[1] = asic_rst_n_o && asic_ena_o;
    assign led_o[2] = (spi_act_cnt_i != 20'd0);
    assign led_o[3] = asic_uo_out_i[1];

    wire _unused = &{btn_sync2_i[3:1], emio_gpio_o_i[15:8], 1'b0};

endmodule

`default_nettype wire
