## Verified Constraints for Digilent Zybo Z7-10 (xc7z010clg400-1)
## Source: Digilent/digilent-xdc Zybo-Z7-Master.xdc (Rev. C/D/E compatible)
## Primary ASIC Clock: Zynq PS7 FCLK_CLK0 = 60.000 MHz (automatically created on wf_ps7_bd)

## Optional 125 MHz PL Reference Clock (uncomment only for standalone PL-only MMCM builds)
## set_property -dict { PACKAGE_PIN K17   IOSTANDARD LVCMOS33 } [get_ports { sysclk }];
## create_clock -add -name sys_clk_pin -period 8.00 -waveform {0 4} [get_ports { sysclk }];

## Buttons (active high on Zybo Z7; btn[0] = manual ASIC synchronous reset)
set_property -dict { PACKAGE_PIN K18   IOSTANDARD LVCMOS33 } [get_ports { btn[0] }];
set_property -dict { PACKAGE_PIN P16   IOSTANDARD LVCMOS33 } [get_ports { btn[1] }];
set_property -dict { PACKAGE_PIN K19   IOSTANDARD LVCMOS33 } [get_ports { btn[2] }];
set_property -dict { PACKAGE_PIN Y16   IOSTANDARD LVCMOS33 } [get_ports { btn[3] }];

## LEDs
set_property -dict { PACKAGE_PIN M14   IOSTANDARD LVCMOS33 } [get_ports { led[0] }];
set_property -dict { PACKAGE_PIN M15   IOSTANDARD LVCMOS33 } [get_ports { led[1] }];
set_property -dict { PACKAGE_PIN G14   IOSTANDARD LVCMOS33 } [get_ports { led[2] }];
set_property -dict { PACKAGE_PIN D18   IOSTANDARD LVCMOS33 } [get_ports { led[3] }];

## High-Speed Pmod Header JC (0-ohm resistors) -> Bidirectional Protocol Pins P[7:0]
set_property -dict { PACKAGE_PIN V15   IOSTANDARD LVCMOS33 PULLUP true } [get_ports { jc[0] }];
set_property -dict { PACKAGE_PIN W15   IOSTANDARD LVCMOS33 PULLUP true } [get_ports { jc[1] }];
set_property -dict { PACKAGE_PIN T11   IOSTANDARD LVCMOS33 PULLUP true } [get_ports { jc[2] }];
set_property -dict { PACKAGE_PIN T10   IOSTANDARD LVCMOS33 PULLUP true } [get_ports { jc[3] }];
set_property -dict { PACKAGE_PIN W14   IOSTANDARD LVCMOS33 PULLUP true } [get_ports { jc[4] }];
set_property -dict { PACKAGE_PIN Y14   IOSTANDARD LVCMOS33 PULLUP true } [get_ports { jc[5] }];
set_property -dict { PACKAGE_PIN T12   IOSTANDARD LVCMOS33 PULLUP true } [get_ports { jc[6] }];
set_property -dict { PACKAGE_PIN U12   IOSTANDARD LVCMOS33 PULLUP true } [get_ports { jc[7] }];

## High-Speed Pmod Header JD (0-ohm resistors) -> JD[5:0]=O[5:0], JD[6]=HOST_MISO, JD[7]=HOST_IRQ
set_property -dict { PACKAGE_PIN T14   IOSTANDARD LVCMOS33 } [get_ports { jd[0] }];
set_property -dict { PACKAGE_PIN T15   IOSTANDARD LVCMOS33 } [get_ports { jd[1] }];
set_property -dict { PACKAGE_PIN P14   IOSTANDARD LVCMOS33 } [get_ports { jd[2] }];
set_property -dict { PACKAGE_PIN R14   IOSTANDARD LVCMOS33 } [get_ports { jd[3] }];
set_property -dict { PACKAGE_PIN U14   IOSTANDARD LVCMOS33 } [get_ports { jd[4] }];
set_property -dict { PACKAGE_PIN U15   IOSTANDARD LVCMOS33 } [get_ports { jd[5] }];
set_property -dict { PACKAGE_PIN V17   IOSTANDARD LVCMOS33 } [get_ports { jd[6] }];
set_property -dict { PACKAGE_PIN V18   IOSTANDARD LVCMOS33 } [get_ports { jd[7] }];

## Standard Pmod Header JE (200-ohm series protection) -> JE[4:0]=I[4:0], JE[7:5]={MOSI,CS_N,SCK} Probe
set_property -dict { PACKAGE_PIN V12   IOSTANDARD LVCMOS33 PULLDOWN true } [get_ports { je[0] }];
set_property -dict { PACKAGE_PIN W16   IOSTANDARD LVCMOS33 PULLDOWN true } [get_ports { je[1] }];
set_property -dict { PACKAGE_PIN J15   IOSTANDARD LVCMOS33 PULLDOWN true } [get_ports { je[2] }];
set_property -dict { PACKAGE_PIN H15   IOSTANDARD LVCMOS33 PULLDOWN true } [get_ports { je[3] }];
set_property -dict { PACKAGE_PIN V13   IOSTANDARD LVCMOS33 PULLDOWN true } [get_ports { je[4] }];
set_property -dict { PACKAGE_PIN U17   IOSTANDARD LVCMOS33 } [get_ports { je[5] }];
set_property -dict { PACKAGE_PIN T17   IOSTANDARD LVCMOS33 } [get_ports { je[6] }];
set_property -dict { PACKAGE_PIN Y17   IOSTANDARD LVCMOS33 } [get_ports { je[7] }];

## Async Board I/O False Paths (2-FF synced internally in pin_matrix_reg & zybo_z7_reg)
set_false_path -from [get_ports { btn[*] jc[*] je[0] je[1] je[2] je[3] je[4] }]
set_false_path -to   [get_ports { led[*] jc[*] jd[*] je[5] je[6] je[7] }]
