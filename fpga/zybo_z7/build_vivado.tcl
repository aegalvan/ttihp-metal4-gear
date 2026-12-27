# Vivado 2022.1 Non-Project/Project Batch Build Script for Metal Gear (tt_um_metal4_gear) on Zybo Z7-10
# Usage (PowerShell, run from repo root or fpga/zybo_z7):
#   & 'C:\Xilinx\Vivado\2022.1\bin\vivado.bat' -mode batch -source fpga/zybo_z7/build_vivado.tcl

set script_dir [file dirname [file normalize [info script]]]
set repo_root  [file normalize "$script_dir/../.."]
set build_dir  "$script_dir/vivado_proj"
set part_name  "xc7z010clg400-1"

file mkdir $build_dir
create_project -force wireforge_zybo_z7 $build_dir -part $part_name

# Apply Digilent Zybo Z7-10 board part if installed locally
set zybo_boards [get_board_parts -quiet *zybo-z7-10*]
if {[llength $zybo_boards] > 0} {
    set_property board_part [lindex $zybo_boards 0] [current_project]
    puts "INFO: Using installed board part [lindex $zybo_boards 0]"
} else {
    puts "INFO: Digilent board files not found; using xc7z010clg400-1 + explicit PS7 config"
}

# Add RTL sources (FPGA build swaps RM_IHPSG13 macros for wf_bram_256x16 under SYNTH_FPGA=1)
set rtl_files [list \
    "$repo_root/src/wf_bram_256x16.v" \
    "$repo_root/src/tt_um_metal4_gear.v" \
    "$repo_root/src/host_spi/host_spi_ctrl.v" \
    "$repo_root/src/host_spi/host_spi_reg.v" \
    "$repo_root/src/host_spi/host_spi_top_level.v" \
    "$repo_root/src/pmem_arbiter/pmem_arbiter_ctrl.v" \
    "$repo_root/src/pmem_arbiter/pmem_arbiter_reg.v" \
    "$repo_root/src/pmem_arbiter/pmem_arbiter_top_level.v" \
    "$repo_root/src/pin_matrix/pin_matrix_ctrl.v" \
    "$repo_root/src/pin_matrix/pin_matrix_reg.v" \
    "$repo_root/src/pin_matrix/pin_matrix_top_level.v" \
    "$repo_root/src/crc32_prog/crc32_prog_ctrl.v" \
    "$repo_root/src/crc32_prog/crc32_prog_reg.v" \
    "$repo_root/src/crc32_prog/crc32_prog_top_level.v" \
    "$repo_root/src/prl_codec_shifter/prl_codec_shifter_ctrl.v" \
    "$repo_root/src/prl_codec_shifter/prl_codec_shifter_reg.v" \
    "$repo_root/src/prl_codec_shifter/prl_codec_shifter_top_level.v" \
    "$repo_root/src/pe_core/pe_core_ctrl.v" \
    "$repo_root/src/pe_core/pe_core_reg.v" \
    "$repo_root/src/pe_core/pe_core_top_level.v" \
    "$repo_root/src/trace_unit/trace_unit_ctrl.v" \
    "$repo_root/src/trace_unit/trace_unit_reg.v" \
    "$repo_root/src/trace_unit/trace_unit_top_level.v" \
    "$script_dir/zybo_z7_ctrl.v" \
    "$script_dir/zybo_z7_reg.v" \
    "$script_dir/zybo_z7_top_level.v" \
    "$script_dir/zybo_z7_board_top.v" \
]

add_files -norecurse $rtl_files
add_files -fileset constrs_1 -norecurse "$script_dir/zybo_z7_10.xdc"

# Enable SYNTH_FPGA=1 so tt_um_metal4_gear instantiates wf_bram_256x16 instead of IHP blackbox
set_property verilog_define {SYNTH_FPGA=1} [current_fileset]
set_property include_dirs [list "$repo_root/src"] [current_fileset]

# Create Zynq PS7 Block Design (wf_ps7_bd) providing 60 MHz FCLK_CLK0, UART1, EMIO GPIO[15:0]
create_bd_design "wf_ps7_bd"
set ps7 [create_bd_cell -type ip -vlnv xilinx.com:ip:processing_system7:5.5 ps7_0]

if {[llength $zybo_boards] > 0} {
    apply_bd_automation -rule xilinx.com:bd_rule:processing_system7 \
        -config {make_external "FIXED_IO, DDR" apply_board_preset "1"} $ps7
} else {
    create_bd_intf_port -mode Master -vlnv xilinx.com:interface:ddrx_rtl:1.0 DDR
    create_bd_intf_port -mode Master -vlnv xilinx.com:display_processing_system7:fixedio_rtl:1.0 FIXED_IO
    connect_bd_intf_net [get_bd_intf_pins ps7_0/DDR] [get_bd_intf_ports DDR]
    connect_bd_intf_net [get_bd_intf_pins ps7_0/FIXED_IO] [get_bd_intf_ports FIXED_IO]
    set_property -dict [list \
        CONFIG.PCW_CRYSTAL_PERIPHERAL_FREQMHZ {33.333333} \
        CONFIG.PCW_UIPARAM_DDR_PARTNO {MT41K256M16 RE-125} \
        CONFIG.PCW_UART1_PERIPHERAL_ENABLE {1} \
        CONFIG.PCW_UART1_UART1_IO {MIO 48 .. 49} \
    ] $ps7
}

set_property -dict [list \
    CONFIG.PCW_PRESET_BANK0_VOLTAGE {LVCMOS 3.3V} \
    CONFIG.PCW_PRESET_BANK1_VOLTAGE {LVCMOS 1.8V} \
    CONFIG.PCW_USE_M_AXI_GP0 {0} \
    CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ {60.0} \
    CONFIG.PCW_EN_CLK0_PORT {1} \
    CONFIG.PCW_EN_RST0_PORT {1} \
    CONFIG.PCW_UART1_PERIPHERAL_ENABLE {1} \
    CONFIG.PCW_UART1_UART1_IO {MIO 48 .. 49} \
    CONFIG.PCW_UART1_BAUD_RATE {115200} \
    CONFIG.PCW_GPIO_EMIO_GPIO_ENABLE {1} \
    CONFIG.PCW_GPIO_EMIO_GPIO_IO {16} \
] $ps7

# Expose exact port names consumed by zybo_z7_board_top.v
set fclk0 [create_bd_port -dir O -type clk FCLK_CLK0]
connect_bd_net [get_bd_pins ps7_0/FCLK_CLK0] $fclk0

set frst0 [create_bd_port -dir O -type rst FCLK_RESET0_N]
connect_bd_net [get_bd_pins ps7_0/FCLK_RESET0_N] $frst0

create_bd_intf_port -mode Master -vlnv xilinx.com:interface:gpio_rtl:1.0 GPIO_0
connect_bd_intf_net [get_bd_intf_pins ps7_0/GPIO_0] [get_bd_intf_ports GPIO_0]

validate_bd_design
save_bd_design
generate_target all [get_files "$build_dir/wireforge_zybo_z7.srcs/sources_1/bd/wf_ps7_bd/wf_ps7_bd.bd"]

set_property top zybo_z7_board_top [current_fileset]
update_compile_order -fileset sources_1

# Run Synthesis -> Implementation -> Bitstream -> XSA Export
launch_runs synth_1 -jobs 4
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] != "100%"} {
    error "Synthesis failed"
}

launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] != "100%"} {
    error "Implementation or bitstream generation failed"
}

open_run impl_1
report_timing_summary -file "$build_dir/timing_summary.rpt"
report_utilization    -file "$build_dir/utilization.rpt"

set xsa_out "$script_dir/wf_zybo_z7_10.xsa"
set bit_out "$script_dir/zybo_z7_board_top.bit"
file copy -force "$build_dir/wireforge_zybo_z7.runs/impl_1/zybo_z7_board_top.bit" $bit_out
write_hw_platform -fixed -include_bit -force -file $xsa_out

puts "SUCCESS: Bitstream written to $bit_out"
puts "SUCCESS: Hardware XSA written to $xsa_out"
