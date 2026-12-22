create_clock -name sys_clk -period 20.000 [get_ports {sys_clk}]
create_clock -name cam_pclk -period 22.857 [get_ports {cam_pclk}]
create_generated_clock -name core_clk -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 13 -divide_by 10 [get_nets {core_clk}]
set_clock_groups -asynchronous -group [get_clocks {sys_clk}] -group [get_clocks {core_clk}] -group [get_clocks {cam_pclk}]
