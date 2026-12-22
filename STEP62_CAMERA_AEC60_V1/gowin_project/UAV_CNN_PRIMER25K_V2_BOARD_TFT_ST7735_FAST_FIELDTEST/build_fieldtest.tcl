open_project UAV_CNN_PRIMER25K_V2_BOARD_TFT_ST7735_FAST_FIELDTEST.gprj
set_option -top_module uav_cam85_c47_board_stage_v6
set_option -verilog_std v2001
set_option -output_base_name UAV_CNN_PRIMER25K_V2_BOARD_TFT_ST7735_FAST_FIELDTEST
set_option -include_path {src}
set_option -use_cpu_as_gpio 1
set_option -use_sspi_as_gpio 1
set_option -use_mspi_as_gpio 1
set_option -use_ready_as_gpio 1
set_option -use_done_as_gpio 1
set_option -use_i2c_as_gpio 1
run syn
run pnr
