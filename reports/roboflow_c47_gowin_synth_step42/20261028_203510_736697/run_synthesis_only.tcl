# STEP42 C47 Step4 INDEPENDENT GOWIN SYNTHESIS-ONLY EXPERIMENT
# Part: GW5A-LV25MG121NC1/I0  variant: GW5A-25A; user must confirm physical board variant.
# IMPORTANT: executes SYNTHESIS ONLY, not place & route, timing, bitstream or board.
# Run from the Step42 output folder with: gw_sh run_synthesis_only.tcl
set_device -name GW5A-25A GW5A-LV25MG121NC1/I0
add_file src/uav_cnn_pingpong_4mac_packed_moderate_v1.v
set_option -top_module uav_cnn_pingpong_4mac_packed_moderate_v1
set_option -verilog_std v2001
set_option -output_base_name c47_step4_synth_only
set_option -print_all_synthesis_warning 1
run syn
