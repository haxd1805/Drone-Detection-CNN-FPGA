#!/bin/sh
set -eu
cd "$(dirname "$0")"
iverilog -g2012 -s tb_step62_aec_table -o /tmp/tb_step62_aec_table.vvp tb_step62_aec_table.v ../gowin_project/UAV_CNN_PRIMER25K_V2_BOARD_STEP4/src/ov5640_init_table_v83.v
vvp /tmp/tb_step62_aec_table.vvp
