`timescale 1ns/1ps
module tb_step62_aec_table;
  reg [7:0] index;
  wire valid,is_delay,last;
  wire [15:0] reg_addr, delay_ms;
  wire [7:0] reg_data;
  ov5640_init_table_v1 uut(.index(index),.valid(valid),.is_delay(is_delay),.last(last),.reg_addr(reg_addr),.reg_data(reg_data),.delay_ms(delay_ms));
  integer i;
  task check_reg;
    input [7:0] idx;
    input [15:0] addr;
    input [7:0] value;
    begin
      index=idx;#1;
      if (valid !== 1'b1 || is_delay !== 1'b0 || reg_addr !== addr || reg_data !== value)
        $fatal(1,"FAIL index %d got %h=%h",idx,reg_addr,reg_data);
    end
  endtask
  initial begin
    for (i=0;i<96;i=i+1) begin index=i;#1;if(valid!==1'b1) $fatal(1,"missing table index %d",i);end
    index=8'd2;#1;
    if(!is_delay || delay_ms != 16'd10) $fatal(1,"10ms reset delay lost");
    check_reg(89,16'h3a0f,8'h40);
    check_reg(90,16'h3a10,8'h37);
    check_reg(91,16'h3a1b,8'h40);
    check_reg(92,16'h3a1e,8'h37);
    check_reg(93,16'h3a11,8'h80);
    check_reg(94,16'h3a1f,8'h1b);
    check_reg(95,16'h3503,8'h00);
    if (last!==1'b1) $fatal(1,"last-entry flag missing");
    index=8'd96;#1;
    if(valid!==1'b0) $fatal(1,"out of range table index must be invalid");
    $display("[PASS] STEP62 SCCB table 96 entries, AEC target60, auto AEC/AGC retained");
    $finish;
  end
endmodule
