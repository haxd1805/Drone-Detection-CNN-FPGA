`timescale 1ns/1ps
module step38_tb;
  reg clk=0; always #5 clk=~clk;
  reg rst_n=0, in_we=0, start=0, out_re=0;
  reg [13:0] in_addr=0; reg [7:0] in_data=0;
  reg [11:0] out_addr=0;
  wire busy,done; wire [7:0] out_data;
  wire [2:0] debug_layer; wire [3:0] debug_state;
  uav_cnn_pingpong_4mac_packed_moderate_v1 dut(.clk(clk), .rst_n(rst_n), .in_we(in_we), .in_addr(in_addr),
   .in_data(in_data), .start(start), .busy(busy), .done(done),
   .out_re(out_re), .out_addr(out_addr), .out_data(out_data),
   .debug_layer(debug_layer), .debug_state(debug_state));
  reg [7:0] inp[0:9215];
  integer i,cycles,fd;
  reg completed;
  initial begin
    #1;
    $display("[VECTOR_BEGIN] index=1 name=rf_cff952e8eebaab_t3");
    @(negedge clk); rst_n=0; in_we=0; start=0; out_re=0; in_addr=0; out_addr=0;
    repeat (6) @(negedge clk);
    rst_n=1;
    repeat (4) @(negedge clk);
    $readmemh("vector_01/input.hex",inp);
    for(i=0;i<9216;i=i+1) begin
      @(negedge clk); in_we=1; in_addr=i; in_data=inp[i];
    end
    @(negedge clk); in_we=0; in_addr=0; in_data=0;
    repeat (3) @(negedge clk);
    start=1;
    @(negedge clk); start=0;
    completed=0; cycles=0;
    begin: wait_done_1
      for(cycles=0;cycles<25000000;cycles=cycles+1) begin
        @(negedge clk);
        if(done===1'b1) begin completed=1; disable wait_done_1; end
        if(cycles>0 && (cycles%1000000)==0) $display("[RTL_PROGRESS] vector=1 cycles=%0d layer=%0d state=%0d",cycles,debug_layer,debug_state);
      end
    end
    if(!completed) $fatal(1,"[RTL_TIMEOUT] vector=1 limit=25000000 layer=%0d state=%0d",debug_layer,debug_state);
    $display("[RTL_DONE] vector=1 cycles=%0d",cycles);
    fd=$fopen("vector_01/actual_head.hex","w");
    if(fd==0) $fatal(1,"[FILE_OPEN_ERROR] vector=1");
    for(i=0;i<2880;i=i+1) begin
      @(negedge clk); out_re=1; out_addr=i;
      @(posedge clk); #1;
      if ((^out_data) === 1'bx) $fatal(1,"[RTL_XZ_HEAD] vector=1 address=%0d",i);
      $fwrite(fd,"%02h\n",out_data);
    end
    @(negedge clk); out_re=0; out_addr=0;
    $fclose(fd);
    $display("[RTL_HEAD_CAPTURED] vector=1 bytes=2880");
    $display("[STEP38_END_CAPTURE] vectors=1");
    $finish;
  end
endmodule
