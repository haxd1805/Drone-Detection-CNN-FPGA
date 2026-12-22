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
    $display("[VECTOR_BEGIN] index=2 name=rf_487b116896db61_t4");
    @(negedge clk); rst_n=0; in_we=0; start=0; out_re=0; in_addr=0; out_addr=0;
    repeat (6) @(negedge clk);
    rst_n=1;
    repeat (4) @(negedge clk);
    $readmemh("vector_02/input.hex",inp);
    for(i=0;i<9216;i=i+1) begin
      @(negedge clk); in_we=1; in_addr=i; in_data=inp[i];
    end
    @(negedge clk); in_we=0; in_addr=0; in_data=0;
    repeat (3) @(negedge clk);
    start=1;
    @(negedge clk); start=0;
    completed=0; cycles=0;
    begin: wait_done_2
      for(cycles=0;cycles<25000000;cycles=cycles+1) begin
        @(negedge clk);
        if(done===1'b1) begin completed=1; disable wait_done_2; end
        if(cycles>0 && (cycles%1000000)==0) $display("[RTL_PROGRESS] vector=2 cycles=%0d layer=%0d state=%0d",cycles,debug_layer,debug_state);
      end
    end
    if(!completed) $fatal(1,"[RTL_TIMEOUT] vector=2 limit=25000000 layer=%0d state=%0d",debug_layer,debug_state);
    $display("[RTL_DONE] vector=2 cycles=%0d",cycles);
    fd=$fopen("vector_02/actual_head.hex","w");
    if(fd==0) $fatal(1,"[FILE_OPEN_ERROR] vector=2");
    for(i=0;i<2880;i=i+1) begin
      @(negedge clk); out_re=1; out_addr=i;
      @(posedge clk); #1;
      if ((^out_data) === 1'bx) $fatal(1,"[RTL_XZ_HEAD] vector=2 address=%0d",i);
      $fwrite(fd,"%02h\n",out_data);
    end
    @(negedge clk); out_re=0; out_addr=0;
    $fclose(fd);
    $display("[RTL_HEAD_CAPTURED] vector=2 bytes=2880");
    $display("[VECTOR_BEGIN] index=3 name=rf_0b7eb5351b3bc3_t2");
    @(negedge clk); rst_n=0; in_we=0; start=0; out_re=0; in_addr=0; out_addr=0;
    repeat (6) @(negedge clk);
    rst_n=1;
    repeat (4) @(negedge clk);
    $readmemh("vector_03/input.hex",inp);
    for(i=0;i<9216;i=i+1) begin
      @(negedge clk); in_we=1; in_addr=i; in_data=inp[i];
    end
    @(negedge clk); in_we=0; in_addr=0; in_data=0;
    repeat (3) @(negedge clk);
    start=1;
    @(negedge clk); start=0;
    completed=0; cycles=0;
    begin: wait_done_3
      for(cycles=0;cycles<25000000;cycles=cycles+1) begin
        @(negedge clk);
        if(done===1'b1) begin completed=1; disable wait_done_3; end
        if(cycles>0 && (cycles%1000000)==0) $display("[RTL_PROGRESS] vector=3 cycles=%0d layer=%0d state=%0d",cycles,debug_layer,debug_state);
      end
    end
    if(!completed) $fatal(1,"[RTL_TIMEOUT] vector=3 limit=25000000 layer=%0d state=%0d",debug_layer,debug_state);
    $display("[RTL_DONE] vector=3 cycles=%0d",cycles);
    fd=$fopen("vector_03/actual_head.hex","w");
    if(fd==0) $fatal(1,"[FILE_OPEN_ERROR] vector=3");
    for(i=0;i<2880;i=i+1) begin
      @(negedge clk); out_re=1; out_addr=i;
      @(posedge clk); #1;
      if ((^out_data) === 1'bx) $fatal(1,"[RTL_XZ_HEAD] vector=3 address=%0d",i);
      $fwrite(fd,"%02h\n",out_data);
    end
    @(negedge clk); out_re=0; out_addr=0;
    $fclose(fd);
    $display("[RTL_HEAD_CAPTURED] vector=3 bytes=2880");
    $display("[VECTOR_BEGIN] index=4 name=rf_ee970cb6fb3571_t4");
    @(negedge clk); rst_n=0; in_we=0; start=0; out_re=0; in_addr=0; out_addr=0;
    repeat (6) @(negedge clk);
    rst_n=1;
    repeat (4) @(negedge clk);
    $readmemh("vector_04/input.hex",inp);
    for(i=0;i<9216;i=i+1) begin
      @(negedge clk); in_we=1; in_addr=i; in_data=inp[i];
    end
    @(negedge clk); in_we=0; in_addr=0; in_data=0;
    repeat (3) @(negedge clk);
    start=1;
    @(negedge clk); start=0;
    completed=0; cycles=0;
    begin: wait_done_4
      for(cycles=0;cycles<25000000;cycles=cycles+1) begin
        @(negedge clk);
        if(done===1'b1) begin completed=1; disable wait_done_4; end
        if(cycles>0 && (cycles%1000000)==0) $display("[RTL_PROGRESS] vector=4 cycles=%0d layer=%0d state=%0d",cycles,debug_layer,debug_state);
      end
    end
    if(!completed) $fatal(1,"[RTL_TIMEOUT] vector=4 limit=25000000 layer=%0d state=%0d",debug_layer,debug_state);
    $display("[RTL_DONE] vector=4 cycles=%0d",cycles);
    fd=$fopen("vector_04/actual_head.hex","w");
    if(fd==0) $fatal(1,"[FILE_OPEN_ERROR] vector=4");
    for(i=0;i<2880;i=i+1) begin
      @(negedge clk); out_re=1; out_addr=i;
      @(posedge clk); #1;
      if ((^out_data) === 1'bx) $fatal(1,"[RTL_XZ_HEAD] vector=4 address=%0d",i);
      $fwrite(fd,"%02h\n",out_data);
    end
    @(negedge clk); out_re=0; out_addr=0;
    $fclose(fd);
    $display("[RTL_HEAD_CAPTURED] vector=4 bytes=2880");
    $display("[VECTOR_BEGIN] index=5 name=rf_123a03f59af696_t2");
    @(negedge clk); rst_n=0; in_we=0; start=0; out_re=0; in_addr=0; out_addr=0;
    repeat (6) @(negedge clk);
    rst_n=1;
    repeat (4) @(negedge clk);
    $readmemh("vector_05/input.hex",inp);
    for(i=0;i<9216;i=i+1) begin
      @(negedge clk); in_we=1; in_addr=i; in_data=inp[i];
    end
    @(negedge clk); in_we=0; in_addr=0; in_data=0;
    repeat (3) @(negedge clk);
    start=1;
    @(negedge clk); start=0;
    completed=0; cycles=0;
    begin: wait_done_5
      for(cycles=0;cycles<25000000;cycles=cycles+1) begin
        @(negedge clk);
        if(done===1'b1) begin completed=1; disable wait_done_5; end
        if(cycles>0 && (cycles%1000000)==0) $display("[RTL_PROGRESS] vector=5 cycles=%0d layer=%0d state=%0d",cycles,debug_layer,debug_state);
      end
    end
    if(!completed) $fatal(1,"[RTL_TIMEOUT] vector=5 limit=25000000 layer=%0d state=%0d",debug_layer,debug_state);
    $display("[RTL_DONE] vector=5 cycles=%0d",cycles);
    fd=$fopen("vector_05/actual_head.hex","w");
    if(fd==0) $fatal(1,"[FILE_OPEN_ERROR] vector=5");
    for(i=0;i<2880;i=i+1) begin
      @(negedge clk); out_re=1; out_addr=i;
      @(posedge clk); #1;
      if ((^out_data) === 1'bx) $fatal(1,"[RTL_XZ_HEAD] vector=5 address=%0d",i);
      $fwrite(fd,"%02h\n",out_data);
    end
    @(negedge clk); out_re=0; out_addr=0;
    $fclose(fd);
    $display("[RTL_HEAD_CAPTURED] vector=5 bytes=2880");
    $display("[VECTOR_BEGIN] index=6 name=rf_02432dd125c9bc_t3");
    @(negedge clk); rst_n=0; in_we=0; start=0; out_re=0; in_addr=0; out_addr=0;
    repeat (6) @(negedge clk);
    rst_n=1;
    repeat (4) @(negedge clk);
    $readmemh("vector_06/input.hex",inp);
    for(i=0;i<9216;i=i+1) begin
      @(negedge clk); in_we=1; in_addr=i; in_data=inp[i];
    end
    @(negedge clk); in_we=0; in_addr=0; in_data=0;
    repeat (3) @(negedge clk);
    start=1;
    @(negedge clk); start=0;
    completed=0; cycles=0;
    begin: wait_done_6
      for(cycles=0;cycles<25000000;cycles=cycles+1) begin
        @(negedge clk);
        if(done===1'b1) begin completed=1; disable wait_done_6; end
        if(cycles>0 && (cycles%1000000)==0) $display("[RTL_PROGRESS] vector=6 cycles=%0d layer=%0d state=%0d",cycles,debug_layer,debug_state);
      end
    end
    if(!completed) $fatal(1,"[RTL_TIMEOUT] vector=6 limit=25000000 layer=%0d state=%0d",debug_layer,debug_state);
    $display("[RTL_DONE] vector=6 cycles=%0d",cycles);
    fd=$fopen("vector_06/actual_head.hex","w");
    if(fd==0) $fatal(1,"[FILE_OPEN_ERROR] vector=6");
    for(i=0;i<2880;i=i+1) begin
      @(negedge clk); out_re=1; out_addr=i;
      @(posedge clk); #1;
      if ((^out_data) === 1'bx) $fatal(1,"[RTL_XZ_HEAD] vector=6 address=%0d",i);
      $fwrite(fd,"%02h\n",out_data);
    end
    @(negedge clk); out_re=0; out_addr=0;
    $fclose(fd);
    $display("[RTL_HEAD_CAPTURED] vector=6 bytes=2880");
    $display("[VECTOR_BEGIN] index=7 name=rf_82890ff5c0c442_t2");
    @(negedge clk); rst_n=0; in_we=0; start=0; out_re=0; in_addr=0; out_addr=0;
    repeat (6) @(negedge clk);
    rst_n=1;
    repeat (4) @(negedge clk);
    $readmemh("vector_07/input.hex",inp);
    for(i=0;i<9216;i=i+1) begin
      @(negedge clk); in_we=1; in_addr=i; in_data=inp[i];
    end
    @(negedge clk); in_we=0; in_addr=0; in_data=0;
    repeat (3) @(negedge clk);
    start=1;
    @(negedge clk); start=0;
    completed=0; cycles=0;
    begin: wait_done_7
      for(cycles=0;cycles<25000000;cycles=cycles+1) begin
        @(negedge clk);
        if(done===1'b1) begin completed=1; disable wait_done_7; end
        if(cycles>0 && (cycles%1000000)==0) $display("[RTL_PROGRESS] vector=7 cycles=%0d layer=%0d state=%0d",cycles,debug_layer,debug_state);
      end
    end
    if(!completed) $fatal(1,"[RTL_TIMEOUT] vector=7 limit=25000000 layer=%0d state=%0d",debug_layer,debug_state);
    $display("[RTL_DONE] vector=7 cycles=%0d",cycles);
    fd=$fopen("vector_07/actual_head.hex","w");
    if(fd==0) $fatal(1,"[FILE_OPEN_ERROR] vector=7");
    for(i=0;i<2880;i=i+1) begin
      @(negedge clk); out_re=1; out_addr=i;
      @(posedge clk); #1;
      if ((^out_data) === 1'bx) $fatal(1,"[RTL_XZ_HEAD] vector=7 address=%0d",i);
      $fwrite(fd,"%02h\n",out_data);
    end
    @(negedge clk); out_re=0; out_addr=0;
    $fclose(fd);
    $display("[RTL_HEAD_CAPTURED] vector=7 bytes=2880");
    $display("[VECTOR_BEGIN] index=8 name=rf_df9f7c26176ddc_t1");
    @(negedge clk); rst_n=0; in_we=0; start=0; out_re=0; in_addr=0; out_addr=0;
    repeat (6) @(negedge clk);
    rst_n=1;
    repeat (4) @(negedge clk);
    $readmemh("vector_08/input.hex",inp);
    for(i=0;i<9216;i=i+1) begin
      @(negedge clk); in_we=1; in_addr=i; in_data=inp[i];
    end
    @(negedge clk); in_we=0; in_addr=0; in_data=0;
    repeat (3) @(negedge clk);
    start=1;
    @(negedge clk); start=0;
    completed=0; cycles=0;
    begin: wait_done_8
      for(cycles=0;cycles<25000000;cycles=cycles+1) begin
        @(negedge clk);
        if(done===1'b1) begin completed=1; disable wait_done_8; end
        if(cycles>0 && (cycles%1000000)==0) $display("[RTL_PROGRESS] vector=8 cycles=%0d layer=%0d state=%0d",cycles,debug_layer,debug_state);
      end
    end
    if(!completed) $fatal(1,"[RTL_TIMEOUT] vector=8 limit=25000000 layer=%0d state=%0d",debug_layer,debug_state);
    $display("[RTL_DONE] vector=8 cycles=%0d",cycles);
    fd=$fopen("vector_08/actual_head.hex","w");
    if(fd==0) $fatal(1,"[FILE_OPEN_ERROR] vector=8");
    for(i=0;i<2880;i=i+1) begin
      @(negedge clk); out_re=1; out_addr=i;
      @(posedge clk); #1;
      if ((^out_data) === 1'bx) $fatal(1,"[RTL_XZ_HEAD] vector=8 address=%0d",i);
      $fwrite(fd,"%02h\n",out_data);
    end
    @(negedge clk); out_re=0; out_addr=0;
    $fclose(fd);
    $display("[RTL_HEAD_CAPTURED] vector=8 bytes=2880");
    $display("[STEP38_END_CAPTURE] vectors=8");
    $finish;
  end
endmodule
