`timescale 1ns/1ps
module tb_uav41_full;
reg clk=0; always #5 clk=~clk;
reg rst_n=0,in_we=0,start=0,out_re=0;
reg [13:0] in_addr=0; reg [7:0] in_data=0;
reg [11:0] out_addr=0;
wire busy,done; wire [7:0] out_data;
wire [2:0] debug_layer; wire [3:0] debug_state;
uav_cnn_pingpong_4mac_packed_moderate_v1 dut(.clk(clk),.rst_n(rst_n),.in_we(in_we),.in_addr(in_addr),.in_data(in_data),
  .start(start),.busy(busy),.done(done),.out_re(out_re),.out_addr(out_addr),
  .out_data(out_data),.debug_layer(debug_layer),.debug_state(debug_state));
reg [7:0] input_px[0:9215];
integer i, rb_idx, cycles=0, layer_id, index_now;
reg [7:0] value_now;
integer count0=0,count1=0,count2=0,count3=0,count4=0;
reg all_writes_checked=0;
reg [7:0] gold0[0:13823];
reg [13823:0] seen0=0;
reg [7:0] gold1[0:5759];
reg [5759:0] seen1=0;
reg [7:0] gold2[0:8063];
reg [8063:0] seen2=0;
reg [7:0] gold3[0:8063];
reg [8063:0] seen3=0;
reg [7:0] gold4[0:2879];
reg [2879:0] seen4=0;
initial begin
 $readmemh("training/reports/milestone_D_moderate_full_bitexact_41/input_train.hex", input_px);
 $readmemh("training/reports/milestone_D_moderate_full_bitexact_41/gold_conv1.hex", gold0);
 $readmemh("training/reports/milestone_D_moderate_full_bitexact_41/gold_conv2.hex", gold1);
 $readmemh("training/reports/milestone_D_moderate_full_bitexact_41/gold_conv3.hex", gold2);
 $readmemh("training/reports/milestone_D_moderate_full_bitexact_41/gold_conv4.hex", gold3);
 $readmemh("training/reports/milestone_D_moderate_full_bitexact_41/gold_head.hex", gold4);
 repeat(4) @(negedge clk); rst_n=1;
 for(i=0;i<9216;i=i+1) begin
  @(negedge clk); in_we=1; in_addr=i; in_data=input_px[i];
 end
 @(negedge clk); in_we=0; in_addr=0; in_data=0; start=1;
 @(negedge clk); start=0;
end
always @(posedge clk) begin
 cycles=cycles+1;
 if ((cycles%1000000)==0) $display("C41 progress cycles=%0d layer=%0d c0=%0d c1=%0d c2=%0d c3=%0d head=%0d",cycles,debug_layer,count0,count1,count2,count3,count4);
 if(cycles>15000000) $fatal(1,"C41 simulation timeout cycles=%0d layer=%0d state=%0d",cycles,debug_layer,debug_state);
 if(rst_n && dut.state==4'd10) begin
  layer_id=dut.layer; index_now=dut.write_addr_comb; value_now=dut.write_value;
  if(layer_id<0 || layer_id>4) $fatal(1,"Unexpected layer=%0d",layer_id);
  if ((layer_id%2)==0) begin
    if(dut.b_we !== 1'b1) $fatal(1,"Expected write to bank B at layer=%0d",layer_id);
  end else if(dut.a_we !== 1'b1) $fatal(1,"Expected write to bank A at layer=%0d",layer_id);
  case (layer_id)
   0: begin
      if(index_now<0 || index_now>=13824) $fatal(1,"C41 conv1 invalid addr=%0d",index_now);
      if(seen0[index_now]) $fatal(1,"C41 conv1 duplicate addr=%0d",index_now);
      if(value_now !== gold0[index_now]) $fatal(1,"C41 conv1 MISMATCH addr=%0d actual=%02h expected=%02h cycle=%0d",index_now,value_now,gold0[index_now],cycles);
      seen0[index_now]=1'b1; count0=count0+1;
      if(count0==13824) $display("C41 conv1 LAYER BIT-EXACT PASS 13824/13824, cycles=%0d",cycles);
     end
   1: begin
      if(index_now<0 || index_now>=5760) $fatal(1,"C41 conv2 invalid addr=%0d",index_now);
      if(seen1[index_now]) $fatal(1,"C41 conv2 duplicate addr=%0d",index_now);
      if(value_now !== gold1[index_now]) $fatal(1,"C41 conv2 MISMATCH addr=%0d actual=%02h expected=%02h cycle=%0d",index_now,value_now,gold1[index_now],cycles);
      seen1[index_now]=1'b1; count1=count1+1;
      if(count1==5760) $display("C41 conv2 LAYER BIT-EXACT PASS 5760/5760, cycles=%0d",cycles);
     end
   2: begin
      if(index_now<0 || index_now>=8064) $fatal(1,"C41 conv3 invalid addr=%0d",index_now);
      if(seen2[index_now]) $fatal(1,"C41 conv3 duplicate addr=%0d",index_now);
      if(value_now !== gold2[index_now]) $fatal(1,"C41 conv3 MISMATCH addr=%0d actual=%02h expected=%02h cycle=%0d",index_now,value_now,gold2[index_now],cycles);
      seen2[index_now]=1'b1; count2=count2+1;
      if(count2==8064) $display("C41 conv3 LAYER BIT-EXACT PASS 8064/8064, cycles=%0d",cycles);
     end
   3: begin
      if(index_now<0 || index_now>=8064) $fatal(1,"C41 conv4 invalid addr=%0d",index_now);
      if(seen3[index_now]) $fatal(1,"C41 conv4 duplicate addr=%0d",index_now);
      if(value_now !== gold3[index_now]) $fatal(1,"C41 conv4 MISMATCH addr=%0d actual=%02h expected=%02h cycle=%0d",index_now,value_now,gold3[index_now],cycles);
      seen3[index_now]=1'b1; count3=count3+1;
      if(count3==8064) $display("C41 conv4 LAYER BIT-EXACT PASS 8064/8064, cycles=%0d",cycles);
     end
   4: begin
      if(index_now<0 || index_now>=2880) $fatal(1,"C41 head invalid addr=%0d",index_now);
      if(seen4[index_now]) $fatal(1,"C41 head duplicate addr=%0d",index_now);
      if(value_now !== gold4[index_now]) $fatal(1,"C41 head MISMATCH addr=%0d actual=%02h expected=%02h cycle=%0d",index_now,value_now,gold4[index_now],cycles);
      seen4[index_now]=1'b1; count4=count4+1;
      if(count4==2880) $display("C41 head LAYER BIT-EXACT PASS 2880/2880, cycles=%0d",cycles);
     end
   default: $fatal(1,"Unexpected layer=%0d",layer_id);
  endcase
 end
 if(rst_n && done && !all_writes_checked) begin
   if(count0 !== 13824 || seen0 !== {13824{1'b1}}) $fatal(1,"C41 conv1 missing outputs count=%0d",count0);
   if(count1 !== 5760 || seen1 !== {5760{1'b1}}) $fatal(1,"C41 conv2 missing outputs count=%0d",count1);
   if(count2 !== 8064 || seen2 !== {8064{1'b1}}) $fatal(1,"C41 conv3 missing outputs count=%0d",count2);
   if(count3 !== 8064 || seen3 !== {8064{1'b1}}) $fatal(1,"C41 conv4 missing outputs count=%0d",count3);
   if(count4 !== 2880 || seen4 !== {2880{1'b1}}) $fatal(1,"C41 head missing outputs count=%0d",count4);
  $display("C41 ALL LAYER WRITES PASS: 38592/38592; now checking 2880 public output reads");
  all_writes_checked=1;
 end
end
initial begin
 wait(done===1'b1);
 wait(all_writes_checked===1'b1);
 for(rb_idx=0;rb_idx<2880;rb_idx=rb_idx+1) begin
   @(negedge clk); out_re=1; out_addr=rb_idx;
   @(posedge clk); #1;
   if(out_data !== gold4[rb_idx]) $fatal(1,"C41 PUBLIC READBACK MISMATCH addr=%0d actual=%02h exp=%02h",rb_idx,out_data,gold4[rb_idx]);
 end
 @(negedge clk); out_re=0;
 $display("C41 FULL CNN BIT-EXACT PASS: 38592/38592 layer writes + 2880/2880 public S8 Head reads, cycles=%0d",cycles);
 $finish;
end
endmodule
