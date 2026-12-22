`timescale 1ns/1ps
// Four-tile deterministic NMS. Single-clock FSM, no inferred area multipliers.
// IoU arithmetic uses 8 unsigned shift-add iterations per product.
// Candidate/response ports, tie-breaking, threshold (IoU>=1/2) unchanged.
// TEST CANDIDATE ONLY: require Icarus + Gowin P&R + physical F/Q validation.
module uav_c47_four_tile_nms_pipelined_v1_3 (
    input wire clk,
    input wire rst_n,
    input wire frame_start,
    input wire cand_valid,
    input wire [1:0] cand_tile,
    input wire cand_detected,
    input wire [7:0] cand_score_q8,
    input wire [7:0] cand_x1,
    input wire [6:0] cand_y1,
    input wire [7:0] cand_x2,
    input wire [6:0] cand_y2,
    input wire frame_finish,
    output reg result_valid,
    output reg [1:0] result_tile,
    output reg [7:0] result_score_q8,
    output reg [7:0] result_x1,
    output reg [6:0] result_y1,
    output reg [7:0] result_x2,
    output reg [6:0] result_y2,
    output reg frame_done,
    output reg frame_error,
    output wire busy
);
    localparam [3:0] ST_WAIT=4'd0, ST_COLLECT=4'd1,
                     ST_PICK=4'd2, ST_PREP_WIN=4'd3,
                     ST_CHECK_SELECT=4'd4, ST_PREP_OTHER=4'd5,
                     ST_PREP_INTER=4'd6, ST_MUL_RUN=4'd7,
                     ST_MUL_CAPTURE=4'd8, ST_TEST=4'd9,
                     ST_NEXT=4'd10, ST_EMIT=4'd11;
    reg [3:0] state;
    assign busy = (state != ST_WAIT);

    reg [3:0] seen_mask, blocked_mask, pending_blocked;
    reg det0,det1,det2,det3;
    reg [7:0] score0,score1,score2,score3;
    reg [7:0] x10,x11,x12,x13,x20,x21,x22,x23;
    reg [6:0] y10,y11,y12,y13,y20,y21,y22,y23;
    wire invalid_box = cand_detected &&
       ((cand_x1 > cand_x2) || (cand_y1 > cand_y2) ||
        (cand_x2 > 8'd159) || (cand_y2 > 7'd119));

    reg [2:0] best_idx;
    reg [7:0] best_score,best_x1,best_x2;
    reg [6:0] best_y1,best_y2;
    // Only strict greater score replaces the first tile, so ties use lower tile.
    always @(*) begin
        best_idx=3'd4; best_score=8'd0;
        if(seen_mask[0] && det0 && !blocked_mask[0]) begin
            best_idx=3'd0;best_score=score0;
        end
        if(seen_mask[1] && det1 && !blocked_mask[1] &&
           (best_idx==3'd4 || score1>best_score)) begin
            best_idx=3'd1;best_score=score1;
        end
        if(seen_mask[2] && det2 && !blocked_mask[2] &&
           (best_idx==3'd4 || score2>best_score)) begin
            best_idx=3'd2;best_score=score2;
        end
        if(seen_mask[3] && det3 && !blocked_mask[3] &&
           (best_idx==3'd4 || score3>best_score)) begin
            best_idx=3'd3;best_score=score3;
        end
        best_x1=0;best_x2=0;best_y1=0;best_y2=0;
        case(best_idx)
          3'd0:begin best_x1=x10;best_x2=x20;best_y1=y10;best_y2=y20;end
          3'd1:begin best_x1=x11;best_x2=x21;best_y1=y11;best_y2=y21;end
          3'd2:begin best_x1=x12;best_x2=x22;best_y1=y12;best_y2=y22;end
          3'd3:begin best_x1=x13;best_x2=x23;best_y1=y13;best_y2=y23;end
          default:begin end
        endcase
    end

    reg [1:0] win_idx,check_idx;
    reg [7:0] win_score,win_x1,win_x2;
    reg [6:0] win_y1,win_y2;
    reg [7:0] win_w;
    reg [7:0] win_h;
    reg [15:0] win_area,other_area,inter_area;
    reg [7:0] other_w,other_h,inter_w,inter_h;
    reg other_det,other_seen,other_blocked;
    reg [7:0] other_x1,other_x2;
    reg [6:0] other_y1,other_y2;
    always @(*) begin
        other_det=0;other_seen=0;other_blocked=0;
        other_x1=0;other_x2=0;other_y1=0;other_y2=0;
        case(check_idx)
          2'd0:begin other_det=det0;other_seen=seen_mask[0];
             other_blocked=blocked_mask[0];other_x1=x10;other_x2=x20;other_y1=y10;other_y2=y20;end
          2'd1:begin other_det=det1;other_seen=seen_mask[1];
             other_blocked=blocked_mask[1];other_x1=x11;other_x2=x21;other_y1=y11;other_y2=y21;end
          2'd2:begin other_det=det2;other_seen=seen_mask[2];
             other_blocked=blocked_mask[2];other_x1=x12;other_x2=x22;other_y1=y12;other_y2=y22;end
          2'd3:begin other_det=det3;other_seen=seen_mask[3];
             other_blocked=blocked_mask[3];other_x1=x13;other_x2=x23;other_y1=y13;other_y2=y23;end
        endcase
    end

    wire [7:0] ixlo = (win_x1 > other_x1) ? win_x1 : other_x1;
    wire [7:0] ixhi = (win_x2 < other_x2) ? win_x2 : other_x2;
    wire [6:0] iylo = (win_y1 > other_y1) ? win_y1 : other_y1;
    wire [6:0] iyhi = (win_y2 < other_y2) ? win_y2 : other_y2;
    wire [16:0] union_sum = {1'b0,win_area}+{1'b0,other_area}-{1'b0,inter_area};
    wire [16:0] twice_inter = {inter_area,1'b0};
    // Independent low-cost exact-duplicate guard; avoids redundant boxes even
    // if a physical multiplier datapath is faulty. Main suppression still IoU.
    wire exact_same = (win_x1==other_x1) && (win_x2==other_x2) &&
                      (win_y1==other_y1) && (win_y2==other_y2);

    reg [15:0] mul_acc, mul_shift;
    reg [7:0] mul_bits;
    reg [2:0] mul_count;
    reg [1:0] mul_phase;  // 0=winner, 1=other, 2=intersection

    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            state<=ST_WAIT;
            seen_mask<=0;blocked_mask<=0;pending_blocked<=0;
            det0<=0;det1<=0;det2<=0;det3<=0;
            score0<=0;score1<=0;score2<=0;score3<=0;
            x10<=0;x11<=0;x12<=0;x13<=0;
            x20<=0;x21<=0;x22<=0;x23<=0;
            y10<=0;y11<=0;y12<=0;y13<=0;
            y20<=0;y21<=0;y22<=0;y23<=0;
            win_idx<=0;check_idx<=0;
            win_score<=0;win_x1<=0;win_x2<=0;win_y1<=0;win_y2<=0;
            win_w<=0;win_h<=0;win_area<=0;other_area<=0;inter_area<=0;
            other_w<=0;other_h<=0;inter_w<=0;inter_h<=0;
            mul_acc<=0;mul_shift<=0;mul_bits<=0;mul_count<=0;mul_phase<=0;
            result_valid<=0;result_tile<=0;result_score_q8<=0;
            result_x1<=0;result_y1<=0;result_x2<=0;result_y2<=0;
            frame_done<=0;frame_error<=0;
        end else begin
            result_valid<=0;
            frame_done<=0;
            case(state)
              ST_WAIT: if(frame_start) begin
                  state<=ST_COLLECT;
                  seen_mask<=0;blocked_mask<=0;pending_blocked<=0;
                  frame_error<=0;
              end
              ST_COLLECT: begin
                  if(frame_finish) begin
                      if(cand_valid || seen_mask!=4'b1111 || frame_error) begin
                          frame_error<=1;
                          frame_done<=1;
                          state<=ST_WAIT;
                      end else begin
                          blocked_mask<=0;
                          state<=ST_PICK;
                      end
                  end else if(cand_valid) begin
                      case(cand_tile)
                        2'd0: if(seen_mask[0] || invalid_box) frame_error<=1;
                              else begin seen_mask[0]<=1;det0<=cand_detected;score0<=cand_score_q8;
                                 x10<=cand_x1;y10<=cand_y1;x20<=cand_x2;y20<=cand_y2;end
                        2'd1: if(seen_mask[1] || invalid_box) frame_error<=1;
                              else begin seen_mask[1]<=1;det1<=cand_detected;score1<=cand_score_q8;
                                 x11<=cand_x1;y11<=cand_y1;x21<=cand_x2;y21<=cand_y2;end
                        2'd2: if(seen_mask[2] || invalid_box) frame_error<=1;
                              else begin seen_mask[2]<=1;det2<=cand_detected;score2<=cand_score_q8;
                                 x12<=cand_x1;y12<=cand_y1;x22<=cand_x2;y22<=cand_y2;end
                        2'd3: if(seen_mask[3] || invalid_box) frame_error<=1;
                              else begin seen_mask[3]<=1;det3<=cand_detected;score3<=cand_score_q8;
                                 x13<=cand_x1;y13<=cand_y1;x23<=cand_x2;y23<=cand_y2;end
                      endcase
                  end
              end
              ST_PICK: begin
                  if(best_idx==3'd4) begin
                      frame_done<=1;
                      state<=ST_WAIT;
                  end else begin
                      win_idx<=best_idx[1:0];win_score<=best_score;
                      win_x1<=best_x1;win_x2<=best_x2;
                      win_y1<=best_y1;win_y2<=best_y2;
                      win_w<=best_x2-best_x1+8'd1;
                      win_h<={1'b0,best_y2}-{1'b0,best_y1}+8'd1;
                      pending_blocked<=blocked_mask | (4'b0001 << best_idx[1:0]);
                      check_idx<=0;
                      state<=ST_PREP_WIN;
                  end
              end
              ST_PREP_WIN: begin
                  mul_acc<=0;mul_shift<={8'd0,win_w};mul_bits<=win_h;
                  mul_count<=0;mul_phase<=0;state<=ST_MUL_RUN;
              end
              ST_CHECK_SELECT: begin
                  if(other_seen && other_det && !other_blocked && (check_idx!=win_idx)) begin
                      other_w<=other_x2-other_x1+8'd1;
                      other_h<={1'b0,other_y2}-{1'b0,other_y1}+8'd1;
                      if(ixhi>=ixlo && iyhi>=iylo) begin
                          inter_w<=ixhi-ixlo+8'd1;
                          inter_h<={1'b0,iyhi}-{1'b0,iylo}+8'd1;
                      end else begin
                          inter_w<=0;inter_h<=0;
                      end
                      state<=ST_PREP_OTHER;
                  end else state<=ST_NEXT;
              end
              ST_PREP_OTHER: begin
                  mul_acc<=0;mul_shift<={8'd0,other_w};mul_bits<=other_h;
                  mul_count<=0;mul_phase<=1;state<=ST_MUL_RUN;
              end
              ST_PREP_INTER: begin
                  mul_acc<=0;mul_shift<={8'd0,inter_w};mul_bits<=inter_h;
                  mul_count<=0;mul_phase<=2;state<=ST_MUL_RUN;
              end
              ST_MUL_RUN: begin
                  if(mul_bits[0]) mul_acc<=mul_acc+mul_shift;
                  mul_shift<=mul_shift<<1;
                  mul_bits<=mul_bits>>1;
                  mul_count<=mul_count+3'd1;
                  if(mul_count==3'd7) state<=ST_MUL_CAPTURE;
              end
              ST_MUL_CAPTURE: begin
                  case(mul_phase)
                    2'd0:begin win_area<=mul_acc;state<=ST_CHECK_SELECT;end
                    2'd1:begin other_area<=mul_acc;state<=ST_PREP_INTER;end
                    2'd2:begin inter_area<=mul_acc;state<=ST_TEST;end
                    default:state<=ST_WAIT;
                  endcase
              end
              ST_TEST: begin
                  if(exact_same || ((union_sum!=17'd0) && (twice_inter>=union_sum)))
                      pending_blocked<=pending_blocked | (4'b0001 << check_idx);
                  state<=ST_NEXT;
              end
              ST_NEXT: begin
                  if(check_idx==2'd3) state<=ST_EMIT;
                  else begin check_idx<=check_idx+2'd1;state<=ST_CHECK_SELECT;end
              end
              ST_EMIT: begin
                  blocked_mask<=pending_blocked;
                  result_valid<=1;
                  result_tile<=win_idx;
                  result_score_q8<=win_score;
                  result_x1<=win_x1;result_y1<=win_y1;
                  result_x2<=win_x2;result_y2<=win_y2;
                  state<=ST_PICK;
              end
              default:state<=ST_WAIT;
            endcase
        end
    end
endmodule
