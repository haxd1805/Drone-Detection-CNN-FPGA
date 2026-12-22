`timescale 1ns/1ps
// C47 BBOX decoder contract-0.5 candidate V1.1; separate copy, original unmodified.
// Frozen C38/C42 signed S8 per-channel scales. Five distinct 256x8 synchronous LUTs.
// Threshold Q8=128 implements original C37/C48 evaluation confidence>=0.5 (obj S8>=0).
// Inputs are the best candidate from cnn_head_argmax_v1 (already separately PASS).
// Output bbox is VALID ONLY when detected=1; zeros otherwise.
// 4 tiles (160x120): 0=(0,0), 1=(64,0), 2=(0,24), 3=(64,24).
// IMPORTANT: Run simulation from src/preprocess and generate LUTs first.
// DO NOT add to Gowin until this version passes independent RTL tests,
// training-scale provenance and resource/timing integration checks.
module uav_c47_bbox_decoder_contract05_v1_1 #(
    parameter [7:0] SCORE_THRESHOLD_Q8 = 8'd128
)(
    input wire clk,
    input wire rst_n,
    input wire start,
    input wire [1:0] tile_id,
    input wire [4:0] best_x,
    input wire [4:0] best_y,
    input wire signed [7:0] best_obj,
    input wire signed [7:0] best_tx,
    input wire signed [7:0] best_ty,
    input wire signed [7:0] best_tw,
    input wire signed [7:0] best_th,
    output reg busy,
    output reg done,
    output reg detected,
    output reg [7:0] score_q8,
    output reg [6:0] box_x1,
    output reg [6:0] box_y1,
    output reg [6:0] box_x2,
    output reg [6:0] box_y2,
    output reg [7:0] frame_x1,
    output reg [6:0] frame_y1,
    output reg [7:0] frame_x2,
    output reg [6:0] frame_y2
);
    // Two additional cycles isolate the arithmetic, clip and frame-offset paths.
    localparam [2:0] S_IDLE=3'd0, S_READ=3'd1,
                     S_NUM=3'd2, S_CLIP=3'd3, S_FRAME=3'd4, S_DONE=3'd5;
    reg [2:0] state;
    reg [1:0] tid_q;
    reg [4:0] gx_q, gy_q;
    reg [7:0] obj_q, tx_q, ty_q, tw_q, th_q;
    reg [7:0] lut_obj [0:255];
    reg [7:0] lut_tx  [0:255];
    reg [7:0] lut_ty  [0:255];
    reg [7:0] lut_tw  [0:255];
    reg [7:0] lut_th  [0:255];
    reg [7:0] q_obj, q_tx, q_ty, q_tw, q_th;
    integer x1_num, y1_num, x2_num, y2_num;
    reg [6:0] calc_x1, calc_y1, calc_x2, calc_y2;

    initial begin
        $readmemh("lut/sigmoid_obj.hex", lut_obj);
        $readmemh("lut/sigmoid_tx.hex", lut_tx);
        $readmemh("lut/sigmoid_ty.hex", lut_ty);
        $readmemh("lut/sigmoid_tw.hex", lut_tw);
        $readmemh("lut/sigmoid_th.hex", lut_th);
    end

    // Synchronous ROM read. q_* is captured at the edge in S_READ.
    always @(posedge clk) begin
        if (state == S_READ) begin
            q_obj <= lut_obj[obj_q];
            q_tx  <= lut_tx[tx_q];
            q_ty  <= lut_ty[ty_q];
            q_tw  <= lut_tw[tw_q];
            q_th  <= lut_th[th_q];
        end
    end

    function [6:0] clip_round_pixel;
        input integer numerator;
        integer rounded;
        begin
            if (numerator <= 0)
                clip_round_pixel = 7'd0;
            else if (numerator >= 95*255)
                clip_round_pixel = 7'd95;
            else begin
                rounded = (numerator+127)/255;
                if (rounded<0) clip_round_pixel=7'd0;
                else if (rounded>95) clip_round_pixel=7'd95;
                else clip_round_pixel=rounded[6:0];
            end
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state<=S_IDLE; busy<=1'b0; done<=1'b0; detected<=1'b0;
            score_q8<=0; tid_q<=0; gx_q<=0; gy_q<=0;
            obj_q<=0; tx_q<=0; ty_q<=0; tw_q<=0; th_q<=0;
            box_x1<=0; box_y1<=0; box_x2<=0; box_y2<=0;
            frame_x1<=0; frame_y1<=0; frame_x2<=0; frame_y2<=0;
        end else begin
            done<=1'b0;
            case (state)
                S_IDLE: begin
                    busy<=1'b0;
                    if (start) begin
                        tid_q<=tile_id; gx_q<=best_x; gy_q<=best_y;
                        obj_q<=best_obj; tx_q<=best_tx; ty_q<=best_ty;
                        tw_q<=best_tw; th_q<=best_th;
                        detected<=1'b0; score_q8<=0;
                        box_x1<=0; box_y1<=0; box_x2<=0; box_y2<=0;
                        frame_x1<=0; frame_y1<=0; frame_x2<=0; frame_y2<=0;
                        busy<=1'b1;
                        state<=S_READ;
                    end
                end
                S_READ: begin
                    state<=S_NUM;
                end
                // Stage 1: integer numerators only; registered before division.
                S_NUM: begin
                    score_q8<=q_obj;
                    detected<=(q_obj >= SCORE_THRESHOLD_Q8);
                    if (q_obj >= SCORE_THRESHOLD_Q8) begin
                        // IDENTICAL integer formula to the frozen V6 decoder.
                        x1_num <= (4*$signed({1'b0,gx_q})*255)
                            +4*$signed({1'b0,q_tx})-48*$signed({1'b0,q_tw});
                        x2_num <= (4*$signed({1'b0,gx_q})*255)
                            +4*$signed({1'b0,q_tx})+48*$signed({1'b0,q_tw});
                        y1_num <= (4*$signed({1'b0,gy_q})*255)
                            +4*$signed({1'b0,q_ty})-48*$signed({1'b0,q_th});
                        y2_num <= (4*$signed({1'b0,gy_q})*255)
                            +4*$signed({1'b0,q_ty})+48*$signed({1'b0,q_th});
                    end
                    state<=S_CLIP;
                end
                // Stage 2: same rounding/clipping function; now drives 7-bit regs.
                S_CLIP: begin
                    if (q_obj >= SCORE_THRESHOLD_Q8) begin
                        calc_x1<=clip_round_pixel(x1_num);
                        calc_x2<=clip_round_pixel(x2_num);
                        calc_y1<=clip_round_pixel(y1_num);
                        calc_y2<=clip_round_pixel(y2_num);
                    end
                    state<=S_FRAME;
                end
                // Stage 3: same tile offset and both coordinate interfaces.
                S_FRAME: begin
                    if (q_obj >= SCORE_THRESHOLD_Q8) begin
                        box_x1<=calc_x1; box_y1<=calc_y1;
                        box_x2<=calc_x2; box_y2<=calc_y2;
                        frame_x1<={1'b0,calc_x1}+(tid_q[0]?8'd64:8'd0);
                        frame_x2<={1'b0,calc_x2}+(tid_q[0]?8'd64:8'd0);
                        frame_y1<=calc_y1+(tid_q[1]?7'd24:7'd0);
                        frame_y2<=calc_y2+(tid_q[1]?7'd24:7'd0);
                    end
                    state<=S_DONE;
                end
                S_DONE: begin
                    busy<=1'b0;
                    done<=1'b1;
                    state<=S_IDLE;
                end
                default: begin
                    state<=S_IDLE; busy<=1'b0;
                end
            endcase
        end
    end
endmodule
