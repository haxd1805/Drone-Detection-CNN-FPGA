`timescale 1ns/1ps
// CAM85 -> C47 hardware scheduler CANDIDATE V1.
// ALL inputs except camera DVP are synchronous to clk.
// Owns tile backpressure, CNN-only re-arm, postproc and NMS timing.
// Does not reset adapter / arbiter / frozen camera frame between tiles.
// This is NEW source; never replace a proven RTL baseline with it.
module uav_cam85_c47_hw_fsm_candidate_v1 #(
    parameter integer RESET_LOW_CYCLES = 8,
    parameter integer RESET_HIGH_CYCLES = 4
)(
    input wire clk,
    input wire rst_n,
    input wire frame_active,
    input wire tile_pixel_valid,
    input wire tile_pixel_ready,  // genuine adapter's final ready (without gating)
    input wire tile_pixel_last,
    input wire [1:0] tile_pixel_id,
    input wire [13:0] tile_pixel_index,
    input wire tile_inference_done_pulse,
    input wire adapter_protocol_fault,
    input wire cnn_busy,
    input wire cnn_done,
    input wire arg_busy,
    input wire arg_done,
    input wire dec_busy,
    input wire dec_done,
    input wire nms_busy,
    input wire nms_done,
    input wire nms_error,
    output wire stream_enable,
    output wire cnn_rst_n,
    output wire arg_start,
    output wire dec_start,
    output wire nms_frame_start,
    output wire nms_cand_valid,
    output wire nms_frame_finish,
    output wire [1:0] tile_id,
    output reg  frame_complete_pulse,
    output reg fault,
    output wire [4:0] debug_state
);
    localparam [4:0]
        S_WAIT_FRAME=5'd0,
        S_NMS_START=5'd1,
        S_STREAM=5'd2,
        S_WAIT_CNN=5'd3,
        S_ARG_START=5'd4,
        S_ARG_WAIT=5'd5,
        S_DEC_START=5'd6,
        S_DEC_WAIT=5'd7,
        S_CAND=5'd8,
        S_RESET_LOW=5'd9,
        S_RESET_HIGH=5'd10,
        S_NMS_FINISH=5'd11,
        S_NMS_WAIT=5'd12,
        S_WAIT_RELEASE=5'd13,
        S_FAULT=5'd14;
    reg [4:0] state;
    reg [1:0] tile_no;
    reg [7:0] reset_count;
    reg final_reset;
    wire last_accept = stream_enable && tile_pixel_valid && tile_pixel_ready && tile_pixel_last;

    assign stream_enable = (state == S_STREAM);
    assign cnn_rst_n = rst_n && (state != S_RESET_LOW);
    assign arg_start = (state == S_ARG_START);
    assign dec_start = (state == S_DEC_START);
    assign nms_frame_start = (state == S_NMS_START);
    assign nms_cand_valid = (state == S_CAND);
    assign nms_frame_finish = (state == S_NMS_FINISH);
    assign tile_id = tile_no;
    assign debug_state = state;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_WAIT_FRAME;
            tile_no <= 2'd0;
            reset_count <= 8'd0;
            final_reset <= 1'b0;
            frame_complete_pulse <= 1'b0;
            fault <= 1'b0;
        end else begin
            frame_complete_pulse <= 1'b0;
            if (adapter_protocol_fault || nms_error) begin
                fault <= 1'b1;
                state <= S_FAULT;
            end else if (!frame_active && state != S_WAIT_FRAME &&
                         state != S_WAIT_RELEASE && state != S_RESET_LOW &&
                         state != S_RESET_HIGH && state != S_FAULT) begin
                fault <= 1'b1;
                state <= S_FAULT;
            end else begin
                case (state)
                    S_WAIT_FRAME: if (frame_active) begin
                        tile_no <= 2'd0;
                        state <= S_NMS_START;
                    end
                    S_NMS_START: state <= S_STREAM;
                    S_STREAM: if (last_accept) begin
                        if (tile_pixel_id != tile_no || tile_pixel_index != 14'd9215) begin
                            fault <= 1'b1;
                            state <= S_FAULT;
                        end else state <= S_WAIT_CNN;
                    end
                    S_WAIT_CNN: if (tile_inference_done_pulse) begin
                        if (cnn_busy || !cnn_done || arg_busy || dec_busy || !nms_busy) begin
                            fault <= 1'b1;
                            state <= S_FAULT;
                        end else state <= S_ARG_START;
                    end
                    S_ARG_START: state <= S_ARG_WAIT;
                    S_ARG_WAIT: if (arg_done && !arg_busy) state <= S_DEC_START;
                    S_DEC_START: state <= S_DEC_WAIT;
                    S_DEC_WAIT: if (dec_done && !dec_busy) state <= S_CAND;
                    S_CAND: begin
                        if (!nms_busy) begin
                            fault <= 1'b1;
                            state <= S_FAULT;
                        end else if (tile_no == 2'd3) begin
                            state <= S_NMS_FINISH;
                        end else begin
                            tile_no <= tile_no + 2'd1;
                            final_reset <= 1'b0;
                            reset_count <= 8'd0;
                            state <= S_RESET_LOW;
                        end
                    end
                    S_RESET_LOW: begin
                        if (reset_count == RESET_LOW_CYCLES - 1) begin
                            reset_count <= 8'd0;
                            state <= S_RESET_HIGH;
                        end else reset_count <= reset_count + 8'd1;
                    end
                    S_RESET_HIGH: begin
                        if (reset_count == RESET_HIGH_CYCLES - 1) begin
                            reset_count <= 8'd0;
                            if (cnn_busy || cnn_done) begin
                                fault <= 1'b1;
                                state <= S_FAULT;
                            end else if (final_reset) begin
                                final_reset <= 1'b0;
                                state <= S_WAIT_FRAME;
                            end else state <= S_STREAM;
                        end else reset_count <= reset_count + 8'd1;
                    end
                    S_NMS_FINISH: state <= S_NMS_WAIT;
                    S_NMS_WAIT: if (nms_done) begin
                        if (nms_error || nms_busy) begin
                            fault <= 1'b1;
                            state <= S_FAULT;
                        end else begin
                            frame_complete_pulse <= 1'b1;
                            state <= S_WAIT_RELEASE;
                        end
                    end
                    S_WAIT_RELEASE: if (!frame_active) begin
                        // The CNN is still in sticky terminal DONE: reset it
                        // only after the camera has actually released frame.
                        final_reset <= 1'b1;
                        reset_count <= 8'd0;
                        state <= S_RESET_LOW;
                    end
                    S_FAULT: state <= S_FAULT;
                    default: begin fault <= 1'b1; state <= S_FAULT; end
                endcase
            end
        end
    end
endmodule
