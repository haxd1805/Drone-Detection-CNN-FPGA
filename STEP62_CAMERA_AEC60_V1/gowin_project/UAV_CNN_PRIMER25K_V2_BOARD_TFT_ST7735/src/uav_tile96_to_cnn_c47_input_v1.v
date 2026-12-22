`timescale 1ns/1ps
// CHECKPOINT TILE96_TO_CNN_C47_INPUT_V1
// Connects a 96x96 U8 tile stream directly to CNN C47's EXISTING in_we /
// in_addr / in_data port. Does not instantiate an extra tile RAM.
// Contract: all interfaces synchronous to clk; each tile is 9216 bytes,
// row-major, pixel_index=0..9215, tile_id in ascending order 0..3.
// start is pulsed ONLY after the last pixel has been written. Wait for
// the CNN's busy assertion and subsequent done before allowing next tile.
// frame_active is camera_frame_ready, which must stay high until final CNN
// inference finishes; use the companion ACK guard on the camera ACK path.
// This only validates the INPUT interface, not C47's arithmetic or output.
module uav_tile96_to_cnn_c47_input_v1 (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        frame_active,
    input  wire        tile_pixel_valid,
    output wire        tile_pixel_ready,
    input  wire [1:0]  tile_pixel_id,
    input  wire [13:0] tile_pixel_index,
    input  wire [7:0]  tile_pixel_data,
    input  wire        tile_pixel_last,
    output wire        cnn_in_we,
    output wire [13:0] cnn_in_addr,
    output wire [7:0]  cnn_in_data,
    output reg         cnn_start,
    input  wire        cnn_busy,
    input  wire        cnn_done,
    output reg         tile_inference_done_pulse,
    output reg         frame_inference_done_pulse,
    output reg         protocol_fault,
    output wire [1:0]  active_tile,
    output wire [2:0]  debug_state
);
    localparam [2:0] ST_WAIT_FRAME  = 3'd0,
                     ST_LOAD        = 3'd1,
                     ST_START       = 3'd2,
                     ST_WAIT_BUSY   = 3'd3,
                     ST_WAIT_DONE   = 3'd4,
                     ST_WAIT_RELEASE= 3'd5,
                     ST_FAULT       = 3'd6;
    reg [2:0] state;
    reg [1:0] tile_no;
    reg [13:0] next_index;
    wire transfer = tile_pixel_valid && tile_pixel_ready;
    wire beat_matches = (tile_pixel_id == tile_no) &&
                        (tile_pixel_index == next_index) &&
                        (tile_pixel_last == (next_index == 14'd9215));

    assign tile_pixel_ready = (state == ST_LOAD) && frame_active &&
                              !cnn_busy && !protocol_fault;
    assign cnn_in_we   = transfer && beat_matches;
    assign cnn_in_addr = tile_pixel_index;
    assign cnn_in_data = tile_pixel_data;
    assign active_tile = tile_no;
    assign debug_state = state;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= ST_WAIT_FRAME;
            tile_no <= 2'd0;
            next_index <= 14'd0;
            cnn_start <= 1'b0;
            tile_inference_done_pulse <= 1'b0;
            frame_inference_done_pulse <= 1'b0;
            protocol_fault <= 1'b0;
        end else begin
            cnn_start <= 1'b0;
            tile_inference_done_pulse <= 1'b0;
            frame_inference_done_pulse <= 1'b0;
            case (state)
                ST_WAIT_FRAME: begin
                    if (frame_active) begin
                        tile_no <= 2'd0;
                        next_index <= 14'd0;
                        protocol_fault <= 1'b0;
                        state <= ST_LOAD;
                    end
                end
                ST_LOAD: begin
                    // Unexpected frame release is fatal for this checkpoint.
                    if (!frame_active) begin
                        protocol_fault <= 1'b1;
                        state <= ST_FAULT;
                    end else if (transfer) begin
                        if (!beat_matches) begin
                            protocol_fault <= 1'b1;
                            state <= ST_FAULT;
                        end else if (next_index == 14'd9215) begin
                            state <= ST_START;
                        end else begin
                            next_index <= next_index + 14'd1;
                        end
                    end
                end
                ST_START: begin
                    if (!frame_active) begin
                        protocol_fault <= 1'b1;
                        state <= ST_FAULT;
                    end else if (!cnn_busy) begin
                        // Last in_we was accepted on a PRIOR clock edge.
                        cnn_start <= 1'b1;
                        state <= ST_WAIT_BUSY;
                    end
                end
                ST_WAIT_BUSY: begin
                    if (!frame_active) begin
                        protocol_fault <= 1'b1;
                        state <= ST_FAULT;
                    end else if (cnn_busy) begin
                        state <= ST_WAIT_DONE;
                    end
                end
                ST_WAIT_DONE: begin
                    if (!frame_active) begin
                        protocol_fault <= 1'b1;
                        state <= ST_FAULT;
                    end else if (cnn_done) begin
                        tile_inference_done_pulse <= 1'b1;
                        if (tile_no == 2'd3) begin
                            frame_inference_done_pulse <= 1'b1;
                            state <= ST_WAIT_RELEASE;
                        end else begin
                            tile_no <= tile_no + 2'd1;
                            next_index <= 14'd0;
                            state <= ST_LOAD;
                        end
                    end
                end
                ST_WAIT_RELEASE: begin
                    if (!frame_active)
                        state <= ST_WAIT_FRAME;
                end
                ST_FAULT: begin
                    // Do not write to CNN on a protocol violation.
                    // Recovery only through reset (safer than misaligned tiles).
                    state <= ST_FAULT;
                end
                default: state <= ST_FAULT;
            endcase
        end
    end
endmodule
