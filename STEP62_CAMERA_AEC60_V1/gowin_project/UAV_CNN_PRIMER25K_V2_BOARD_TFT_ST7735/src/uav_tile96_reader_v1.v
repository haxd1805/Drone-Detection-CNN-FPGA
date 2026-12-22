`timescale 1ns/1ps
// ===========================================================================
// CAM V8.5 -> CNN 96x96, checkpoint TILE96_BRAM_READER_V1
// Standalone READ-ONLY tile scanner of a FROZEN 160x120 U8 frame.
//
// This module does not instantiate or modify camera BRAM, CNN, or UART.
// Input frame_data contract: one synchronous read cycle:
//   always @(posedge clk) frame_data <= frame_mem[frame_addr];
// The camera V8.5 two-bank read port has this interface (single read owner).
//
// On start in IDLE, latch tile_id (0..3). Ignore start while busy.
// Output each tile as exactly 9216 bytes, U8 row-major with stable valid/data
// under downstream backpressure (pixel_valid && !pixel_ready).
// `done` is a ONE-CLOCK pulse AFTER last pixel is accepted.
// `pixel_last` accompanies the last valid beat, not the done pulse.
//
// Frame must remain stable for full tile transfer. Arbitration with camera
// UART and frame_consumed is explicitly OUTSIDE this standalone module.
// ===========================================================================
module uav_tile96_reader_v1 (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [1:0]  tile_id,
    output reg         busy,
    output reg         done,
    output wire [14:0] frame_addr,
    input  wire [7:0]  frame_data,
    output reg         pixel_valid,
    input  wire        pixel_ready,
    output reg  [7:0]  pixel_data,
    output reg  [13:0] pixel_index,
    output wire        pixel_last,
    output wire [1:0]  pixel_tile_id
);
    localparam [1:0] ST_IDLE    = 2'd0,
                     ST_ADDR    = 2'd1,
                     ST_CAPTURE = 2'd2,
                     ST_SEND    = 2'd3;

    reg [1:0] state;
    reg [1:0] active_tile;
    reg [6:0] tile_x, tile_y;
    wire valid_coord;
    wire [7:0] mapped_x;
    wire [6:0] mapped_y;

    uav_tile96_addr_map_v1 u_map (
        .tile_id(active_tile),
        .tile_x(tile_x), .tile_y(tile_y),
        .pixel_valid(valid_coord),
        .src_x(mapped_x), .src_y(mapped_y),
        .src_addr(frame_addr)
    );

    assign pixel_last    = pixel_valid && (pixel_index == 14'd9215);
    assign pixel_tile_id = active_tile;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= ST_IDLE;
            active_tile <= 2'd0;
            tile_x      <= 7'd0;
            tile_y      <= 7'd0;
            pixel_index <= 14'd0;
            pixel_valid <= 1'b0;
            pixel_data  <= 8'd0;
            busy        <= 1'b0;
            done        <= 1'b0;
        end else begin
            done <= 1'b0;
            case (state)
                ST_IDLE: begin
                    pixel_valid <= 1'b0;
                    if (start) begin
                        active_tile <= tile_id;
                        tile_x      <= 7'd0;
                        tile_y      <= 7'd0;
                        pixel_index <= 14'd0;
                        busy        <= 1'b1;
                        state       <= ST_ADDR;
                    end
                end
                // Address has been stable throughout ST_ADDR; the external
                // synchronous BRAM samples frame_addr at THIS rising edge.
                ST_ADDR: begin
                    state <= ST_CAPTURE;
                end
                // One clock after ST_ADDR, frame_data is valid. Store it in
                // the output register (required for ready/valid backpressure).
                ST_CAPTURE: begin
                    pixel_data  <= frame_data;
                    pixel_valid <= 1'b1;
                    state       <= ST_SEND;
                end
                ST_SEND: begin
                    if (pixel_valid && pixel_ready) begin
                        pixel_valid <= 1'b0;
                        if (pixel_index == 14'd9215) begin
                            busy  <= 1'b0;
                            done  <= 1'b1;
                            state <= ST_IDLE;
                        end else begin
                            pixel_index <= pixel_index + 14'd1;
                            if (tile_x == 7'd95) begin
                                tile_x <= 7'd0;
                                tile_y <= tile_y + 7'd1;
                            end else begin
                                tile_x <= tile_x + 7'd1;
                            end
                            state <= ST_ADDR;
                        end
                    end
                end
                default: begin
                    state       <= ST_IDLE;
                    busy        <= 1'b0;
                    pixel_valid <= 1'b0;
                end
            endcase
        end
    end
endmodule
