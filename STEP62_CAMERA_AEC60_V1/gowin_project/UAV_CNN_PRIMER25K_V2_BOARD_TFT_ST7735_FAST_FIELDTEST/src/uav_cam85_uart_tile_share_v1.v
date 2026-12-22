`timescale 1ns/1ps
// ===========================================================================
// CHECKPOINT CAM85_UART_TILE_SHARE_V1 -- standalone frame coordinator.
// Camera V8.5 RAM has ONE synchronous SYS_CLK read address/data interface.
// Serve existing debug UART BINARY FRAME FIRST, then four 96x96 tile scans.
// The camera frame stays frozen until BOTH consumers finish; only then ACK.
//
// IMPORTANT connection contract:
// - uart_frame_done: ONE SYS_CLK pulse from existing top's UART completion
//   (its old preview_consumed signal), NOT connected directly to camera.
// - uart_frame_available: replaces existing UART preview_ready TEST signal.
// - frame_consumed: coordinator's ONLY ACK into camera capture module.
// - uart_read_addr/data: old UART preview_rd_addr/data signals.
// - tile_pixel_valid/ready: independent CNN staging interface; tile_id+index.
// - The camera's BRAM data is registered 1 SYS_CLK after address; reader has
//   explicit address/capture stages. DO NOT add an extra pipeline here.
// - UART_FIRST=0 skips binary UART entirely (only after changing top policy).
//   Use UART_FIRST=1 (default) when validating with the existing UART top.
// - This is NOT a dual-reader RAM and must NEVER grant both clients at once.
// ===========================================================================
module uav_cam85_uart_tile_share_v1 #(
    parameter integer UART_FIRST = 1
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        camera_frame_ready,
    output reg         camera_frame_consumed,
    output wire [14:0] camera_read_addr,
    input  wire [7:0]  camera_read_data,

    input  wire [14:0] uart_read_addr,
    output wire [7:0]  uart_read_data,
    output wire        uart_frame_available,
    input  wire        uart_frame_done,

    output wire        tile_pixel_valid,
    input  wire        tile_pixel_ready,
    output wire [7:0]  tile_pixel_data,
    output wire [13:0] tile_pixel_index,
    output wire [1:0]  tile_pixel_id,
    output wire        tile_pixel_last,
    output wire        tile_reader_busy,
    output wire        tile_reader_done,
    output reg         all_tiles_done_pulse,
    output wire [2:0]  debug_state
);
    localparam [2:0] ST_WAIT       = 3'd0,
                     ST_UART       = 3'd1,
                     ST_TILE_START = 3'd2,
                     ST_TILE_WAIT  = 3'd3,
                     ST_ACK        = 3'd4,
                     ST_RELEASE    = 3'd5;

    reg [2:0] state;
    reg [1:0] tile_id;
    reg tile_start;
    wire [14:0] tile_read_addr;
    wire [7:0] tile_read_data = camera_read_data;

    // No outstanding RAM transaction crosses the UART -> tile handoff:
    // UART asserts done only AFTER transmitting its last byte; the tile
    // reader inserts ST_ADDR and ST_CAPTURE before exposing any pixel.
    wire tile_owns_ram = (state == ST_TILE_START) ||
                         (state == ST_TILE_WAIT);
    assign camera_read_addr = tile_owns_ram ? tile_read_addr : uart_read_addr;
    assign uart_read_data = camera_read_data;
    assign uart_frame_available = (state == ST_UART) && camera_frame_ready;
    assign debug_state = state;

    uav_tile96_reader_v1 u_tile_reader (
        .clk(clk), .rst_n(rst_n), .start(tile_start), .tile_id(tile_id),
        .busy(tile_reader_busy), .done(tile_reader_done),
        .frame_addr(tile_read_addr), .frame_data(tile_read_data),
        .pixel_valid(tile_pixel_valid), .pixel_ready(tile_pixel_ready),
        .pixel_data(tile_pixel_data), .pixel_index(tile_pixel_index),
        .pixel_last(tile_pixel_last), .pixel_tile_id(tile_pixel_id)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= ST_WAIT;
            tile_id <= 2'd0;
            tile_start <= 1'b0;
            camera_frame_consumed <= 1'b0;
            all_tiles_done_pulse <= 1'b0;
        end else begin
            tile_start <= 1'b0;
            camera_frame_consumed <= 1'b0;
            all_tiles_done_pulse <= 1'b0;
            case (state)
                ST_WAIT: if (camera_frame_ready) begin
                    tile_id <= 2'd0;
                    if (UART_FIRST != 0)
                        state <= ST_UART;
                    else
                        state <= ST_TILE_START;
                end
                ST_UART: begin
                    // Treat pulse as ownership release by UART, not frame ACK.
                    if (uart_frame_done)
                        state <= ST_TILE_START;
                end
                ST_TILE_START: begin
                    // Reader must be idle (it is done between tile requests).
                    if (!tile_reader_busy) begin
                        tile_start <= 1'b1;
                        state <= ST_TILE_WAIT;
                    end
                end
                ST_TILE_WAIT: begin
                    if (tile_reader_done) begin
                        if (tile_id == 2'd3) begin
                            state <= ST_ACK;
                            all_tiles_done_pulse <= 1'b1;
                        end else begin
                            tile_id <= tile_id + 2'd1;
                            state <= ST_TILE_START;
                        end
                    end
                end
                ST_ACK: begin
                    // Pulse once and WAIT for camera_frame_ready to go LOW.
                    camera_frame_consumed <= 1'b1;
                    state <= ST_RELEASE;
                end
                ST_RELEASE: begin
                    if (!camera_frame_ready)
                        state <= ST_WAIT;
                end
                default: state <= ST_WAIT;
            endcase
        end
    end
endmodule
