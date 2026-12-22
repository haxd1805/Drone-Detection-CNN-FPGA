`timescale 1ns/1ps
// CAM V8.5 -> CNN U8 96x96: 4 fixed crops from 160x120 (no resampling).
// Standalone COMBINATIONAL address mapper; does not modify camera RTL.
// Tile order: 0=(0,0), 1=(64,0), 2=(0,24), 3=(64,24).
// Local tile_x/y range 0..95. Pixel bytes are U8, row-major y*96+x.
// Frame src_addr is 0..19199 for a full 160x120 row-major source.
// Producer must handle registered RAM read latency separately in integration.
module uav_tile96_addr_map_v1 (
    input  wire [1:0]  tile_id,
    input  wire [6:0]  tile_x,
    input  wire [6:0]  tile_y,
    output wire        pixel_valid,
    output wire [7:0]  src_x,
    output wire [6:0]  src_y,
    output wire [14:0] src_addr
);
    wire [7:0] x_offset = tile_id[0] ? 8'd64 : 8'd0;
    wire [6:0] y_offset = tile_id[1] ? 7'd24 : 7'd0;
    assign pixel_valid = (tile_x < 7'd96) && (tile_y < 7'd96);
    assign src_x = {1'b0, tile_x} + x_offset;
    assign src_y = tile_y + y_offset;
    // Multiply by 160 = (128 + 32) using only shifts/adds; 15-bit safe.
    wire [14:0] y_extend = {8'd0, src_y};
    wire [14:0] row_base = (y_extend << 7) + (y_extend << 5);
    assign src_addr = pixel_valid ? (row_base + {7'd0, src_x}) : 15'd0;
endmodule
