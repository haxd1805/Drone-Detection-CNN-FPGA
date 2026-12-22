`timescale 1ns/1ps
// ============================================================================
// V8.5 EXPERIMENTAL - OV5640 VGA YUV422 -> 160x120 grayscale box-filter 4x4.
//
// Pin/module interface IDENTICAL to ov5640_gray_capture_banked_v2 (V8.2/V8.4).
// This file defines module ov5640_gray_capture_banked_v2 intentionally:
// REMOVE older definitions from Gowin Sources before adding this file.
//
// Input contract, validated by V8.2/V8.3:
//   * VGA 640x480, 1280 DVP bytes per HREF-active line.
//   * Y is byte 0 of each 2-byte Y/chroma pair (YUYV).
// Output: 160x120 = 19,200 Y bytes, full VGA field of view, no ROI/zoom.
//   out(x,y) = (sum_{r=0..3,c=0..3} Y(4*y+r,4*x+c) + 8) >> 4
//   (rounded 4x4 mean; bounded 0..255).
//
// Hardware: one 160x12 vertical partial-sum RAM (PCLK domain) and two
// 9600x8 image banks (PCLK write / SYS_CLK registered read, V8.2 layout).
// One 4-pixel horizontal sum uses 8 DVP byte clocks. Intermediate partial
// sums for rows 0,1,2 are kept per output column. Row 3 writes final mean.
// Data is NOT read by SYS_CLK until the whole frame is frozen in C_HOLD.
// IMPORTANT: unverified on real FPGA; run Gowin synthesis/P&R and test UART.
// ============================================================================
module ov5640_gray_capture_banked_v2 #(
    parameter integer WARMUP_VALID_FRAMES = 60
) (
    input  wire        sys_clk,
    input  wire        rst_n,
    input  wire        enable,
    input  wire        cam_pclk,
    input  wire        cam_vsync,
    input  wire        cam_href,
    input  wire [7:0]  cam_data,
    input  wire [14:0] read_addr,
    output wire [7:0]  read_data,
    output reg         frame_ready,
    input  wire        frame_consumed
);
    localparam [1:0] C_WAIT = 2'd0,
                     C_ACTIVE = 2'd1,
                     C_HOLD = 2'd2;

    reg [1:0] c_state;
    reg vs_d, href_d;
    // Skip only validated complete VGA frames; retain the following frame.
    reg [7:0] warmup_valid_count;
    localparam [7:0] WARMUP_LIMIT = WARMUP_VALID_FRAMES;
    reg [15:0] line_no, byte_no;
    reg [14:0] sample_count;
    reg geometry_ok;
    reg request_toggle;
    (* ASYNC_REG = "TRUE" *) reg [1:0] enable_sync;
    (* ASYNC_REG = "TRUE" *) reg [1:0] ack_sync;
    reg ack_toggle;

    wire vs_rise = cam_vsync && !vs_d;
    wire href_fall = href_d && !cam_href;

    // A DVP pixel is Y, C, Y, C, ...; 4 pixels = 8 bytes.
    // Byte indexes 0/2/4/6 provide four Y samples in each group.
    wire active_byte = (c_state == C_ACTIVE) && !cam_vsync && cam_href
                    && (line_no < 16'd480) && (byte_no < 16'd1280);
    wire y_byte = active_byte && !byte_no[0];
    wire [7:0] out_col = byte_no[10:3];   // 0..159
    wire [6:0] out_row = line_no[8:2];    // 0..119
    wire is_last_y_of_four = y_byte && (byte_no[2:0] == 3'b110);

    // Horizontal sum of first 3 Y values (0,2,4). At position 6, append
    // fourth Y (current cam_data). Maximum = 4*255 = 1020 (10 bits).
    reg [9:0] horizontal_sum;
    wire [11:0] four_y_sum = {2'b00,horizontal_sum} + {4'b0000,cam_data};

    // Partial vertical sums: for each output column, accumulate 4-pixel
    // horizontal sums from the first 3 VGA rows of a 4-row group.
    // Maximum partial = 3*4*255 = 3060 (fits 12 bits).
    // Read at byte position 0; data is registered and stable before byte 6.
    // On row 0, overwrite all 160 entries; no RAM reset required.
    reg [11:0] vertical_sum [0:159];
    reg [11:0] vertical_prev_q;
    wire [11:0] full_sum = vertical_prev_q + four_y_sum;
    wire [11:0] full_rounded = full_sum + 12'd8;  // max 4088
    wire [7:0] filtered_y = full_rounded[11:4];

    // Two V8.2-compatible image banks, 9600 x 8 each. Index is
    // out_row*80 + floor(out_col/2), range 0..9599.
    wire [13:0] bank_write_addr =
        ({7'd0,out_row} << 6) +
        ({7'd0,out_row} << 4) +
        {7'd0,byte_no[10:4]};

    // Registered final-pixel write, one camera clock after Y position 6.
    // That clock is the following chroma byte, so it exists before HREF falls.
    reg        write_pending;
    reg        pending_bank;
    reg [13:0] pending_addr;
    reg [7:0]  pending_y;
    reg [7:0] image_even [0:9599];
    reg [7:0] image_odd  [0:9599];
    always @(posedge cam_pclk) begin
        if (write_pending) begin
            if (!pending_bank) image_even[pending_addr] <= pending_y;
            else               image_odd [pending_addr] <= pending_y;
        end
    end

    // Same synchronous SYS_CLK read interface as verified V8.2 module.
    reg [7:0] read_even_q, read_odd_q;
    reg       read_bank_q;
    always @(posedge sys_clk) begin
        read_even_q <= image_even[read_addr[14:1]];
        read_odd_q  <= image_odd [read_addr[14:1]];
        read_bank_q <= read_addr[0];
    end
    assign read_data = read_bank_q ? read_odd_q : read_even_q;

    always @(posedge cam_pclk or negedge rst_n) begin
        if (!rst_n) begin
            c_state        <= C_WAIT;
            vs_d           <= 1'b0;
            href_d         <= 1'b0;
            line_no        <= 16'd0;
            byte_no        <= 16'd0;
            sample_count   <= 15'd0;
            geometry_ok    <= 1'b1;
            request_toggle <= 1'b0;
            warmup_valid_count <= 8'd0;
            enable_sync    <= 2'b00;
            ack_sync       <= 2'b00;
            horizontal_sum <= 10'd0;
            vertical_prev_q <= 12'd0;
            write_pending  <= 1'b0;
            pending_bank   <= 1'b0;
            pending_addr   <= 14'd0;
            pending_y      <= 8'd0;
        end else begin
            vs_d <= cam_vsync;
            href_d <= cam_href;
            enable_sync <= {enable_sync[0],enable};
            ack_sync <= {ack_sync[0],ack_toggle};
            write_pending <= 1'b0;  // pulse high only for final row in group

            // Keep a synchronous-read partial-sum RAM (same PCLK domain).
            if (y_byte && (byte_no[2:0] == 3'b000))
                vertical_prev_q <= vertical_sum[out_col];

            if (y_byte) begin
                case (byte_no[2:0])
                    3'b000: horizontal_sum <= {2'b00,cam_data};
                    3'b010: horizontal_sum <= horizontal_sum + {2'b00,cam_data};
                    3'b100: horizontal_sum <= horizontal_sum + {2'b00,cam_data};
                    default: ;  // position 6 uses the completed 3-pixel sum
                endcase
            end

            // The first 3 VGA lines fill/update vertical partial sums;
            // the fourth creates the output grayscale pixel.
            if (is_last_y_of_four) begin
                if (line_no[1:0] == 2'b00) begin
                    vertical_sum[out_col] <= four_y_sum;
                end else if (line_no[1:0] != 2'b11) begin
                    vertical_sum[out_col] <= full_sum;
                end else begin
                    pending_bank <= byte_no[3];
                    pending_addr <= bank_write_addr;
                    pending_y <= filtered_y;
                    write_pending <= 1'b1;
                end
            end

            case (c_state)
                C_WAIT: if (enable_sync[1] && vs_rise) begin
                    line_no      <= 16'd0;
                    byte_no      <= 16'd0;
                    sample_count <= 15'd0;
                    geometry_ok  <= 1'b1;
                    c_state     <= C_ACTIVE;
                end
                C_ACTIVE: begin
                    if (vs_rise) begin
                        // Publish only a fully validated 640x480 input and
                        // the expected 160x120 output count.
                        if (geometry_ok && (line_no == 16'd480) &&
                            (sample_count == 15'd19200)) begin
                            if (warmup_valid_count < WARMUP_LIMIT) begin
                                warmup_valid_count <= warmup_valid_count + 8'd1;
                                line_no      <= 16'd0;
                                byte_no      <= 16'd0;
                                sample_count <= 15'd0;
                                geometry_ok  <= 1'b1;
                                c_state     <= C_ACTIVE;
                            end else begin
                                request_toggle <= ~request_toggle;
                                c_state <= C_HOLD;
                            end
                        end else begin
                            c_state <= C_WAIT;
                        end
                    end else if (href_fall) begin
                        if (byte_no != 16'd1280)
                            geometry_ok <= 1'b0;
                        if (line_no < 16'hFFFF)
                            line_no <= line_no + 16'd1;
                        byte_no <= 16'd0;
                    end else if (cam_href && !cam_vsync) begin
                        if (byte_no != 16'hFFFF)
                            byte_no <= byte_no + 16'd1;
                        if (is_last_y_of_four && (line_no[1:0] == 2'b11) &&
                            (sample_count != 15'h7FFF))
                            sample_count <= sample_count + 15'd1;
                    end
                end
                C_HOLD: if (ack_sync[1] == request_toggle)
                    c_state <= C_WAIT;
                default: c_state <= C_WAIT;
            endcase
        end
    end

    // CDC: frame completed toggle in PCLK -> SYS_CLK. Reader freezes image
    // until frame_consumed toggles ACK in SYS_CLK -> PCLK.
    (* ASYNC_REG = "TRUE" *) reg [1:0] req_sync;
    reg req_seen;
    always @(posedge sys_clk or negedge rst_n) begin
        if (!rst_n) begin
            req_sync       <= 2'b00;
            req_seen       <= 1'b0;
            ack_toggle     <= 1'b0;
            frame_ready    <= 1'b0;
        end else begin
            req_sync <= {req_sync[0],request_toggle};
            if (req_sync[1] != req_seen) begin
                req_seen <= req_sync[1];
                frame_ready <= 1'b1;
            end
            if (frame_consumed && frame_ready) begin
                ack_toggle <= ~ack_toggle;
                frame_ready <= 1'b0;
            end
        end
    end
endmodule
