`timescale 1ns/1ps
// =============================================================================
// ST7735 1.8" SPI TFT Display Controller (160x128 Landscape) for STEP62 UAV CNN
// -----------------------------------------------------------------------------
// - Reads 160x120 8-bit grayscale image directly from frozen camera BSRAM
//   (via snapshot_read_addr / snapshot_read_data, 0 extra BSRAM required).
// - Converts 8-bit grayscale G[7:0] -> 16-bit RGB565 {G[7:3], G[7:2], G[7:3]}.
// - Overlays 2-pixel thick Bounding Boxes from retained NMS detections:
//     * Primary box (highest score): Bright Green (16'h07E0)
//     * Secondary boxes (if count > 1): Bright Magenta (16'hF81F)
// - Renders an 8-pixel status/score bar at the bottom (rows y = 120..127).
// - Uses 4-wire SPI Mode 0 at 12.5 MHz (sys_clk / 4 @ 50 MHz) for reliable
//   operation over standard jumper wires on Tang Primer 25K Dock.
// =============================================================================
module tft_st7735_cam_bbox_v1 #(
    parameter integer CLK_HZ      = 50000000,
    parameter integer SPI_HALF_DIV = 2,       // 2 sys_clk ticks per half-SCK -> 12.5 MHz SPI
    parameter integer RST_LOW_MS  = 20,
    parameter integer RST_WAIT_MS = 120,
    parameter integer CMD_WAIT_MS = 150,
    parameter [7:0]   MADCTL_VAL  = 8'h60,    // 8'h60 or 8'hA0 for 160x128 Landscape
    parameter [7:0]   X_OFFSET    = 8'd0,     // Set to 8'd1 or 8'd2 if panel has margin shift
    parameter [7:0]   Y_OFFSET    = 8'd0
) (
    input  wire        clk,
    input  wire        rst_n,

    // Frame trigger & handshake (pulsed after CNN + NMS completes on current frame)
    input  wire        frame_start,
    output reg         frame_busy,
    output reg         frame_done,
    output reg         init_done,

    // Camera BSRAM synchronous read port (0..19199 = 160x120)
    output reg  [14:0] read_addr,
    input  wire [7:0]  read_data,

    // System status & retained NMS detections for the current frame
    input  wire        camera_ready,
    input  wire        fault,
    input  wire        detected,
    input  wire [2:0]  det_count,
    input  wire [7:0]  det_score,
    input  wire [7:0]  box0_x1,
    input  wire [7:0]  box0_y1,
    input  wire [7:0]  box0_x2,
    input  wire [7:0]  box0_y2,
    input  wire [7:0]  box1_x1,
    input  wire [7:0]  box1_y1,
    input  wire [7:0]  box1_x2,
    input  wire [7:0]  box1_y2,

    // 8-pin ST7735 SPI interface (VCC->3.3V, GND->GND, LED->3.3V)
    output reg         tft_cs_n,
    output reg         tft_rst_n,
    output reg         tft_ao,      // Data/Command (A0 / DC): 0 = Command, 1 = Data
    output reg         tft_sda,     // SPI MOSI (SDA)
    output reg         tft_sck      // SPI Clock (SCK)
);
    localparam integer CYCLES_PER_MS = (CLK_HZ / 1000 > 0) ? (CLK_HZ / 1000) : 1;
    localparam integer RST_LOW_CYC   = (RST_LOW_MS  * CYCLES_PER_MS > 0) ? (RST_LOW_MS  * CYCLES_PER_MS) : 10;
    localparam integer RST_WAIT_CYC  = (RST_WAIT_MS * CYCLES_PER_MS > 0) ? (RST_WAIT_MS * CYCLES_PER_MS) : 20;
    localparam integer CMD_WAIT_CYC  = (CMD_WAIT_MS * CYCLES_PER_MS > 0) ? (CMD_WAIT_MS * CYCLES_PER_MS) : 20;

    localparam integer SCREEN_W = 160;
    localparam integer SCREEN_H = 128;
    localparam integer IMG_H    = 120;

    localparam integer INIT_END_EXT  = 41;
    localparam integer WIN_START_EXT = 42;
    localparam integer WIN_END_EXT   = 52;

    reg [5:0] rom_idx;
    reg [8:0] rom_word;
    wire [7:0] x_end = X_OFFSET + 8'd159;
    wire [7:0] y_end = Y_OFFSET + 8'd127;

    always @* begin
        case (rom_idx)
            // Software reset & Sleep Out
            6'd0:  rom_word = {1'b0, 8'h01}; // SWRESET (wait after)
            6'd1:  rom_word = {1'b0, 8'h11}; // SLPOUT  (wait after)
            // Frame Rate Control
            6'd2:  rom_word = {1'b0, 8'hB1}; // FRMCTR1
            6'd3:  rom_word = {1'b1, 8'h01};
            6'd4:  rom_word = {1'b1, 8'h2C};
            6'd5:  rom_word = {1'b1, 8'h2D};
            6'd6:  rom_word = {1'b0, 8'hB2}; // FRMCTR2
            6'd7:  rom_word = {1'b1, 8'h01};
            6'd8:  rom_word = {1'b1, 8'h2C};
            6'd9:  rom_word = {1'b1, 8'h2D};
            6'd10: rom_word = {1'b0, 8'hB3}; // FRMCTR3
            6'd11: rom_word = {1'b1, 8'h01};
            6'd12: rom_word = {1'b1, 8'h2C};
            6'd13: rom_word = {1'b1, 8'h2D};
            6'd14: rom_word = {1'b1, 8'h01};
            6'd15: rom_word = {1'b1, 8'h2C};
            6'd16: rom_word = {1'b1, 8'h2D};
            // Inversion & Power Control
            6'd17: rom_word = {1'b0, 8'hB4}; // INVCTR
            6'd18: rom_word = {1'b1, 8'h07};
            6'd19: rom_word = {1'b0, 8'hC0}; // PWCTR1
            6'd20: rom_word = {1'b1, 8'hA2};
            6'd21: rom_word = {1'b1, 8'h02};
            6'd22: rom_word = {1'b1, 8'h84};
            6'd23: rom_word = {1'b0, 8'hC1}; // PWCTR2
            6'd24: rom_word = {1'b1, 8'hC5};
            6'd25: rom_word = {1'b0, 8'hC2}; // PWCTR3
            6'd26: rom_word = {1'b1, 8'h0A};
            6'd27: rom_word = {1'b1, 8'h00};
            6'd28: rom_word = {1'b0, 8'hC3}; // PWCTR4
            6'd29: rom_word = {1'b1, 8'h8A};
            6'd30: rom_word = {1'b1, 8'h2A};
            6'd31: rom_word = {1'b0, 8'hC4}; // PWCTR5
            6'd32: rom_word = {1'b1, 8'h8A};
            6'd33: rom_word = {1'b1, 8'hEE};
            6'd34: rom_word = {1'b0, 8'hC5}; // VMCTR1
            6'd35: rom_word = {1'b1, 8'h0E};
            6'd36: rom_word = {1'b0, 8'h20}; // INVOFF
            6'd37: rom_word = {1'b0, 8'h36}; // MADCTL (Landscape 160x128)
            6'd38: rom_word = {1'b1, MADCTL_VAL};
            default: rom_word = {1'b0, 8'h00};
        endcase
    end

    reg [8:0] cmd_entry;
    always @* begin
        if (rom_idx <= 6'd38) begin
            cmd_entry = rom_word;
        end else begin
            case (rom_idx)
                6'd39: cmd_entry = {1'b0, 8'h3A}; // COLMOD
                6'd40: cmd_entry = {1'b1, 8'h05}; // 16-bit RGB565
                6'd41: cmd_entry = {1'b0, 8'h29}; // DISPON (wait after)
                // Window setup for 160x128 frame write
                6'd42: cmd_entry = {1'b0, 8'h2A}; // CASET
                6'd43: cmd_entry = {1'b1, 8'h00};
                6'd44: cmd_entry = {1'b1, X_OFFSET};
                6'd45: cmd_entry = {1'b1, 8'h00};
                6'd46: cmd_entry = {1'b1, x_end};
                6'd47: cmd_entry = {1'b0, 8'h2B}; // RASET
                6'd48: cmd_entry = {1'b1, 8'h00};
                6'd49: cmd_entry = {1'b1, Y_OFFSET};
                6'd50: cmd_entry = {1'b1, 8'h00};
                6'd51: cmd_entry = {1'b1, y_end};
                6'd52: cmd_entry = {1'b0, 8'h2C}; // RAMWR
                default: cmd_entry = {1'b0, 8'h00};
            endcase
        end
    end

    // Latched per-frame detection metadata
    reg        lat_boot_blank;
    reg        lat_fault;
    reg        lat_detected;
    reg [2:0]  lat_count;
    reg [7:0]  lat_score;
    reg [7:0]  lat_b0_x1, lat_b0_y1, lat_b0_x2, lat_b0_y2;
    reg [7:0]  lat_b1_x1, lat_b1_y1, lat_b1_x2, lat_b1_y2;

    reg [7:0] pix_x; // 0..159
    reg [7:0] pix_y; // 0..127

    // Primary Box 0 border check (2-pixel thick border)
    wire in_b0_x = (pix_x >= lat_b0_x1) && (pix_x <= lat_b0_x2);
    wire in_b0_y = (pix_y >= lat_b0_y1) && (pix_y <= lat_b0_y2);
    wire on_b0_h = in_b0_x && ((pix_y == lat_b0_y1) || (pix_y == lat_b0_y1 + 8'd1) ||
                               (pix_y == lat_b0_y2) || (pix_y + 8'd1 == lat_b0_y2));
    wire on_b0_v = in_b0_y && ((pix_x == lat_b0_x1) || (pix_x == lat_b0_x1 + 8'd1) ||
                               (pix_x == lat_b0_x2) || (pix_x + 8'd1 == lat_b0_x2));
    wire is_b0_edge = lat_detected && (on_b0_h || on_b0_v);

    // Secondary Box 1 border check (when NMS retains >= 2 boxes)
    wire has_b1  = lat_detected && (lat_count >= 3'd2);
    wire in_b1_x = (pix_x >= lat_b1_x1) && (pix_x <= lat_b1_x2);
    wire in_b1_y = (pix_y >= lat_b1_y1) && (pix_y <= lat_b1_y2);
    wire on_b1_h = in_b1_x && ((pix_y == lat_b1_y1) || (pix_y == lat_b1_y1 + 8'd1) ||
                               (pix_y == lat_b1_y2) || (pix_y + 8'd1 == lat_b1_y2));
    wire on_b1_v = in_b1_y && ((pix_x == lat_b1_x1) || (pix_x == lat_b1_x1 + 8'd1) ||
                               (pix_x == lat_b1_x2) || (pix_x + 8'd1 == lat_b1_x2));
    wire is_b1_edge = has_b1 && (on_b1_h || on_b1_v);

    // 8-bit grayscale -> 16-bit RGB565
    wire [15:0] gray_rgb565 = {read_data[7:3], read_data[7:2], read_data[7:3]};

    // Status bar at y = 120..127
    wire [9:0]  score_bar_len = ({2'b00, lat_score} >> 1) + ({2'b00, lat_score} >> 3);
    wire        in_score_bar  = (pix_y >= 8'd122) && (pix_y <= 8'd126) &&
                                ({2'b00, pix_x} < score_bar_len);

    reg [15:0] composed_rgb565;
    always @* begin
        if (lat_boot_blank) begin
            composed_rgb565 = (pix_y < 8'd120) ? 16'h0000 : 16'h1082;
        end else if (pix_y < 8'd120) begin
            if (is_b0_edge)
                composed_rgb565 = 16'h07E0; // Bright Green
            else if (is_b1_edge)
                composed_rgb565 = 16'hF81F; // Bright Magenta
            else
                composed_rgb565 = gray_rgb565;
        end else begin
            if (pix_y == 8'd120)
                composed_rgb565 = 16'hFFFF;
            else if (lat_fault)
                composed_rgb565 = 16'hF81F;
            else if (lat_detected)
                composed_rgb565 = in_score_bar ? 16'h07E0 : 16'h0120;
            else
                composed_rgb565 = 16'h1082;
        end
    end

    localparam [3:0]
        ST_RST_LOW    = 4'd0,
        ST_RST_WAIT   = 4'd1,
        ST_INIT_SEND  = 4'd2,
        ST_INIT_SHIFT = 4'd3,
        ST_INIT_DELAY = 4'd4,
        ST_IDLE       = 4'd5,
        ST_WIN_SEND   = 4'd6,
        ST_WIN_SHIFT  = 4'd7,
        ST_PIX_ADDR   = 4'd8,
        ST_PIX_RD1    = 4'd9,
        ST_PIX_RD2    = 4'd10,
        ST_PIX_SHIFT  = 4'd11,
        ST_FRAME_END  = 4'd12;

    reg [3:0]  state;
    reg [23:0] timer;
    reg [15:0] shift_reg;
    reg [4:0]  bit_cnt;
    reg [7:0]  clk_div;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= ST_RST_LOW;
            timer          <= 24'd0;
            rom_idx        <= 6'd0;
            shift_reg      <= 16'd0;
            bit_cnt        <= 5'd0;
            clk_div        <= 8'd0;
            pix_x          <= 8'd0;
            pix_y          <= 8'd0;
            read_addr      <= 15'd0;
            frame_busy     <= 1'b1;
            frame_done     <= 1'b0;
            init_done      <= 1'b0;
            tft_cs_n       <= 1'b1;
            tft_rst_n      <= 1'b0;
            tft_ao         <= 1'b0;
            tft_sda        <= 1'b0;
            tft_sck        <= 1'b0;
            lat_boot_blank <= 1'b1;
            lat_fault      <= 1'b0;
            lat_detected   <= 1'b0;
            lat_count      <= 3'd0;
            lat_score      <= 8'd0;
            lat_b0_x1      <= 8'd0; lat_b0_y1 <= 8'd0;
            lat_b0_x2      <= 8'd0; lat_b0_y2 <= 8'd0;
            lat_b1_x1      <= 8'd0; lat_b1_y1 <= 8'd0;
            lat_b1_x2      <= 8'd0; lat_b1_y2 <= 8'd0;
        end else begin
            frame_done <= 1'b0;

            case (state)
                ST_RST_LOW: begin
                    tft_cs_n  <= 1'b1;
                    tft_rst_n <= 1'b0;
                    tft_sck   <= 1'b0;
                    if (timer >= RST_LOW_CYC - 1) begin
                        timer     <= 24'd0;
                        tft_rst_n <= 1'b1;
                        state     <= ST_RST_WAIT;
                    end else begin
                        timer <= timer + 24'd1;
                    end
                end

                ST_RST_WAIT: begin
                    if (timer >= RST_WAIT_CYC - 1) begin
                        timer   <= 24'd0;
                        rom_idx <= 6'd0;
                        state   <= ST_INIT_SEND;
                    end else begin
                        timer <= timer + 24'd1;
                    end
                end

                ST_INIT_SEND: begin
                    tft_cs_n  <= 1'b0;
                    tft_ao    <= cmd_entry[8];
                    tft_sck   <= 1'b0;
                    tft_sda   <= cmd_entry[7];
                    shift_reg <= {cmd_entry[7:0], 8'h00};
                    bit_cnt   <= 5'd7;
                    clk_div   <= 8'd0;
                    state     <= ST_INIT_SHIFT;
                end

                ST_INIT_SHIFT: begin
                    if (clk_div == SPI_HALF_DIV - 1) begin
                        clk_div <= 8'd0;
                        if (!tft_sck) begin
                            tft_sck <= 1'b1;
                        end else begin
                            tft_sck <= 1'b0;
                            if (bit_cnt == 5'd0) begin
                                tft_cs_n <= 1'b1;
                                if (rom_idx == 6'd0 || rom_idx == 6'd1 || rom_idx == 6'd41) begin
                                    timer <= 24'd0;
                                    state <= ST_INIT_DELAY;
                                end else if (rom_idx == INIT_END_EXT) begin
                                    rom_idx <= WIN_START_EXT;
                                    state   <= ST_WIN_SEND;
                                end else begin
                                    rom_idx <= rom_idx + 6'd1;
                                    state   <= ST_INIT_SEND;
                                end
                            end else begin
                                bit_cnt   <= bit_cnt - 5'd1;
                                tft_sda   <= shift_reg[14];
                                shift_reg <= {shift_reg[14:0], 1'b0};
                            end
                        end
                    end else begin
                        clk_div <= clk_div + 8'd1;
                    end
                end

                ST_INIT_DELAY: begin
                    if (timer >= CMD_WAIT_CYC - 1) begin
                        timer <= 24'd0;
                        if (rom_idx == INIT_END_EXT) begin
                            init_done      <= 1'b1;
                            lat_boot_blank <= 1'b1;
                            rom_idx        <= WIN_START_EXT;
                            state          <= ST_WIN_SEND;
                        end else begin
                            rom_idx <= rom_idx + 6'd1;
                            state   <= ST_INIT_SEND;
                        end
                    end else begin
                        timer <= timer + 24'd1;
                    end
                end

                ST_IDLE: begin
                    tft_cs_n   <= 1'b1;
                    tft_sck    <= 1'b0;
                    frame_busy <= 1'b0;
                    if (frame_start) begin
                        frame_busy     <= 1'b1;
                        lat_boot_blank <= 1'b0;
                        lat_fault      <= fault;
                        lat_detected   <= detected;
                        lat_count      <= det_count;
                        lat_score      <= det_score;
                        lat_b0_x1      <= box0_x1;
                        lat_b0_y1      <= box0_y1;
                        lat_b0_x2      <= box0_x2;
                        lat_b0_y2      <= box0_y2;
                        lat_b1_x1      <= box1_x1;
                        lat_b1_y1      <= box1_y1;
                        lat_b1_x2      <= box1_x2;
                        lat_b1_y2      <= box1_y2;
                        rom_idx        <= WIN_START_EXT;
                        state          <= ST_WIN_SEND;
                    end
                end

                ST_WIN_SEND: begin
                    tft_cs_n  <= 1'b0;
                    tft_ao    <= cmd_entry[8];
                    tft_sck   <= 1'b0;
                    tft_sda   <= cmd_entry[7];
                    shift_reg <= {cmd_entry[7:0], 8'h00};
                    bit_cnt   <= 5'd7;
                    clk_div   <= 8'd0;
                    state     <= ST_WIN_SHIFT;
                end

                ST_WIN_SHIFT: begin
                    if (clk_div == SPI_HALF_DIV - 1) begin
                        clk_div <= 8'd0;
                        if (!tft_sck) begin
                            tft_sck <= 1'b1;
                        end else begin
                            tft_sck <= 1'b0;
                            if (bit_cnt == 5'd0) begin
                                if (rom_idx == WIN_END_EXT) begin
                                    pix_x     <= 8'd0;
                                    pix_y     <= 8'd0;
                                    read_addr <= 15'd0;
                                    tft_ao    <= 1'b1;
                                    state     <= ST_PIX_ADDR;
                                end else begin
                                    tft_cs_n <= 1'b1;
                                    rom_idx  <= rom_idx + 6'd1;
                                    state    <= ST_WIN_SEND;
                                end
                            end else begin
                                bit_cnt   <= bit_cnt - 5'd1;
                                tft_sda   <= shift_reg[14];
                                shift_reg <= {shift_reg[14:0], 1'b0};
                            end
                        end
                    end else begin
                        clk_div <= clk_div + 8'd1;
                    end
                end

                ST_PIX_ADDR: begin
                    if (pix_y < IMG_H)
                        read_addr <= ({7'd0, pix_y} << 7) + ({7'd0, pix_y} << 5) + {7'd0, pix_x};
                    else
                        read_addr <= 15'd0;
                    state <= ST_PIX_RD1;
                end

                ST_PIX_RD1: begin
                    state <= ST_PIX_RD2;
                end

                ST_PIX_RD2: begin
                    tft_cs_n  <= 1'b0;
                    tft_ao    <= 1'b1;
                    tft_sck   <= 1'b0;
                    tft_sda   <= composed_rgb565[15];
                    shift_reg <= composed_rgb565;
                    bit_cnt   <= 5'd15;
                    clk_div   <= 8'd0;
                    state     <= ST_PIX_SHIFT;
                end

                ST_PIX_SHIFT: begin
                    if (clk_div == SPI_HALF_DIV - 1) begin
                        clk_div <= 8'd0;
                        if (!tft_sck) begin
                            tft_sck <= 1'b1;
                        end else begin
                            tft_sck <= 1'b0;
                            if (bit_cnt == 5'd0) begin
                                if (pix_x == SCREEN_W - 1) begin
                                    pix_x <= 8'd0;
                                    if (pix_y == SCREEN_H - 1) begin
                                        tft_cs_n <= 1'b1;
                                        state    <= ST_FRAME_END;
                                    end else begin
                                        pix_y <= pix_y + 8'd1;
                                        state <= ST_PIX_ADDR;
                                    end
                                end else begin
                                    pix_x <= pix_x + 8'd1;
                                    state <= ST_PIX_ADDR;
                                end
                            end else begin
                                bit_cnt   <= bit_cnt - 5'd1;
                                tft_sda   <= shift_reg[14];
                                shift_reg <= {shift_reg[14:0], 1'b0};
                            end
                        end
                    end else begin
                        clk_div <= clk_div + 8'd1;
                    end
                end

                ST_FRAME_END: begin
                    tft_cs_n   <= 1'b1;
                    tft_sck    <= 1'b0;
                    frame_busy <= 1'b0;
                    if (!lat_boot_blank)
                        frame_done <= 1'b1;
                    lat_boot_blank <= 1'b0;
                    state          <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
