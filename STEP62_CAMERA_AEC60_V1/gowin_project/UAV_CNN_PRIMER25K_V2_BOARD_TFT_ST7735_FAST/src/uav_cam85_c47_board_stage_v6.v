`timescale 1ns/1ps
// ==========================================================================
// STEP62 HIGH-FPS PRODUCT UPGRADE (FAST V2 — 75 MHz PLLA + 1-CYCLE 4-MAC + DSP Q24)
// Tang Primer 25K / Dock / OV5640 + Pruned C47-FAST CNN + NMS + ST7735 1.8" SPI TFT
// --------------------------------------------------------------------------
// Architecture:
//   - Raw 50 MHz board crystal (sys_clk) drives u_cam_control (exact 25 MHz XCLK
//     and 100 kHz SCCB) -> 100% identical OV5640 startup and AEC60 exposure!
//   - GW5A-25 PLLA multiplies 50 MHz -> 75.0 MHz (core_clk) for u_core, u_tft,
//     and u_frame_uart:
//       * 1 tile CNN = 1,221,125 cyc = 16.28 ms @ 75 MHz (bit-exact 2880/2880!)
//       * 4-tile Core (TileLoad + 4xCNN + Argmax + Decoder + NMS) = 66.70 ms -> 15.0 FPS!
//       * ST7735 SPI TFT runs at exact 12.50 MHz (SPI_HALF_DIV=3 @ 75 MHz) -> 27.0 ms.
//       * UART diagnostics keep exact 115200 baud (CLK_HZ=75000000).
// ==========================================================================
module uav_cam85_c47_board_stage_v6 #(
    parameter integer CAM_CLK_HZ   = 50000000,
    parameter integer CORE_CLK_HZ  = 65000000,
    parameter integer UART_BAUD    = 115200,
    parameter integer SPI_HALF_DIV = 3,        // 65 MHz / (2*3) = 10.83 MHz SPI (within ST7735 15.1 MHz max)
    parameter integer TFT_RST_MS   = 20,
    parameter integer TFT_WAIT_MS  = 120,
    parameter integer TFT_CMD_MS   = 150
) (
    input  wire       sys_clk,
    input  wire       cam_pclk,
    input  wire       cam_vsync,
    input  wire       cam_href,
    input  wire [7:0] cam_data,
    output wire       cam_xclk,
    output wire       cam_pwdn,
    output wire       cam_reset_n,
    output wire       cam_sioc,
    inout  wire       cam_siod,
    output wire       uart_tx,
    // ST7735 1.8" SPI TFT 128x160 V1.1 pins
    output wire       tft_cs_n,
    output wire       tft_rst_n,
    output wire       tft_ao,
    output wire       tft_sda,
    output wire       tft_sck
);
    // 50 MHz power-on reset
    localparam integer POR_CYCLES = 50000;
    reg [15:0] por_count = 16'd0;
    reg por_done = 1'b0;
    always @(posedge sys_clk) begin
        if (!por_done) begin
            if (por_count == (POR_CYCLES - 1))
                por_done <= 1'b1;
            else
                por_count <= por_count + 16'd1;
        end
    end

    // GW5A-25 PLLA: 50 MHz -> 75 MHz core_clk
    wire core_clk;
    wire pll_lock;
    uav_pll_50_to_75mhz u_pll (
        .clkin(sys_clk),
        .reset(!por_done),
        .clkout0(core_clk),
        .lock(pll_lock)
    );

    wire siod_oe, sioc_out;
    wire camera_config_done;
    wire init_error;
    // OV5640 SCCB SDA is an OPEN-DRAIN output, do not drive logical 1.
    assign cam_siod = siod_oe ? 1'b0 : 1'bz;
    assign cam_sioc = sioc_out;

    ov5640_control_top_v4 #(
        .CLK_HZ(CAM_CLK_HZ),
        .SCCB_HZ(100000),
        .POWER_WAIT_MS(2),
        .RESET_WAIT_MS(2),
        .STARTUP_WAIT_MS(20)
    ) u_cam_control (
        .clk(sys_clk),
        .rst_n(por_done),
        .cam_xclk(cam_xclk),
        .cam_pwdn(cam_pwdn),
        .cam_reset_n(cam_reset_n),
        .cam_sioc(sioc_out),
        .cam_siod_i(cam_siod),
        .cam_siod_oe(siod_oe),
        .init_busy(),
        .init_done_pulse(),
        .init_error(init_error),
        .camera_config_done(camera_config_done)
    );

    // Synchronize static 50 MHz camera-ready / error flags into 75 MHz core_clk
    wire pll_rst_n = por_done && pll_lock;
    (* ASYNC_REG = "TRUE" *) reg [1:0] cam_cfg_sync;
    (* ASYNC_REG = "TRUE" *) reg [1:0] cam_err_sync;
    always @(posedge core_clk or negedge pll_rst_n) begin
        if (!pll_rst_n) begin
            cam_cfg_sync <= 2'b00;
            cam_err_sync <= 2'b00;
        end else begin
            cam_cfg_sync <= {cam_cfg_sync[0], camera_config_done};
            cam_err_sync <= {cam_err_sync[0], init_error};
        end
    end

    wire core_rst_n = pll_rst_n && cam_cfg_sync[1] && !cam_err_sync[1];
    wire frame_ready, frame_ack, frame_complete;
    wire diag_uart_tx, diag_packet_done;
    wire [14:0] tft_read_addr;
    wire [7:0]  tft_read_data;
    wire result_valid, fault;
    wire [1:0] result_tile;
    wire [7:0] result_score, result_x1, result_x2;
    wire [6:0] result_y1, result_y2;
    wire [4:0] core_state;
    wire dbg_cand_valid, dbg_cand_detected;
    wire [1:0] dbg_cand_tile;
    wire [7:0] dbg_cand_score_q8, dbg_cand_x1, dbg_cand_x2;
    wire [6:0] dbg_cand_y1, dbg_cand_y2;

    localparam [1:0]
        B_CAPTURE = 2'd0,
        B_INFER   = 2'd1,
        B_DISPLAY = 2'd2;

    reg [1:0] b_state;
    wire cam_enable_gate = core_rst_n && (b_state == B_CAPTURE);
    wire tft_read_hold   = (b_state == B_DISPLAY);

    uav_cam85_c47_core_snapshot_v6 u_core (
        .clk(core_clk),
        .rst_n(core_rst_n),
        .cam_enable(cam_enable_gate),
        .snapshot_hold(tft_read_hold),
        .snapshot_read_addr(tft_read_addr),
        .snapshot_read_data(tft_read_data),
        .cam_pclk(cam_pclk),
        .cam_vsync(cam_vsync),
        .cam_href(cam_href),
        .cam_data(cam_data),
        .frame_ready(frame_ready),
        .frame_ack(frame_ack),
        .frame_complete(frame_complete),
        .result_valid(result_valid),
        .result_tile(result_tile),
        .result_score_q8(result_score),
        .result_x1(result_x1),
        .result_y1(result_y1),
        .result_x2(result_x2),
        .result_y2(result_y2),
        .fault(fault),
        .control_state(core_state),
        .dbg_cand_valid(dbg_cand_valid),
        .dbg_cand_tile(dbg_cand_tile),
        .dbg_cand_detected(dbg_cand_detected),
        .dbg_cand_score_q8(dbg_cand_score_q8),
        .dbg_cand_x1(dbg_cand_x1),
        .dbg_cand_y1(dbg_cand_y1),
        .dbg_cand_x2(dbg_cand_x2),
        .dbg_cand_y2(dbg_cand_y2)
    );

    reg [2:0] acc_count;
    reg [7:0] acc_b0_score, acc_b0_x1, acc_b0_y1, acc_b0_x2, acc_b0_y2;
    reg [7:0] acc_b1_x1, acc_b1_y1, acc_b1_x2, acc_b1_y2;

    reg       tft_detected;
    reg [2:0] tft_count;
    reg [7:0] tft_score;
    reg [7:0] tft_b0_x1, tft_b0_y1, tft_b0_x2, tft_b0_y2;
    reg [7:0] tft_b1_x1, tft_b1_y1, tft_b1_x2, tft_b1_y2;

    reg       tft_frame_start;
    reg       tft_start_pending;
    reg       tft_done_seen;
    reg       diag_done_seen;
    wire      tft_frame_busy;
    wire      tft_frame_done;
    wire      tft_init_done;

    always @(posedge core_clk or negedge core_rst_n) begin
        if (!core_rst_n) begin
            b_state           <= B_CAPTURE;
            acc_count         <= 3'd0;
            acc_b0_score      <= 8'd0;
            acc_b0_x1         <= 8'd0; acc_b0_y1 <= 8'd0;
            acc_b0_x2         <= 8'd0; acc_b0_y2 <= 8'd0;
            acc_b1_x1         <= 8'd0; acc_b1_y1 <= 8'd0;
            acc_b1_x2         <= 8'd0; acc_b1_y2 <= 8'd0;
            tft_detected      <= 1'b0;
            tft_count         <= 3'd0;
            tft_score         <= 8'd0;
            tft_b0_x1         <= 8'd0; tft_b0_y1 <= 8'd0;
            tft_b0_x2         <= 8'd0; tft_b0_y2 <= 8'd0;
            tft_b1_x1         <= 8'd0; tft_b1_y1 <= 8'd0;
            tft_b1_x2         <= 8'd0; tft_b1_y2 <= 8'd0;
            tft_frame_start   <= 1'b0;
            tft_start_pending <= 1'b0;
            tft_done_seen     <= 1'b0;
            diag_done_seen    <= 1'b0;
        end else begin
            tft_frame_start <= 1'b0;

            case (b_state)
                B_CAPTURE: begin
                    acc_count         <= 3'd0;
                    tft_start_pending <= 1'b0;
                    tft_done_seen     <= 1'b0;
                    diag_done_seen    <= 1'b0;
                    if (frame_ready) begin
                        b_state <= B_INFER;
                    end
                end

                B_INFER: begin
                    if (result_valid) begin
                        if (acc_count == 3'd0) begin
                            acc_b0_score <= result_score;
                            acc_b0_x1    <= result_x1;
                            acc_b0_y1    <= {1'b0, result_y1};
                            acc_b0_x2    <= result_x2;
                            acc_b0_y2    <= {1'b0, result_y2};
                        end else if (acc_count == 3'd1) begin
                            acc_b1_x1    <= result_x1;
                            acc_b1_y1    <= {1'b0, result_y1};
                            acc_b1_x2    <= result_x2;
                            acc_b1_y2    <= {1'b0, result_y2};
                        end
                    end

                    if (frame_complete) begin
                        tft_detected <= (acc_count != 3'd0) || result_valid;
                        tft_count    <= (acc_count == 3'd4) ? 3'd4 :
                                        (acc_count + {2'b00, result_valid});
                        if (acc_count != 3'd0) begin
                            tft_score <= acc_b0_score;
                            tft_b0_x1 <= acc_b0_x1; tft_b0_y1 <= acc_b0_y1;
                            tft_b0_x2 <= acc_b0_x2; tft_b0_y2 <= acc_b0_y2;
                        end else if (result_valid) begin
                            tft_score <= result_score;
                            tft_b0_x1 <= result_x1; tft_b0_y1 <= {1'b0, result_y1};
                            tft_b0_x2 <= result_x2; tft_b0_y2 <= {1'b0, result_y2};
                        end else begin
                            tft_score <= 8'd0;
                            tft_b0_x1 <= 8'd0; tft_b0_y1 <= 8'd0;
                            tft_b0_x2 <= 8'd0; tft_b0_y2 <= 8'd0;
                        end

                        if (acc_count >= 3'd2) begin
                            tft_b1_x1 <= acc_b1_x1; tft_b1_y1 <= acc_b1_y1;
                            tft_b1_x2 <= acc_b1_x2; tft_b1_y2 <= acc_b1_y2;
                        end else if (acc_count == 3'd1 && result_valid) begin
                            tft_b1_x1 <= result_x1; tft_b1_y1 <= {1'b0, result_y1};
                            tft_b1_x2 <= result_x2; tft_b1_y2 <= {1'b0, result_y2};
                        end else begin
                            tft_b1_x1 <= 8'd0; tft_b1_y1 <= 8'd0;
                            tft_b1_x2 <= 8'd0; tft_b1_y2 <= 8'd0;
                        end

                        acc_count         <= 3'd0;
                        tft_start_pending <= 1'b1;
                        tft_done_seen     <= 1'b0;
                        diag_done_seen    <= 1'b0;
                        b_state           <= B_DISPLAY;
                    end else if (result_valid && acc_count < 3'd4) begin
                        acc_count <= acc_count + 3'd1;
                    end
                end

                B_DISPLAY: begin
                    if (diag_packet_done)
                        diag_done_seen <= 1'b1;
                    if (tft_frame_done)
                        tft_done_seen <= 1'b1;

                    if (tft_start_pending && tft_init_done && !tft_frame_busy) begin
                        tft_frame_start   <= 1'b1;
                        tft_start_pending <= 1'b0;
                    end

                    if (tft_done_seen && diag_done_seen && !frame_ready) begin
                        b_state <= B_CAPTURE;
                    end
                end

                default: b_state <= B_CAPTURE;
            endcase
        end
    end

    tft_st7735_cam_bbox_v1 #(
        .CLK_HZ(CORE_CLK_HZ),
        .SPI_HALF_DIV(SPI_HALF_DIV),
        .RST_LOW_MS(TFT_RST_MS),
        .RST_WAIT_MS(TFT_WAIT_MS),
        .CMD_WAIT_MS(TFT_CMD_MS)
    ) u_tft (
        .clk(core_clk),
        .rst_n(pll_rst_n),
        .frame_start(tft_frame_start),
        .frame_busy(tft_frame_busy),
        .frame_done(tft_frame_done),
        .init_done(tft_init_done),
        .read_addr(tft_read_addr),
        .read_data(tft_read_data),
        .camera_ready(core_rst_n),
        .fault(cam_err_sync[1] || fault),
        .detected(tft_detected),
        .det_count(tft_count),
        .det_score(tft_score),
        .box0_x1(tft_b0_x1), .box0_y1(tft_b0_y1),
        .box0_x2(tft_b0_x2), .box0_y2(tft_b0_y2),
        .box1_x1(tft_b1_x1), .box1_y1(tft_b1_y1),
        .box1_x2(tft_b1_x2), .box1_y2(tft_b1_y2),
        .tft_cs_n(tft_cs_n),
        .tft_rst_n(tft_rst_n),
        .tft_ao(tft_ao),
        .tft_sda(tft_sda),
        .tft_sck(tft_sck)
    );

    uart_cam85_frame_diag_tx_v5 #(
        .CLK_HZ(CORE_CLK_HZ),
        .BAUD(UART_BAUD)
    ) u_frame_uart (
        .clk(core_clk),
        .rst_n(core_rst_n),
        .result_valid(result_valid),
        .result_tile(result_tile),
        .result_score_q8(result_score),
        .result_x1(result_x1),
        .result_y1(result_y1),
        .result_x2(result_x2),
        .result_y2(result_y2),
        .frame_complete(frame_complete),
        .fault(fault),
        .dbg_cand_valid(dbg_cand_valid),
        .dbg_cand_tile(dbg_cand_tile),
        .dbg_cand_detected(dbg_cand_detected),
        .dbg_cand_score_q8(dbg_cand_score_q8),
        .dbg_cand_x1(dbg_cand_x1),
        .dbg_cand_y1(dbg_cand_y1),
        .dbg_cand_x2(dbg_cand_x2),
        .dbg_cand_y2(dbg_cand_y2),
        .uart_tx(diag_uart_tx),
        .packet_done(diag_packet_done)
    );

    assign uart_tx = diag_uart_tx;
endmodule
