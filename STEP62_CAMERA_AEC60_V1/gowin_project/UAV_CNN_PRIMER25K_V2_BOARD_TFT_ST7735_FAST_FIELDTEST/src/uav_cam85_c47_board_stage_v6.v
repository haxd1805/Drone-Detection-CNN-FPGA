`timescale 1ns/1ps
// ==========================================================================
// C47-FAST OUTDOOR FIELD-TEST EDITION (65 MHz PLLA + 1.8" TFT ST7735 + LIVE PC OV6SNAP! UART)
// Sibling project: UAV_CNN_PRIMER25K_V2_BOARD_TFT_ST7735_FAST_FIELDTEST
//   - Keeps standalone UAV_CNN_PRIMER25K_V2_BOARD_TFT_ST7735_FAST 100% untouched.
//   - Drives BOTH:
//       1) Physical 1.8" SPI TFT ST7735 (128x160) on the 3D-printed enclosure (live camera + green BBox)
//       2) Continuous STEP60-compatible UART stream (OV6SNAP! + 160x120 raw grayscale + SUM32 + F=... + Q=...)
//          so the laptop displays live camera video + green BBox + scrolling UART log + auto-saves 200-300 frames!
// ==========================================================================
module uav_cam85_c47_board_stage_v6 #(
    parameter integer CAM_CLK_HZ         = 50000000,
    parameter integer CORE_CLK_HZ        = 65000000,
    parameter integer UART_BAUD          = 3000000,  // 3 Mbps high-speed FT2232H (~64 ms / 160x120 snapshot)
    parameter integer SPI_HALF_DIV       = 3,        // 65 MHz / (2*3) = 10.83 MHz SPI
    parameter integer TFT_RST_MS         = 20,
    parameter integer TFT_WAIT_MS        = 120,
    parameter integer TFT_CMD_MS         = 150,
    parameter integer SNAP_START_DELAY   = 0         // Continuous streaming immediately on power-up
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

    // GW5A-25 PLLA: 50 MHz -> 65.0 MHz core_clk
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

    // Synchronize static 50 MHz camera-ready / error flags into 65 MHz core_clk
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
    wire snapshot_uart_tx, snapshot_done, snapshot_hold_unused;
    wire [14:0] tft_read_addr;
    wire [14:0] snap_read_addr;
    wire [14:0] mux_snapshot_addr;
    wire [7:0]  core_snapshot_data;
    wire result_valid, fault;
    wire [1:0] result_tile;
    wire [7:0] result_score, result_x1, result_x2;
    wire [6:0] result_y1, result_y2;
    wire [4:0] core_state;
    wire dbg_cand_valid, dbg_cand_detected;
    wire [1:0] dbg_cand_tile;
    wire [7:0] dbg_cand_score_q8, dbg_cand_x1, dbg_cand_x2;
    wire [6:0] dbg_cand_y1, dbg_cand_y2;

    // 4-phase board FSM:
    //   B_CAPTURE : OV5640 captures 160x120 frame into BRAM (core held via snapshot_hold=1)
    //   B_SNAP    : Stream OV6SNAP! + 19,200 bytes + SUM32 to PC over UART
    //   B_INFER   : Release snapshot_hold=0 -> C47-FAST 65 MHz 4-tile CNN + BBox + NMS runs
    //   B_DISPLAY : Refresh 1.8" SPI TFT ST7735 WITH green BBox in parallel with F=.../Q=... UART log
    localparam [1:0]
        B_CAPTURE = 2'd0,
        B_SNAP    = 2'd1,
        B_INFER   = 2'd2,
        B_DISPLAY = 2'd3;

    reg [1:0] b_state;
    wire cam_enable_gate    = core_rst_n && (b_state == B_CAPTURE);
    wire core_snapshot_hold = (b_state != B_INFER);
    assign mux_snapshot_addr = (b_state == B_SNAP) ? snap_read_addr : tft_read_addr;

    uav_cam85_c47_core_snapshot_v6 u_core (
        .clk(core_clk),
        .rst_n(core_rst_n),
        .cam_enable(cam_enable_gate),
        .snapshot_hold(core_snapshot_hold),
        .snapshot_read_addr(mux_snapshot_addr),
        .snapshot_read_data(core_snapshot_data),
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

    wire ready_to_rearm = (b_state == B_DISPLAY) && tft_done_seen && diag_done_seen && !frame_ready;
    wire snapshot_rearm = ready_to_rearm && snapshot_done;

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
                        b_state <= B_SNAP;
                    end
                end

                B_SNAP: begin
                    if (snapshot_done) begin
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

                    if (ready_to_rearm && !snapshot_done) begin
                        b_state <= B_CAPTURE;
                    end
                end

                default: b_state <= B_CAPTURE;
            endcase
        end
    end

    // Stream OV6SNAP! + 160x120 raw grayscale + SUM32 to PC before CNN consumes the frame
    uart_cam85_snapshot_once_v6 #(
        .CLK_HZ(CORE_CLK_HZ),
        .BAUD(UART_BAUD),
        .WIDTH(160),
        .HEIGHT(120),
        .START_DELAY_CYCLES(SNAP_START_DELAY)
    ) u_snapshot (
        .clk(core_clk),
        .rst_n(core_rst_n),
        .frame_ready(frame_ready && (b_state == B_SNAP)),
        .rearm(snapshot_rearm),
        .read_addr(snap_read_addr),
        .read_data(core_snapshot_data),
        .snap_hold(snapshot_hold_unused),
        .snap_done(snapshot_done),
        .uart_tx(snapshot_uart_tx)
    );

    // Physical 1.8" ST7735 SPI TFT display on the 3D enclosure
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
        .read_data(core_snapshot_data),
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

    // Frame-level F=...\r\nQ=...\r\n diagnostic packet immediately after CNN/NMS completes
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

    assign uart_tx = (b_state == B_SNAP) ? snapshot_uart_tx : diag_uart_tx;
endmodule
