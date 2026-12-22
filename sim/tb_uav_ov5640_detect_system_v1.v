`timescale 1ns/1ps

module tb_uav_ov5640_detect_system_v1;

    localparam integer TB_CLK_HZ         = 1_000_000;
    localparam integer TB_SCCB_HZ        = 100_000;
    localparam integer INPUT_SIZE        = 96 * 96;
    localparam integer DVP_BYTES_FRAME   = INPUT_SIZE * 2;
    localparam integer TOTAL_DVP_BYTES   = DVP_BYTES_FRAME * 2;
    localparam integer TOTAL_GRAY_PIXELS = INPUT_SIZE * 2;

    reg sys_clk;
    reg rst_n;

    wire cam_xclk;
    wire cam_pwdn;
    wire cam_reset_n;

    wire cam_sioc;
    wire cam_siod_oe;
    wire cam_siod_i;

    reg        cam_pclk;
    reg        cam_vsync;
    reg        cam_href;
    reg [7:0]  cam_d;

    wire detected;
    wire [7:0] score_q8;

    wire [6:0] box_x1;
    wire [6:0] box_y1;
    wire [6:0] box_x2;
    wire [6:0] box_y2;

    wire detection_busy;
    wire detection_done;

    wire camera_config_done;
    wire init_busy;
    wire init_done_pulse;
    wire init_error;

    wire [9:0] best_cell;
    wire [4:0] best_x;
    wire [4:0] best_y;

    wire signed [7:0] best_obj;
    wire signed [7:0] best_tx;
    wire signed [7:0] best_ty;
    wire signed [7:0] best_tw;
    wire signed [7:0] best_th;

    wire frame_available;
    wire cnn_busy;
    wire cnn_done;
    wire inference_done;
    wire loader_busy;
    wire cam_frame_locked;
    wire cam_frame_error;

    wire debug_dvp_byte_valid;
    wire debug_gray_valid;
    wire [2:0] debug_layer;
    wire [3:0] debug_state;

    wire debug_init_start;
    wire [4:0] debug_init_index;
    wire debug_write_pulse;
    wire [15:0] debug_reg_addr;
    wire [7:0] debug_reg_data;
    wire [3:0] debug_ack_bits;

    reg [7:0] input_vec [0:INPUT_SIZE-1];

    integer x;
    integer y;
    integer idx;

    integer errors;
    integer sys_cycles;

    integer sccb_write_count;
    integer init_done_count;
    integer dvp_byte_count;
    integer gray_pixel_count;
    integer cnn_done_count;
    integer inference_done_count;
    integer detection_done_count;
    integer frames_sent;

    // Camera ACKs all SCCB bytes in this integration simulation.
    assign cam_siod_i = 1'b0;

    uav_ov5640_detect_system_v1 #(
        .CLK_HZ(TB_CLK_HZ),
        .SCCB_HZ(TB_SCCB_HZ),
        .POWER_WAIT_MS(2),
        .RESET_WAIT_MS(2),
        .STARTUP_WAIT_MS(20)
    ) dut (
        .sys_clk(sys_clk),
        .rst_n(rst_n),

        .cam_xclk(cam_xclk),
        .cam_pwdn(cam_pwdn),
        .cam_reset_n(cam_reset_n),

        .cam_sioc(cam_sioc),
        .cam_siod_i(cam_siod_i),
        .cam_siod_oe(cam_siod_oe),

        .cam_pclk(cam_pclk),
        .cam_vsync(cam_vsync),
        .cam_href(cam_href),
        .cam_d(cam_d),

        .detected(detected),
        .score_q8(score_q8),

        .box_x1(box_x1),
        .box_y1(box_y1),
        .box_x2(box_x2),
        .box_y2(box_y2),

        .detection_busy(detection_busy),
        .detection_done(detection_done),

        .camera_config_done(camera_config_done),
        .init_busy(init_busy),
        .init_done_pulse(init_done_pulse),
        .init_error(init_error),

        .best_cell(best_cell),
        .best_x(best_x),
        .best_y(best_y),

        .best_obj(best_obj),
        .best_tx(best_tx),
        .best_ty(best_ty),
        .best_tw(best_tw),
        .best_th(best_th),

        .frame_available(frame_available),
        .cnn_busy(cnn_busy),
        .cnn_done(cnn_done),
        .inference_done(inference_done),
        .loader_busy(loader_busy),
        .cam_frame_locked(cam_frame_locked),
        .cam_frame_error(cam_frame_error),

        .debug_dvp_byte_valid(debug_dvp_byte_valid),
        .debug_gray_valid(debug_gray_valid),
        .debug_layer(debug_layer),
        .debug_state(debug_state),

        .debug_init_start(debug_init_start),
        .debug_init_index(debug_init_index),
        .debug_write_pulse(debug_write_pulse),
        .debug_reg_addr(debug_reg_addr),
        .debug_reg_data(debug_reg_data),
        .debug_ack_bits(debug_ack_bits)
    );

    // Accelerated camera-control/system clock for SCCB/power simulation.
    // CNN cycle count remains functionally identical.
    always #500 sys_clk = ~sys_clk; // 1 MHz

    // Independent camera pixel clock.
    always #20 cam_pclk = ~cam_pclk; // 25 MHz

    initial begin
        $readmemh("data/uav_v3_s1/input_u8.hex", input_vec);
    end

    task send_dvp_byte;
        input [7:0] value;
        begin
            @(negedge cam_pclk);
            cam_href = 1'b1;
            cam_d    = value;
        end
    endtask

    task end_dvp_line;
        begin
            @(negedge cam_pclk);
            cam_href = 1'b0;
            cam_d    = 8'h00;
            repeat (2) @(negedge cam_pclk);
        end
    endtask

    task send_frame;
        input integer frame_no;
        begin
            repeat (3) @(negedge cam_pclk);
            cam_vsync = 1'b1;

            repeat (4) @(negedge cam_pclk);
            cam_vsync = 1'b0;

            repeat (3) @(negedge cam_pclk);

            $display("[FINAL-SYS] Sending frame %0d...", frame_no);

            for (y = 0; y < 96; y = y + 1) begin
                for (x = 0; x < 96; x = x + 2) begin
                    idx = y*96 + x;

                    send_dvp_byte(input_vec[idx]);
                    send_dvp_byte(8'h80);
                    send_dvp_byte(input_vec[idx + 1]);
                    send_dvp_byte(8'h80);
                end

                end_dvp_line();
            end

            repeat (2) @(negedge cam_pclk);
            cam_vsync = 1'b1;

            repeat (4) @(negedge cam_pclk);

            frames_sent = frames_sent + 1;
            $display("[FINAL-SYS] Frame %0d sent.", frame_no);
        end
    endtask

    task check_golden_detection;
        input integer det_no;
        begin
            if (!detected) begin
                errors = errors + 1;
                $display("ERROR detection %0d: detected=0", det_no);
            end

            if (best_cell !== 10'd449) begin
                errors = errors + 1;
                $display(
                    "ERROR detection %0d cell=%0d expected 449",
                    det_no, best_cell
                );
            end

            if ((best_x !== 5'd17) || (best_y !== 5'd18)) begin
                errors = errors + 1;
                $display(
                    "ERROR detection %0d grid=(%0d,%0d)",
                    det_no, best_x, best_y
                );
            end

            if ((best_obj !== 8'sd14) ||
                (best_tx  !== 8'sd0) ||
                (best_ty  !== -8'sd1) ||
                (best_tw  !== -8'sd11) ||
                (best_th  !== -8'sd11)) begin
                errors = errors + 1;
                $display(
                    "ERROR detection %0d raw=%0d,%0d,%0d,%0d,%0d",
                    det_no,
                    best_obj, best_tx, best_ty, best_tw, best_th
                );
            end

            if (score_q8 !== 8'd249) begin
                errors = errors + 1;
                $display(
                    "ERROR detection %0d score=%0d expected 249",
                    det_no, score_q8
                );
            end

            if ((box_x1 !== 7'd68) ||
                (box_y1 !== 7'd71) ||
                (box_x2 !== 7'd72) ||
                (box_y2 !== 7'd76)) begin
                errors = errors + 1;
                $display(
                    "ERROR detection %0d bbox=(%0d,%0d)-(%0d,%0d)",
                    det_no, box_x1, box_y1, box_x2, box_y2
                );
            end
        end
    endtask

    initial begin
        sys_clk   = 1'b0;
        cam_pclk  = 1'b0;
        rst_n     = 1'b0;

        cam_vsync = 1'b0;
        cam_href  = 1'b0;
        cam_d     = 8'h00;

        errors                 = 0;
        sys_cycles             = 0;
        sccb_write_count       = 0;
        init_done_count        = 0;
        dvp_byte_count         = 0;
        gray_pixel_count       = 0;
        cnn_done_count         = 0;
        inference_done_count   = 0;
        detection_done_count   = 0;
        frames_sent            = 0;

        repeat (5) @(posedge sys_clk);
        rst_n = 1'b1;

        // ------------------------------------------------------------
        // Wait for complete power/reset/SCCB configuration.
        // ------------------------------------------------------------
        wait (camera_config_done === 1'b1);

        $display("");
        $display("[FINAL-SYS] Camera configuration completed.");

        if (init_error) begin
            errors = errors + 1;
            $display("ERROR: init_error asserted.");
        end

        // Give camera-domain config synchronizer a few PCLKs.
        repeat (5) @(posedge cam_pclk);

        // ------------------------------------------------------------
        // FRAME 1
        // ------------------------------------------------------------
        $display("");
        $display("[FINAL-SYS] ===== FRAME 1 =====");
        send_frame(1);

        wait (detection_done_count == 1);
        check_golden_detection(1);

        $display(
            "[FINAL-SYS] Detection 1: score=%0d bbox=(%0d,%0d)-(%0d,%0d)",
            score_q8, box_x1, box_y1, box_x2, box_y2
        );

        wait (cam_frame_locked === 1'b0);
        repeat (4) @(posedge cam_pclk);

        // ------------------------------------------------------------
        // FRAME 2 without reset
        // ------------------------------------------------------------
        $display("");
        $display("[FINAL-SYS] ===== FRAME 2, NO RESET =====");
        send_frame(2);

        wait (detection_done_count == 2);
        check_golden_detection(2);

        $display(
            "[FINAL-SYS] Detection 2: score=%0d bbox=(%0d,%0d)-(%0d,%0d)",
            score_q8, box_x1, box_y1, box_x2, box_y2
        );

        @(posedge sys_clk);
        #1;

        if (sccb_write_count != 11) begin
            errors = errors + 1;
            $display(
                "ERROR SCCB writes=%0d expected 11",
                sccb_write_count
            );
        end

        if (init_done_count != 1) begin
            errors = errors + 1;
            $display(
                "ERROR init done pulses=%0d expected 1",
                init_done_count
            );
        end

        if (frames_sent != 2) begin
            errors = errors + 1;
            $display("ERROR frames=%0d expected 2", frames_sent);
        end

        if (dvp_byte_count != TOTAL_DVP_BYTES) begin
            errors = errors + 1;
            $display(
                "ERROR DVP bytes=%0d expected %0d",
                dvp_byte_count, TOTAL_DVP_BYTES
            );
        end

        if (gray_pixel_count != TOTAL_GRAY_PIXELS) begin
            errors = errors + 1;
            $display(
                "ERROR gray pixels=%0d expected %0d",
                gray_pixel_count, TOTAL_GRAY_PIXELS
            );
        end

        if (cnn_done_count != 2) begin
            errors = errors + 1;
            $display("ERROR CNN done=%0d expected 2", cnn_done_count);
        end

        if (inference_done_count != 2) begin
            errors = errors + 1;
            $display(
                "ERROR inference done=%0d expected 2",
                inference_done_count
            );
        end

        if (detection_done_count != 2) begin
            errors = errors + 1;
            $display(
                "ERROR detection done=%0d expected 2",
                detection_done_count
            );
        end

        if (cam_frame_error) begin
            errors = errors + 1;
            $display("ERROR: cam_frame_error asserted.");
        end

        $display("");
        $display("============================================================");
        $display("OV5640 CONTROL + CONTINUOUS DVP-TO-DETECTION SYSTEM TEST");
        $display("============================================================");
        $display("SCCB writes            : %0d / 11", sccb_write_count);
        $display("Init done pulses       : %0d / 1", init_done_count);
        $display("camera_config_done     : %0d", camera_config_done);
        $display("Frames sent            : %0d / 2", frames_sent);
        $display("DVP bytes              : %0d / %0d", dvp_byte_count, TOTAL_DVP_BYTES);
        $display("Gray pixels            : %0d / %0d", gray_pixel_count, TOTAL_GRAY_PIXELS);
        $display("CNN done pulses        : %0d / 2", cnn_done_count);
        $display("Inference done pulses  : %0d / 2", inference_done_count);
        $display("Detection done pulses  : %0d / 2", detection_done_count);
        $display("Final score            : %0d / 255", score_q8);
        $display("Final bbox             : (%0d,%0d)-(%0d,%0d)",
                 box_x1, box_y1, box_x2, box_y2);
        $display("Reset between frames   : NO");
        $display("Init error             : %0d", init_error);
        $display("Frame error            : %0d", cam_frame_error);
        $display("Errors                 : %0d", errors);

        if ((errors == 0) &&
            (sccb_write_count == 11) &&
            (init_done_count == 1) &&
            camera_config_done &&
            !init_error &&
            (frames_sent == 2) &&
            (dvp_byte_count == TOTAL_DVP_BYTES) &&
            (gray_pixel_count == TOTAL_GRAY_PIXELS) &&
            (cnn_done_count == 2) &&
            (inference_done_count == 2) &&
            (detection_done_count == 2) &&
            !cam_frame_error) begin

            $display("PASS: camera control + two-frame continuous detection are exact end-to-end.");
        end
        else begin
            $display("FAIL: complete camera/control/detection integration mismatch.");
        end

        $display("============================================================");
        $finish;
    end

    always @(posedge sys_clk) begin
        sys_cycles = sys_cycles + 1;

        if (debug_write_pulse)
            sccb_write_count = sccb_write_count + 1;

        if (init_done_pulse)
            init_done_count = init_done_count + 1;

        if (cnn_done)
            cnn_done_count = cnn_done_count + 1;

        if (inference_done)
            inference_done_count = inference_done_count + 1;

        if (detection_done)
            detection_done_count = detection_done_count + 1;

        if ((sys_cycles % 2000000) == 0) begin
            $display(
                "[FINAL-SYS] progress cycles=%0d cfg=%0d cnn_busy=%0d layer=%0d detections=%0d",
                sys_cycles,
                camera_config_done,
                cnn_busy,
                debug_layer,
                detection_done_count
            );
        end

        if (sys_cycles > 12050000) begin
            $display("TIMEOUT: final system exceeded 12.05M sys_clk cycles.");
            $finish;
        end
    end

    always @(posedge cam_pclk) begin
        #1;

        if (debug_dvp_byte_valid)
            dvp_byte_count = dvp_byte_count + 1;

        if (debug_gray_valid)
            gray_pixel_count = gray_pixel_count + 1;
    end

endmodule
