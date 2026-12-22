`timescale 1ns/1ps

module tb_uav_dvp_detect_multiframe_v1;

    localparam integer INPUT_SIZE       = 96 * 96;
    localparam integer DVP_BYTES_FRAME  = INPUT_SIZE * 2;
    localparam integer TOTAL_DVP_BYTES  = DVP_BYTES_FRAME * 2;
    localparam integer TOTAL_GRAY       = INPUT_SIZE * 2;

    reg cam_pclk;
    reg cam_rst_n;
    reg cam_vsync;
    reg cam_href;
    reg [7:0] cam_d;

    reg sys_clk;
    reg sys_rst_n;

    wire detected;
    wire [7:0] score_q8;

    wire [6:0] box_x1;
    wire [6:0] box_y1;
    wire [6:0] box_x2;
    wire [6:0] box_y2;

    wire detection_busy;
    wire detection_done;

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

    reg [7:0] input_vec [0:INPUT_SIZE-1];

    integer x;
    integer y;
    integer idx;

    integer errors;
    integer sys_cycles;

    integer dvp_byte_count;
    integer gray_pixel_count;
    integer cnn_done_count;
    integer inference_done_count;
    integer detection_done_count;

    integer frame_sent_count;

    integer det1_cell;
    integer det1_x;
    integer det1_y;
    integer det1_obj;
    integer det1_tx;
    integer det1_ty;
    integer det1_tw;
    integer det1_th;
    integer det1_score;
    integer det1_x1;
    integer det1_y1;
    integer det1_x2;
    integer det1_y2;

    integer det2_cell;
    integer det2_x;
    integer det2_y;
    integer det2_obj;
    integer det2_tx;
    integer det2_ty;
    integer det2_tw;
    integer det2_th;
    integer det2_score;
    integer det2_x1;
    integer det2_y1;
    integer det2_x2;
    integer det2_y2;

    uav_dvp_detect_multiframe_v1 dut (
        .cam_pclk(cam_pclk),
        .cam_rst_n(cam_rst_n),
        .cam_vsync(cam_vsync),
        .cam_href(cam_href),
        .cam_d(cam_d),

        .sys_clk(sys_clk),
        .sys_rst_n(sys_rst_n),

        .detected(detected),
        .score_q8(score_q8),

        .box_x1(box_x1),
        .box_y1(box_y1),
        .box_x2(box_x2),
        .box_y2(box_y2),

        .detection_busy(detection_busy),
        .detection_done(detection_done),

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
        .debug_state(debug_state)
    );

    // Camera PCLK = 25 MHz.
    always #20 cam_pclk = ~cam_pclk;

    // System clock = 50 MHz.
    always #10 sys_clk = ~sys_clk;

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
            // Start-frame convention already verified:
            // VSYNC high interval, then falling edge.
            repeat (3) @(negedge cam_pclk);
            cam_vsync = 1'b1;

            repeat (4) @(negedge cam_pclk);
            cam_vsync = 1'b0;

            repeat (3) @(negedge cam_pclk);

            $display("[MF-SYSTEM] Sending DVP frame %0d...", frame_no);

            for (y = 0; y < 96; y = y + 1) begin
                for (x = 0; x < 96; x = x + 2) begin
                    idx = y*96 + x;

                    // Use the same known golden frame for both runs.
                    send_dvp_byte(input_vec[idx]);       // Y0
                    send_dvp_byte(8'h80);                // U0
                    send_dvp_byte(input_vec[idx + 1]);   // Y1
                    send_dvp_byte(8'h80);                // V0
                end

                end_dvp_line();
            end

            repeat (2) @(negedge cam_pclk);
            cam_vsync = 1'b1;

            repeat (4) @(negedge cam_pclk);

            frame_sent_count = frame_sent_count + 1;
            $display("[MF-SYSTEM] DVP frame %0d sent.", frame_no);
        end
    endtask

    task check_detection_golden;
        input integer det_no;
        begin
            if (!detected) begin
                errors = errors + 1;
                $display("ERROR detection %0d: detected=0 expected 1", det_no);
            end

            if (best_cell !== 10'd449) begin
                errors = errors + 1;
                $display(
                    "ERROR detection %0d best_cell=%0d expected 449",
                    det_no, best_cell
                );
            end

            if ((best_x !== 5'd17) || (best_y !== 5'd18)) begin
                errors = errors + 1;
                $display(
                    "ERROR detection %0d grid=(%0d,%0d) expected (17,18)",
                    det_no, best_x, best_y
                );
            end

            if ((best_obj !== 8'sd14) ||
                (best_tx  !== 8'sd0)  ||
                (best_ty  !== -8'sd1) ||
                (best_tw  !== -8'sd11)||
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
        cam_pclk = 1'b0;
        sys_clk  = 1'b0;

        cam_rst_n = 1'b0;
        sys_rst_n = 1'b0;

        cam_vsync = 1'b0;
        cam_href  = 1'b0;
        cam_d     = 8'h00;

        errors               = 0;
        sys_cycles           = 0;
        dvp_byte_count       = 0;
        gray_pixel_count     = 0;
        cnn_done_count       = 0;
        inference_done_count = 0;
        detection_done_count = 0;
        frame_sent_count     = 0;

        det1_cell = -1;
        det1_x = -1;
        det1_y = -1;
        det1_obj = 0;
        det1_tx = 0;
        det1_ty = 0;
        det1_tw = 0;
        det1_th = 0;
        det1_score = 0;
        det1_x1 = 0;
        det1_y1 = 0;
        det1_x2 = 0;
        det1_y2 = 0;

        det2_cell = -1;
        det2_x = -1;
        det2_y = -1;
        det2_obj = 0;
        det2_tx = 0;
        det2_ty = 0;
        det2_tw = 0;
        det2_th = 0;
        det2_score = 0;
        det2_x1 = 0;
        det2_y1 = 0;
        det2_x2 = 0;
        det2_y2 = 0;

        repeat (6) @(posedge sys_clk);
        sys_rst_n = 1'b1;

        repeat (5) @(posedge cam_pclk);
        cam_rst_n = 1'b1;

        // ============================================================
        // FRAME 1
        // ============================================================
        $display("");
        $display("[MF-SYSTEM] ===== FRAME 1 =====");
        send_frame(1);

        wait (detection_done_count == 1);

        check_detection_golden(1);

        det1_cell  = best_cell;
        det1_x     = best_x;
        det1_y     = best_y;
        det1_obj   = best_obj;
        det1_tx    = best_tx;
        det1_ty    = best_ty;
        det1_tw    = best_tw;
        det1_th    = best_th;
        det1_score = score_q8;
        det1_x1    = box_x1;
        det1_y1    = box_y1;
        det1_x2    = box_x2;
        det1_y2    = box_y2;

        $display(
            "[MF-SYSTEM] Detection 1: score=%0d bbox=(%0d,%0d)-(%0d,%0d)",
            score_q8, box_x1, box_y1, box_x2, box_y2
        );

        // The sys-domain frame has already been released before
        // inference_done/post-processing. Wait for release CDC to unlock
        // the camera side before starting another synthetic frame.
        wait (cam_frame_locked === 1'b0);
        repeat (4) @(posedge cam_pclk);

        // ============================================================
        // FRAME 2 -- NO RESET
        // ============================================================
        $display("");
        $display("[MF-SYSTEM] ===== FRAME 2, NO RESET =====");
        send_frame(2);

        wait (detection_done_count == 2);

        check_detection_golden(2);

        det2_cell  = best_cell;
        det2_x     = best_x;
        det2_y     = best_y;
        det2_obj   = best_obj;
        det2_tx    = best_tx;
        det2_ty    = best_ty;
        det2_tw    = best_tw;
        det2_th    = best_th;
        det2_score = score_q8;
        det2_x1    = box_x1;
        det2_y1    = box_y1;
        det2_x2    = box_x2;
        det2_y2    = box_y2;

        $display(
            "[MF-SYSTEM] Detection 2: score=%0d bbox=(%0d,%0d)-(%0d,%0d)",
            score_q8, box_x1, box_y1, box_x2, box_y2
        );

        // Let edge-counting monitors observe the final done pulse.
        @(posedge sys_clk);
        #1;

        if (frame_sent_count != 2) begin
            errors = errors + 1;
            $display("ERROR frames sent=%0d expected 2", frame_sent_count);
        end

        if (dvp_byte_count != TOTAL_DVP_BYTES) begin
            errors = errors + 1;
            $display(
                "ERROR DVP bytes=%0d expected %0d",
                dvp_byte_count, TOTAL_DVP_BYTES
            );
        end

        if (gray_pixel_count != TOTAL_GRAY) begin
            errors = errors + 1;
            $display(
                "ERROR gray pixels=%0d expected %0d",
                gray_pixel_count, TOTAL_GRAY
            );
        end

        if (cnn_done_count != 2) begin
            errors = errors + 1;
            $display("ERROR CNN done pulses=%0d expected 2", cnn_done_count);
        end

        if (inference_done_count != 2) begin
            errors = errors + 1;
            $display(
                "ERROR inference done pulses=%0d expected 2",
                inference_done_count
            );
        end

        if (detection_done_count != 2) begin
            errors = errors + 1;
            $display(
                "ERROR detection done pulses=%0d expected 2",
                detection_done_count
            );
        end

        if (cam_frame_error) begin
            errors = errors + 1;
            $display("ERROR: cam_frame_error asserted.");
        end

        // Both inputs are intentionally identical, so the two detection
        // snapshots must also be identical.
        if ((det1_cell  != det2_cell)  ||
            (det1_x     != det2_x)     ||
            (det1_y     != det2_y)     ||
            (det1_obj   != det2_obj)   ||
            (det1_tx    != det2_tx)    ||
            (det1_ty    != det2_ty)    ||
            (det1_tw    != det2_tw)    ||
            (det1_th    != det2_th)    ||
            (det1_score != det2_score) ||
            (det1_x1    != det2_x1)    ||
            (det1_y1    != det2_y1)    ||
            (det1_x2    != det2_x2)    ||
            (det1_y2    != det2_y2)) begin

            errors = errors + 1;
            $display("ERROR: detection 1 and detection 2 differ.");
        end

        $display("");
        $display("============================================================");
        $display("DVP -> CNN -> POSTPROCESS TWO-FRAME CONTINUOUS TEST");
        $display("============================================================");
        $display("Frames sent           : %0d / 2", frame_sent_count);
        $display("DVP bytes             : %0d / %0d", dvp_byte_count, TOTAL_DVP_BYTES);
        $display("Gray pixels           : %0d / %0d", gray_pixel_count, TOTAL_GRAY);
        $display("CNN done pulses       : %0d / 2", cnn_done_count);
        $display("Inference done pulses : %0d / 2", inference_done_count);
        $display("Detection done pulses : %0d / 2", detection_done_count);
        $display("Detection 1           : score=%0d bbox=(%0d,%0d)-(%0d,%0d)",
                 det1_score, det1_x1, det1_y1, det1_x2, det1_y2);
        $display("Detection 2           : score=%0d bbox=(%0d,%0d)-(%0d,%0d)",
                 det2_score, det2_x1, det2_y1, det2_x2, det2_y2);
        $display("Reset between frames  : NO");
        $display("Frame error           : %0d", cam_frame_error);
        $display("Errors                : %0d", errors);

        if ((errors == 0) &&
            (frame_sent_count == 2) &&
            (dvp_byte_count == TOTAL_DVP_BYTES) &&
            (gray_pixel_count == TOTAL_GRAY) &&
            (cnn_done_count == 2) &&
            (inference_done_count == 2) &&
            (detection_done_count == 2)) begin
            $display("PASS: two complete DVP frames are inferred and detected consecutively without reset.");
        end
        else begin
            $display("FAIL: continuous two-frame detection pipeline mismatch.");
        end

        $display("============================================================");
        $finish;
    end

    always @(posedge cam_pclk) begin
        #1;

        if (debug_dvp_byte_valid)
            dvp_byte_count = dvp_byte_count + 1;

        if (debug_gray_valid)
            gray_pixel_count = gray_pixel_count + 1;
    end

    always @(posedge sys_clk) begin
        sys_cycles = sys_cycles + 1;

        if (cnn_done)
            cnn_done_count = cnn_done_count + 1;

        if (inference_done)
            inference_done_count = inference_done_count + 1;

        if (detection_done)
            detection_done_count = detection_done_count + 1;

        if ((sys_cycles % 2000000) == 0) begin
            $display(
                "[MF-SYSTEM] progress cycles=%0d cnn_busy=%0d layer=%0d state=%0d detections=%0d",
                sys_cycles,
                cnn_busy,
                debug_layer,
                debug_state,
                detection_done_count
            );
        end

        if (sys_cycles > 12000000) begin
            $display("TIMEOUT: two-frame system exceeded 12M sys_clk cycles.");
            $finish;
        end
    end

endmodule
