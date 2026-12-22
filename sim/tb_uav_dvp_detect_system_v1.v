`timescale 1ns/1ps

module tb_uav_dvp_detect_system_v1;

    localparam integer INPUT_SIZE = 96 * 96;
    localparam integer DVP_BYTES  = INPUT_SIZE * 2;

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

    integer dvp_byte_count;
    integer gray_pixel_count;
    integer inference_done_count;
    integer detection_done_count;
    integer sys_cycles;

    reg [2:0] last_layer;

    uav_dvp_detect_system_v1 dut (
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

    initial begin
        cam_pclk = 1'b0;
        sys_clk  = 1'b0;

        cam_rst_n = 1'b0;
        sys_rst_n = 1'b0;

        cam_vsync = 1'b0;
        cam_href  = 1'b0;
        cam_d     = 8'h00;

        errors = 0;

        dvp_byte_count      = 0;
        gray_pixel_count    = 0;
        inference_done_count = 0;
        detection_done_count = 0;
        sys_cycles          = 0;

        last_layer = 3'd7;

        repeat (6) @(posedge sys_clk);
        sys_rst_n = 1'b1;

        repeat (5) @(posedge cam_pclk);
        cam_rst_n = 1'b1;

        // ------------------------------------------------------------
        // Synthetic OV5640-like frame.
        // Falling VSYNC is interpreted as frame start by the verified RX.
        // ------------------------------------------------------------
        repeat (3) @(negedge cam_pclk);
        cam_vsync = 1'b1;

        repeat (4) @(negedge cam_pclk);
        cam_vsync = 1'b0;

        repeat (3) @(negedge cam_pclk);

        $display("");
        $display("[DETECT-SYSTEM] Sending synthetic 96x96 YUV422 frame...");

        for (y = 0; y < 96; y = y + 1) begin
            for (x = 0; x < 96; x = x + 2) begin
                idx = y*96 + x;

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

        $display("[DETECT-SYSTEM] Camera frame sent.");

        // ------------------------------------------------------------
        // Wait all the way through CNN + post-processing.
        // ------------------------------------------------------------
        wait (detection_done === 1'b1);
        #1;

        $display("[DETECT-SYSTEM] Detection post-processing completed.");

        // ------------------------------------------------------------
        // Pipeline checks
        // ------------------------------------------------------------
        if (cam_frame_error) begin
            errors = errors + 1;
            $display("ERROR: framebuffer reported frame error.");
        end

        if (dvp_byte_count != DVP_BYTES) begin
            errors = errors + 1;
            $display(
                "ERROR DVP bytes: got %0d expected %0d",
                dvp_byte_count, DVP_BYTES
            );
        end

        if (gray_pixel_count != INPUT_SIZE) begin
            errors = errors + 1;
            $display(
                "ERROR gray pixels: got %0d expected %0d",
                gray_pixel_count, INPUT_SIZE
            );
        end

        if (inference_done_count != 1) begin
            errors = errors + 1;
            $display(
                "ERROR inference_done pulses: got %0d expected 1",
                inference_done_count
            );
        end

        // detection_done_count is incremented at the active edge where the
        // pulse becomes visible; allow one extra edge before checking it.
        @(posedge sys_clk);
        #1;

        if (detection_done_count != 1) begin
            errors = errors + 1;
            $display(
                "ERROR detection_done pulses: got %0d expected 1",
                detection_done_count
            );
        end

        // ------------------------------------------------------------
        // Exact golden post-processing result
        // ------------------------------------------------------------
        if (best_cell !== 10'd449) begin
            errors = errors + 1;
            $display("ERROR best_cell: got %0d expected 449", best_cell);
        end

        if ((best_x !== 5'd17) || (best_y !== 5'd18)) begin
            errors = errors + 1;
            $display(
                "ERROR grid: got (%0d,%0d) expected (17,18)",
                best_x, best_y
            );
        end

        if ((best_obj !== 8'sd14) ||
            (best_tx  !== 8'sd0)  ||
            (best_ty  !== -8'sd1) ||
            (best_tw  !== -8'sd11)||
            (best_th  !== -8'sd11)) begin
            errors = errors + 1;
            $display(
                "ERROR raw best: got %0d,%0d,%0d,%0d,%0d",
                best_obj, best_tx, best_ty, best_tw, best_th
            );
        end

        if (!detected) begin
            errors = errors + 1;
            $display("ERROR detected=0 expected 1.");
        end

        if (score_q8 !== 8'd249) begin
            errors = errors + 1;
            $display("ERROR score_q8: got %0d expected 249", score_q8);
        end

        if ((box_x1 !== 7'd68) ||
            (box_y1 !== 7'd71) ||
            (box_x2 !== 7'd72) ||
            (box_y2 !== 7'd76)) begin
            errors = errors + 1;
            $display(
                "ERROR bbox: got (%0d,%0d)-(%0d,%0d), expected (68,71)-(72,76)",
                box_x1, box_y1, box_x2, box_y2
            );
        end

        $display("");
        $display("========================================================");
        $display("OV5640 DVP -> CNN -> POSTPROCESS DETECTION TEST");
        $display("========================================================");
        $display("DVP bytes            : %0d / %0d", dvp_byte_count, DVP_BYTES);
        $display("Gray pixels          : %0d / %0d", gray_pixel_count, INPUT_SIZE);
        $display("Inference done       : %0d / 1", inference_done_count);
        $display("Detection done       : %0d / 1", detection_done_count);
        $display("Best cell            : %0d", best_cell);
        $display("Best grid x,y        : (%0d,%0d)", best_x, best_y);
        $display("obj,tx,ty,tw,th      : %0d,%0d,%0d,%0d,%0d",
                 best_obj, best_tx, best_ty, best_tw, best_th);
        $display("Detected             : %0d", detected);
        $display("Score q8             : %0d / 255", score_q8);
        $display("BBox xyxy @96px      : (%0d,%0d)-(%0d,%0d)",
                 box_x1, box_y1, box_x2, box_y2);
        $display("System cycles        : %0d", sys_cycles);
        $display("Frame error          : %0d", cam_frame_error);
        $display("Errors               : %0d", errors);

        if ((errors == 0) &&
            (dvp_byte_count == DVP_BYTES) &&
            (gray_pixel_count == INPUT_SIZE) &&
            (inference_done_count == 1) &&
            (detection_done_count == 1)) begin
            $display("PASS: complete synthetic DVP-to-detection path is exact.");
        end
        else begin
            $display("FAIL: DVP-to-detection integration mismatch.");
        end

        $display("========================================================");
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

        if (inference_done)
            inference_done_count = inference_done_count + 1;

        if (detection_done)
            detection_done_count = detection_done_count + 1;

        if (cnn_busy && (debug_layer != last_layer)) begin
            case (debug_layer)
                3'd0: $display("[DETECT-SYSTEM] CNN Layer 0: Conv1");
                3'd1: $display("[DETECT-SYSTEM] CNN Layer 1: Conv2");
                3'd2: $display("[DETECT-SYSTEM] CNN Layer 2: Conv3");
                3'd3: $display("[DETECT-SYSTEM] CNN Layer 3: Conv4");
                3'd4: $display("[DETECT-SYSTEM] CNN Layer 4: Head");
                default: ;
            endcase

            last_layer = debug_layer;
        end

        if ((sys_cycles % 1000000) == 0) begin
            $display(
                "[DETECT-SYSTEM] progress: cycles=%0d busy=%0d layer=%0d state=%0d pp_busy=%0d",
                sys_cycles,
                cnn_busy,
                debug_layer,
                debug_state,
                detection_busy
            );
        end

        if (sys_cycles > 7000000) begin
            $display("TIMEOUT: DVP-to-detection system exceeded 7M sys_clk cycles.");
            $finish;
        end
    end

endmodule
