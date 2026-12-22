`timescale 1ns/1ps

module tb_uav_dvp_cnn_system_v1;

    localparam integer INPUT_SIZE = 96 * 96;
    localparam integer HEAD_SIZE  = 5 * 24 * 24;
    localparam integer DVP_BYTES  = INPUT_SIZE * 2; // YUV422 = 2 bytes/pixel

    reg cam_pclk;
    reg cam_rst_n;
    reg cam_vsync;
    reg cam_href;
    reg [7:0] cam_d;

    reg sys_clk;
    reg sys_rst_n;

    reg         out_re;
    reg [11:0]  out_addr;
    wire [7:0]  out_data;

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
    reg [7:0] golden    [0:HEAD_SIZE-1];

    integer x;
    integer y;
    integer idx;
    integer errors;

    integer dvp_byte_count;
    integer gray_pixel_count;
    integer inference_done_count;
    integer sys_cycles;

    reg [2:0] last_layer;

    uav_dvp_cnn_system_v1 dut (
        .cam_pclk(cam_pclk),
        .cam_rst_n(cam_rst_n),
        .cam_vsync(cam_vsync),
        .cam_href(cam_href),
        .cam_d(cam_d),

        .sys_clk(sys_clk),
        .sys_rst_n(sys_rst_n),

        .out_re(out_re),
        .out_addr(out_addr),
        .out_data(out_data),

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

    // FPGA system clock = 50 MHz.
    always #10 sys_clk = ~sys_clk;

    initial begin
        $readmemh("data/uav_v3_s1/input_u8.hex", input_vec);
        $readmemh("data/uav_v3_s1/head_s8.hex", golden);
    end

    // One DVP byte is held stable across one rising edge of cam_pclk.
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

            // Short horizontal blanking interval.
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

        out_re   = 1'b0;
        out_addr = 12'd0;

        errors = 0;
        dvp_byte_count = 0;
        gray_pixel_count = 0;
        inference_done_count = 0;
        sys_cycles = 0;
        last_layer = 3'd7;

        repeat (6) @(posedge sys_clk);
        sys_rst_n = 1'b1;

        repeat (5) @(posedge cam_pclk);
        cam_rst_n = 1'b1;

        // ------------------------------------------------------------
        // OV5640-like VSYNC interval.
        // This receiver interprets falling VSYNC as new-frame start.
        // ------------------------------------------------------------
        repeat (3) @(negedge cam_pclk);
        cam_vsync = 1'b1;

        repeat (4) @(negedge cam_pclk);
        cam_vsync = 1'b0;

        repeat (3) @(negedge cam_pclk);

        $display("");
        $display("[DVP-SYSTEM] Sending synthetic 96x96 YUV422 frame...");

        // ------------------------------------------------------------
        // 96x96 YUV422 frame:
        //   Y0 U0 Y1 V0
        // with neutral chroma U=V=0x80.
        //
        // The Y samples are exactly input_u8.hex, so the final CNN head
        // must exactly match head_s8.hex.
        // ------------------------------------------------------------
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

        // Vertical blanking / end of frame.
        repeat (2) @(negedge cam_pclk);
        cam_vsync = 1'b1;

        repeat (4) @(negedge cam_pclk);

        $display("[DVP-SYSTEM] Camera frame sent.");

        // ------------------------------------------------------------
        // Wait for framebuffer -> loader -> CNN -> release completion.
        // ------------------------------------------------------------
        wait (inference_done === 1'b1);

        $display("[DVP-SYSTEM] CNN inference completed.");

        if (cam_frame_error) begin
            errors = errors + 1;
            $display("ERROR: framebuffer reported a frame-size error.");
        end

        if (dvp_byte_count != DVP_BYTES) begin
            errors = errors + 1;
            $display(
                "ERROR: DVP byte count %0d, expected %0d",
                dvp_byte_count, DVP_BYTES
            );
        end

        if (gray_pixel_count != INPUT_SIZE) begin
            errors = errors + 1;
            $display(
                "ERROR: grayscale pixel count %0d, expected %0d",
                gray_pixel_count, INPUT_SIZE
            );
        end

        // ------------------------------------------------------------
        // Compare final head against integer golden.
        // ------------------------------------------------------------
        for (idx = 0; idx < HEAD_SIZE; idx = idx + 1) begin
            @(negedge sys_clk);
            out_re   = 1'b1;
            out_addr = idx[11:0];

            @(posedge sys_clk);
            #1;

            if (out_data !== golden[idx]) begin
                errors = errors + 1;

                if (errors <= 20) begin
                    $display(
                        "Mismatch [%0d]: RTL=0x%02h (%0d), GOLD=0x%02h (%0d)",
                        idx,
                        out_data,
                        $signed(out_data),
                        golden[idx],
                        $signed(golden[idx])
                    );
                end
            end
        end

        @(negedge sys_clk);
        out_re = 1'b0;

        repeat (8) @(posedge cam_pclk);

        $display("");
        $display("====================================================");
        $display("OV5640 DVP -> GRAY -> FRAMEBUFFER -> 4MAC CNN TEST");
        $display("====================================================");
        $display("DVP bytes          : %0d / %0d", dvp_byte_count, DVP_BYTES);
        $display("Gray pixels        : %0d / %0d", gray_pixel_count, INPUT_SIZE);
        $display("Head outputs       : %0d / %0d", HEAD_SIZE, HEAD_SIZE);
        $display("Inference done     : %0d pulse(s)", inference_done_count);
        $display("System cycles      : %0d", sys_cycles);
        $display("Frame error        : %0d", cam_frame_error);
        $display("Errors             : %0d", errors);

        if ((errors == 0) &&
            (dvp_byte_count == DVP_BYTES) &&
            (gray_pixel_count == INPUT_SIZE) &&
            (inference_done_count == 1)) begin
            $display("PASS: complete synthetic OV5640 DVP-to-CNN path is exact.");
        end
        else begin
            $display("FAIL: integrated OV5640 DVP-to-CNN verification failed.");
        end

        $display("====================================================");
        $finish;
    end

    // Camera-domain counters.
    always @(posedge cam_pclk) begin
        #1;

        if (debug_dvp_byte_valid)
            dvp_byte_count = dvp_byte_count + 1;

        if (debug_gray_valid)
            gray_pixel_count = gray_pixel_count + 1;
    end

    // System-domain status.
    always @(posedge sys_clk) begin
        sys_cycles = sys_cycles + 1;

        if (inference_done)
            inference_done_count = inference_done_count + 1;

        if (cnn_busy && (debug_layer != last_layer)) begin
            case (debug_layer)
                3'd0: $display("[DVP-SYSTEM] CNN Layer 0: Conv1");
                3'd1: $display("[DVP-SYSTEM] CNN Layer 1: Conv2");
                3'd2: $display("[DVP-SYSTEM] CNN Layer 2: Conv3");
                3'd3: $display("[DVP-SYSTEM] CNN Layer 3: Conv4");
                3'd4: $display("[DVP-SYSTEM] CNN Layer 4: Head");
                default: ;
            endcase
            last_layer = debug_layer;
        end

        if ((sys_cycles % 1000000) == 0) begin
            $display(
                "[DVP-SYSTEM] progress: cycles=%0d busy=%0d layer=%0d state=%0d",
                sys_cycles, cnn_busy, debug_layer, debug_state
            );
        end

        if (sys_cycles > 7000000) begin
            $display("TIMEOUT: DVP-to-CNN system exceeded 7M sys_clk cycles.");
            $finish;
        end
    end

endmodule
