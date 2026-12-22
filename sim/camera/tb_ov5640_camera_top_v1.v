`timescale 1ns/1ps

module tb_ov5640_camera_top_v1;

    localparam integer TB_CLK_HZ   = 1_000_000;
    localparam integer TB_SCCB_HZ  = 100_000;
    localparam integer FRAME_PIXELS = 9216;
    localparam integer DVP_BYTES    = 18432;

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

    wire       frame_ready;
    wire       frame_available;
    reg        frame_release;

    reg        fb_rd_en;
    reg [13:0] fb_rd_addr;
    wire [7:0] fb_rd_data;

    wire camera_config_done;
    wire init_busy;
    wire init_done_pulse;
    wire init_error;
    wire cam_frame_locked;
    wire cam_frame_error;

    wire debug_dvp_byte_valid;
    wire debug_gray_valid;
    wire [4:0]  debug_init_index;
    wire        debug_write_pulse;
    wire [15:0] debug_reg_addr;
    wire [7:0]  debug_reg_data;
    wire [3:0]  debug_ack_bits;

    reg [7:0] input_vec [0:FRAME_PIXELS-1];

    integer x;
    integer y;
    integer idx;
    integer errors;

    integer write_count;
    integer init_done_count;
    integer frame_ready_count;
    integer dvp_byte_count;
    integer gray_pixel_count;

    // Simulated camera ACKs every SCCB transfer.
    assign cam_siod_i = 1'b0;

    ov5640_camera_top_v1 #(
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

        .frame_ready(frame_ready),
        .frame_available(frame_available),
        .frame_release(frame_release),

        .fb_rd_en(fb_rd_en),
        .fb_rd_addr(fb_rd_addr),
        .fb_rd_data(fb_rd_data),

        .camera_config_done(camera_config_done),
        .init_busy(init_busy),
        .init_done_pulse(init_done_pulse),
        .init_error(init_error),
        .cam_frame_locked(cam_frame_locked),
        .cam_frame_error(cam_frame_error),

        .debug_dvp_byte_valid(debug_dvp_byte_valid),
        .debug_gray_valid(debug_gray_valid),
        .debug_init_index(debug_init_index),
        .debug_write_pulse(debug_write_pulse),
        .debug_reg_addr(debug_reg_addr),
        .debug_reg_data(debug_reg_data),
        .debug_ack_bits(debug_ack_bits)
    );

    // Accelerated system/control clock = 1 MHz.
    always #500 sys_clk = ~sys_clk;

    // Independent camera PCLK = 5 MHz.
    always #100 cam_pclk = ~cam_pclk;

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
        sys_clk = 1'b0;
        cam_pclk = 1'b0;
        rst_n = 1'b0;

        cam_vsync = 1'b0;
        cam_href  = 1'b0;
        cam_d     = 8'h00;

        frame_release = 1'b0;
        fb_rd_en       = 1'b0;
        fb_rd_addr     = 14'd0;

        errors = 0;
        write_count = 0;
        init_done_count = 0;
        frame_ready_count = 0;
        dvp_byte_count = 0;
        gray_pixel_count = 0;

        repeat (5) @(posedge sys_clk);
        rst_n = 1'b1;

        // ------------------------------------------------------------
        // Wait for power/reset/SCCB init to finish.
        // ------------------------------------------------------------
        wait (camera_config_done === 1'b1);

        $display("");
        $display("[CAM-TOP] Camera configuration complete.");

        if (init_error) begin
            errors = errors + 1;
            $display("ERROR: init_error asserted.");
        end

        // Allow camera_config_done to cross into cam_pclk domain.
        repeat (5) @(posedge cam_pclk);

        // ------------------------------------------------------------
        // Generate one synthetic OV5640 YUYV frame.
        // VSYNC high interval, then falling edge starts frame.
        // ------------------------------------------------------------
        repeat (3) @(negedge cam_pclk);
        cam_vsync = 1'b1;

        repeat (4) @(negedge cam_pclk);
        cam_vsync = 1'b0;

        repeat (3) @(negedge cam_pclk);

        $display("[CAM-TOP] Sending 96x96 YUYV DVP frame...");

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

        $display("[CAM-TOP] DVP frame sent.");

        // ------------------------------------------------------------
        // Wait for the complete 96x96 frame to cross into sys_clk domain.
        // ------------------------------------------------------------
        wait (frame_available === 1'b1);

        repeat (3) @(posedge sys_clk);

        if (cam_frame_error) begin
            errors = errors + 1;
            $display("ERROR: cam_frame_error asserted.");
        end

        if (!cam_frame_locked) begin
            errors = errors + 1;
            $display("ERROR: framebuffer not locked after complete frame.");
        end

        if (dvp_byte_count != DVP_BYTES) begin
            errors = errors + 1;
            $display(
                "ERROR: DVP bytes=%0d expected %0d",
                dvp_byte_count, DVP_BYTES
            );
        end

        if (gray_pixel_count != FRAME_PIXELS) begin
            errors = errors + 1;
            $display(
                "ERROR: gray pixels=%0d expected %0d",
                gray_pixel_count, FRAME_PIXELS
            );
        end

        // ------------------------------------------------------------
        // Read and verify all 9216 grayscale framebuffer bytes.
        // ------------------------------------------------------------
        for (idx = 0; idx < FRAME_PIXELS; idx = idx + 1) begin
            @(negedge sys_clk);
            fb_rd_en   = 1'b1;
            fb_rd_addr = idx[13:0];

            @(posedge sys_clk);
            #1;

            if (fb_rd_data !== input_vec[idx]) begin
                errors = errors + 1;

                if (errors <= 20) begin
                    $display(
                        "ERROR fb[%0d]: got 0x%02h expected 0x%02h",
                        idx, fb_rd_data, input_vec[idx]
                    );
                end
            end
        end

        @(negedge sys_clk);
        fb_rd_en = 1'b0;

        // Release the buffer.
        @(negedge sys_clk);
        frame_release = 1'b1;

        @(negedge sys_clk);
        frame_release = 1'b0;

        wait (frame_available === 1'b0);

        repeat (8) @(posedge cam_pclk);

        if (cam_frame_locked) begin
            errors = errors + 1;
            $display("ERROR: framebuffer remained locked after release.");
        end

        $display("");
        $display("====================================================");
        $display("OV5640 COMPLETE CAMERA SUBSYSTEM TEST");
        $display("====================================================");
        $display("SCCB writes        : %0d / 11", write_count);
        $display("Init done pulses   : %0d / 1", init_done_count);
        $display("camera_config_done : %0d", camera_config_done);
        $display("DVP bytes          : %0d / %0d", dvp_byte_count, DVP_BYTES);
        $display("Gray pixels        : %0d / %0d", gray_pixel_count, FRAME_PIXELS);
        $display("Framebuffer bytes  : %0d / %0d checked", FRAME_PIXELS, FRAME_PIXELS);
        $display("frame_ready pulses : %0d / 1", frame_ready_count);
        $display("Frame error        : %0d", cam_frame_error);
        $display("Init error         : %0d", init_error);
        $display("TB errors          : %0d", errors);

        if ((errors == 0) &&
            (write_count == 11) &&
            (init_done_count == 1) &&
            (dvp_byte_count == DVP_BYTES) &&
            (gray_pixel_count == FRAME_PIXELS) &&
            (frame_ready_count == 1) &&
            camera_config_done &&
            !init_error &&
            !cam_frame_error) begin
            $display("PASS: complete OV5640 control + DVP + grayscale + framebuffer path is correct.");
        end
        else begin
            $display("FAIL: OV5640 camera-subsystem integration failed.");
        end

        $display("====================================================");
        $finish;
    end

    always @(posedge sys_clk) begin
        if (debug_write_pulse)
            write_count = write_count + 1;

        if (init_done_pulse)
            init_done_count = init_done_count + 1;

        if (frame_ready)
            frame_ready_count = frame_ready_count + 1;
    end

    always @(posedge cam_pclk) begin
        #1;

        if (debug_dvp_byte_valid)
            dvp_byte_count = dvp_byte_count + 1;

        if (debug_gray_valid)
            gray_pixel_count = gray_pixel_count + 1;
    end

    initial begin
        #200000000; // 200 ms simulation timeout
        $display("TIMEOUT");
        $finish;
    end

endmodule
