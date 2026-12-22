`timescale 1ns/1ps

module tb_uav_gray96_cnn_system_v1;

    localparam integer INPUT_SIZE = 96 * 96;
    localparam integer HEAD_SIZE  = 5 * 24 * 24;

    reg cam_pclk;
    reg cam_rst_n;

    reg        gray_frame_start;
    reg        gray_frame_end;
    reg        gray_valid;
    reg [7:0]  gray_data;
    reg [11:0] gray_x;
    reg [11:0] gray_y;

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
    wire [2:0] debug_layer;
    wire [3:0] debug_state;

    reg [7:0] input_vec [0:INPUT_SIZE-1];
    reg [7:0] golden    [0:HEAD_SIZE-1];

    integer x;
    integer y;
    integer idx;
    integer errors;
    integer sys_cycles;
    integer inference_done_count;

    reg [2:0] last_layer;

    uav_gray96_cnn_system_v1 dut (
        .cam_pclk(cam_pclk),
        .cam_rst_n(cam_rst_n),

        .gray_frame_start(gray_frame_start),
        .gray_frame_end(gray_frame_end),
        .gray_valid(gray_valid),
        .gray_data(gray_data),
        .gray_x(gray_x),
        .gray_y(gray_y),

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
        .debug_layer(debug_layer),
        .debug_state(debug_state)
    );

    // Camera PCLK: 25 MHz
    always #20 cam_pclk = ~cam_pclk;

    // System/CNN clock: 50 MHz
    always #10 sys_clk = ~sys_clk;

    initial begin
        $readmemh("data/uav_v3_s1/input_u8.hex", input_vec);
        $readmemh("data/uav_v3_s1/head_s8.hex", golden);
    end

    task pulse_frame_start;
        begin
            @(negedge cam_pclk);
            gray_frame_start = 1'b1;

            @(negedge cam_pclk);
            gray_frame_start = 1'b0;
        end
    endtask

    task send_gray_pixel;
        input integer px;
        input integer py;
        input [7:0] value;
        begin
            gray_valid = 1'b1;
            gray_x     = px[11:0];
            gray_y     = py[11:0];
            gray_data  = value;

            @(negedge cam_pclk);
        end
    endtask

    task pulse_frame_end;
        begin
            gray_valid = 1'b0;
            gray_x     = 12'd0;
            gray_y     = 12'd0;
            gray_data  = 8'd0;

            @(negedge cam_pclk);
            gray_frame_end = 1'b1;

            @(negedge cam_pclk);
            gray_frame_end = 1'b0;
        end
    endtask

    initial begin
        cam_pclk = 1'b0;
        sys_clk  = 1'b0;

        cam_rst_n = 1'b0;
        sys_rst_n = 1'b0;

        gray_frame_start = 1'b0;
        gray_frame_end   = 1'b0;
        gray_valid       = 1'b0;
        gray_data        = 8'd0;
        gray_x           = 12'd0;
        gray_y           = 12'd0;

        out_re   = 1'b0;
        out_addr = 12'd0;

        errors = 0;
        sys_cycles = 0;
        inference_done_count = 0;
        last_layer = 3'd7;

        repeat (6) @(posedge sys_clk);
        sys_rst_n = 1'b1;

        repeat (4) @(posedge cam_pclk);
        cam_rst_n = 1'b1;

        // ------------------------------------------------------------
        // Feed the exact integer-golden CNN input as one 96x96
        // grayscale camera frame.
        // ------------------------------------------------------------
        $display("");
        $display("[SYSTEM] Sending 96x96 grayscale frame...");

        pulse_frame_start();

        idx = 0;
        for (y = 0; y < 96; y = y + 1) begin
            for (x = 0; x < 96; x = x + 1) begin
                send_gray_pixel(x, y, input_vec[idx]);
                idx = idx + 1;
            end
        end

        pulse_frame_end();

        $display("[SYSTEM] Camera frame sent.");

        // Wait until framebuffer -> loader -> CNN -> release completes.
        wait (inference_done === 1'b1);

        $display("[SYSTEM] CNN inference completed.");

        if (cam_frame_error) begin
            errors = errors + 1;
            $display("ERROR: framebuffer reported a camera-frame error.");
        end

        // ------------------------------------------------------------
        // Read final CNN head and compare against integer golden.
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

        // Let frame_release cross back into cam_pclk domain.
        repeat (8) @(posedge cam_pclk);

        $display("");
        $display("====================================================");
        $display("GRAY96 FRAMEBUFFER -> LOADER -> 4MAC CNN SYSTEM TEST");
        $display("====================================================");
        $display("Input pixels       : %0d / %0d", INPUT_SIZE, INPUT_SIZE);
        $display("Head outputs       : %0d / %0d", HEAD_SIZE, HEAD_SIZE);
        $display("Inference done     : %0d pulse(s)", inference_done_count);
        $display("System cycles      : %0d", sys_cycles);
        $display("Frame error        : %0d", cam_frame_error);
        $display("Errors             : %0d", errors);

        if ((errors == 0) && (inference_done_count == 1)) begin
            $display("PASS: framebuffer + loader + 4-MAC CNN exact end-to-end match.");
        end
        else begin
            $display("FAIL: integrated grayscale-to-CNN verification failed.");
        end

        $display("====================================================");
        $finish;
    end

    always @(posedge sys_clk) begin
        sys_cycles = sys_cycles + 1;

        if (inference_done)
            inference_done_count = inference_done_count + 1;

        if (cnn_busy && (debug_layer != last_layer)) begin
            case (debug_layer)
                3'd0: $display("[SYSTEM] CNN Layer 0: Conv1");
                3'd1: $display("[SYSTEM] CNN Layer 1: Conv2");
                3'd2: $display("[SYSTEM] CNN Layer 2: Conv3");
                3'd3: $display("[SYSTEM] CNN Layer 3: Conv4");
                3'd4: $display("[SYSTEM] CNN Layer 4: Head");
                default: ;
            endcase
            last_layer = debug_layer;
        end

        if ((sys_cycles % 1000000) == 0) begin
            $display(
                "[SYSTEM] progress: cycles=%0d busy=%0d layer=%0d state=%0d",
                sys_cycles, cnn_busy, debug_layer, debug_state
            );
        end

        if (sys_cycles > 7000000) begin
            $display("TIMEOUT: integrated system exceeded 7M sys_clk cycles.");
            $finish;
        end
    end

endmodule
