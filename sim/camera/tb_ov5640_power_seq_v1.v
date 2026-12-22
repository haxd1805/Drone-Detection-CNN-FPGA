`timescale 1ns/1ps

module tb_ov5640_power_seq_v1;

    // Accelerated simulation:
    // 1 MHz => 1000 cycles/ms.
    localparam integer TB_CLK_HZ = 1_000_000;

    reg clk;
    reg rst_n;

    wire cam_xclk;
    wire cam_pwdn;
    wire cam_reset_n;
    wire init_start;
    wire camera_ready;

    integer cycles;
    integer errors;
    integer init_count;

    integer pwdn_low_cycle;
    integer reset_high_cycle;
    integer init_cycle;

    reg last_pwdn;
    reg last_reset_n;

    ov5640_power_seq_v1 #(
        .CLK_HZ(TB_CLK_HZ),
        .POWER_WAIT_MS(2),
        .RESET_WAIT_MS(2),
        .STARTUP_WAIT_MS(20)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),

        .cam_xclk(cam_xclk),
        .cam_pwdn(cam_pwdn),
        .cam_reset_n(cam_reset_n),

        .init_start(init_start),
        .camera_ready(camera_ready)
    );

    // 1 MHz test clock.
    always #500 clk = ~clk;

    initial begin
        clk   = 1'b0;
        rst_n = 1'b0;

        cycles = 0;
        errors = 0;
        init_count = 0;

        pwdn_low_cycle   = -1;
        reset_high_cycle = -1;
        init_cycle       = -1;

        last_pwdn    = 1'b1;
        last_reset_n = 1'b0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;

        wait (camera_ready === 1'b1);

        repeat (5) @(posedge clk);

        if (init_count != 1) begin
            errors = errors + 1;
            $display("ERROR: init_start pulses = %0d, expected 1", init_count);
        end

        if (pwdn_low_cycle < 0) begin
            errors = errors + 1;
            $display("ERROR: PWDN never went low.");
        end

        if (reset_high_cycle < 0) begin
            errors = errors + 1;
            $display("ERROR: RESETB never went high.");
        end

        if (init_cycle < 0) begin
            errors = errors + 1;
            $display("ERROR: init_start was never observed.");
        end

        if ((pwdn_low_cycle >= 0) &&
            (reset_high_cycle >= 0) &&
            (reset_high_cycle <= pwdn_low_cycle)) begin
            errors = errors + 1;
            $display("ERROR: RESETB released before/with PWDN release.");
        end

        if ((reset_high_cycle >= 0) &&
            (init_cycle >= 0) &&
            ((init_cycle - reset_high_cycle) < 20000)) begin
            errors = errors + 1;
            $display(
                "ERROR: startup delay too short: %0d cycles",
                init_cycle - reset_high_cycle
            );
        end

        $display("");
        $display("============================================");
        $display("OV5640 POWER/XCLK SEQUENCER TEST");
        $display("============================================");
        $display("PWDN low cycle   : %0d", pwdn_low_cycle);
        $display("RESETB high cycle: %0d", reset_high_cycle);
        $display("init_start cycle : %0d", init_cycle);
        $display("init_start pulses: %0d / 1", init_count);
        $display("camera_ready     : %0d", camera_ready);
        $display("Errors           : %0d", errors);

        if ((errors == 0) &&
            (init_count == 1) &&
            camera_ready) begin
            $display("PASS: OV5640 power/reset/init-start sequence is correct.");
        end
        else begin
            $display("FAIL: OV5640 power sequence verification failed.");
        end

        $display("============================================");
        $finish;
    end

    always @(posedge clk) begin
        cycles = cycles + 1;

        if (last_pwdn && !cam_pwdn && (pwdn_low_cycle < 0))
            pwdn_low_cycle = cycles;

        if (!last_reset_n && cam_reset_n && (reset_high_cycle < 0))
            reset_high_cycle = cycles;

        if (init_start) begin
            init_count = init_count + 1;
            if (init_cycle < 0)
                init_cycle = cycles;
        end

        last_pwdn    = cam_pwdn;
        last_reset_n = cam_reset_n;

        if (cycles > 30000) begin
            $display("TIMEOUT");
            $finish;
        end
    end

endmodule
