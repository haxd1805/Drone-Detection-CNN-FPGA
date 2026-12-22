`timescale 1ns/1ps

module tb_ov5640_control_top_v1;

    // Accelerated simulation.
    localparam integer TB_CLK_HZ  = 1_000_000;
    localparam integer TB_SCCB_HZ = 100_000;

    reg clk;
    reg rst_n;

    wire cam_xclk;
    wire cam_pwdn;
    wire cam_reset_n;

    wire cam_sioc;
    wire cam_siod_oe;
    wire cam_siod_i;

    wire init_busy;
    wire init_done_pulse;
    wire init_error;
    wire camera_config_done;

    wire        debug_init_start;
    wire [4:0]  debug_init_index;
    wire        debug_write_pulse;
    wire [15:0] debug_reg_addr;
    wire [7:0]  debug_reg_data;
    wire [3:0]  debug_ack_bits;

    integer cycles;
    integer errors;
    integer init_start_count;
    integer init_done_count;
    integer write_count;

    integer pwdn_low_cycle;
    integer reset_high_cycle;
    integer init_start_cycle;
    integer init_done_cycle;

    reg last_pwdn;
    reg last_reset_n;

    reg [15:0] exp_addr [0:10];
    reg [7:0]  exp_data [0:10];

    // Simple simulated OV5640:
    // Always ACK every SCCB ACK slot by pulling SIOD low.
    assign cam_siod_i = 1'b0;

    ov5640_control_top_v1 #(
        .CLK_HZ(TB_CLK_HZ),
        .SCCB_HZ(TB_SCCB_HZ),
        .POWER_WAIT_MS(2),
        .RESET_WAIT_MS(2),
        .STARTUP_WAIT_MS(20)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),

        .cam_xclk(cam_xclk),
        .cam_pwdn(cam_pwdn),
        .cam_reset_n(cam_reset_n),

        .cam_sioc(cam_sioc),
        .cam_siod_i(cam_siod_i),
        .cam_siod_oe(cam_siod_oe),

        .init_busy(init_busy),
        .init_done_pulse(init_done_pulse),
        .init_error(init_error),
        .camera_config_done(camera_config_done),

        .debug_init_start(debug_init_start),
        .debug_init_index(debug_init_index),
        .debug_write_pulse(debug_write_pulse),
        .debug_reg_addr(debug_reg_addr),
        .debug_reg_data(debug_reg_data),
        .debug_ack_bits(debug_ack_bits)
    );

    // 1 MHz simulation clock.
    always #500 clk = ~clk;

    initial begin
        exp_addr[0]  = 16'h3103; exp_data[0]  = 8'h11;
        exp_addr[1]  = 16'h3008; exp_data[1]  = 8'h82;
        exp_addr[2]  = 16'h3103; exp_data[2]  = 8'h03;
        exp_addr[3]  = 16'h4300; exp_data[3]  = 8'h30;
        exp_addr[4]  = 16'h501F; exp_data[4]  = 8'h00;
        exp_addr[5]  = 16'h3808; exp_data[5]  = 8'h00;
        exp_addr[6]  = 16'h3809; exp_data[6]  = 8'h60;
        exp_addr[7]  = 16'h380A; exp_data[7]  = 8'h00;
        exp_addr[8]  = 16'h380B; exp_data[8]  = 8'h60;
        exp_addr[9]  = 16'h3008; exp_data[9]  = 8'h02;
        exp_addr[10] = 16'h4202; exp_data[10] = 8'h00;
    end

    initial begin
        clk   = 1'b0;
        rst_n = 1'b0;

        cycles = 0;
        errors = 0;
        init_start_count = 0;
        init_done_count  = 0;
        write_count      = 0;

        pwdn_low_cycle    = -1;
        reset_high_cycle  = -1;
        init_start_cycle  = -1;
        init_done_cycle   = -1;

        last_pwdn    = 1'b1;
        last_reset_n = 1'b0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;

        wait (camera_config_done === 1'b1);

        repeat (5) @(posedge clk);

        if (init_error) begin
            errors = errors + 1;
            $display("ERROR: init_error asserted.");
        end

        if (init_start_count != 1) begin
            errors = errors + 1;
            $display("ERROR: init_start_count=%0d expected 1", init_start_count);
        end

        if (init_done_count != 1) begin
            errors = errors + 1;
            $display("ERROR: init_done_count=%0d expected 1", init_done_count);
        end

        if (write_count != 11) begin
            errors = errors + 1;
            $display("ERROR: write_count=%0d expected 11", write_count);
        end

        if ((pwdn_low_cycle < 0) ||
            (reset_high_cycle < 0) ||
            (init_start_cycle < 0) ||
            (init_done_cycle < 0)) begin
            errors = errors + 1;
            $display("ERROR: one or more expected sequence events were missing.");
        end

        if ((pwdn_low_cycle >= 0) &&
            (reset_high_cycle >= 0) &&
            (reset_high_cycle <= pwdn_low_cycle)) begin
            errors = errors + 1;
            $display("ERROR: RESETB released too early.");
        end

        if ((reset_high_cycle >= 0) &&
            (init_start_cycle >= 0) &&
            (init_start_cycle <= reset_high_cycle)) begin
            errors = errors + 1;
            $display("ERROR: init_start occurred before startup wait completed.");
        end

        if ((init_start_cycle >= 0) &&
            (init_done_cycle >= 0) &&
            (init_done_cycle <= init_start_cycle)) begin
            errors = errors + 1;
            $display("ERROR: init_done occurred before SCCB initialization.");
        end

        $display("");
        $display("================================================");
        $display("OV5640 CONTROL TOP TEST");
        $display("================================================");
        $display("PWDN low cycle     : %0d", pwdn_low_cycle);
        $display("RESETB high cycle  : %0d", reset_high_cycle);
        $display("init_start cycle   : %0d", init_start_cycle);
        $display("init_done cycle    : %0d", init_done_cycle);
        $display("Register writes    : %0d / 11", write_count);
        $display("init_start pulses  : %0d / 1", init_start_count);
        $display("init_done pulses   : %0d / 1", init_done_count);
        $display("ACK samples        : %b", debug_ack_bits);
        $display("camera_config_done : %0d", camera_config_done);
        $display("init_error         : %0d", init_error);
        $display("TB errors          : %0d", errors);

        if ((errors == 0) &&
            (write_count == 11) &&
            (init_start_count == 1) &&
            (init_done_count == 1) &&
            camera_config_done &&
            !init_error) begin
            $display("PASS: power/reset/XCLK + SCCB initialization integration is correct.");
        end
        else begin
            $display("FAIL: OV5640 control-top integration failed.");
        end

        $display("================================================");
        $finish;
    end

    always @(posedge clk) begin
        cycles = cycles + 1;

        if (last_pwdn && !cam_pwdn && (pwdn_low_cycle < 0))
            pwdn_low_cycle = cycles;

        if (!last_reset_n && cam_reset_n && (reset_high_cycle < 0))
            reset_high_cycle = cycles;

        if (debug_init_start) begin
            init_start_count = init_start_count + 1;
            if (init_start_cycle < 0)
                init_start_cycle = cycles;
        end

        if (debug_write_pulse) begin
            if (write_count >= 11) begin
                errors = errors + 1;
                $display("ERROR: unexpected extra SCCB write.");
            end
            else begin
                if ((debug_reg_addr !== exp_addr[write_count]) ||
                    (debug_reg_data !== exp_data[write_count])) begin
                    errors = errors + 1;
                    $display(
                        "ERROR write[%0d]: got 0x%04h <- 0x%02h expected 0x%04h <- 0x%02h",
                        write_count,
                        debug_reg_addr,
                        debug_reg_data,
                        exp_addr[write_count],
                        exp_data[write_count]
                    );
                end
            end

            write_count = write_count + 1;
        end

        if (init_done_pulse) begin
            init_done_count = init_done_count + 1;
            if (init_done_cycle < 0)
                init_done_cycle = cycles;
        end

        last_pwdn    = cam_pwdn;
        last_reset_n = cam_reset_n;

        if (cycles > 100000) begin
            $display("TIMEOUT");
            $finish;
        end
    end

endmodule
