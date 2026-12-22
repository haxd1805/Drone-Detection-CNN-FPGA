`timescale 1ns/1ps

module tb_ov5640_init_ctrl_v1;

    // Lower clock in simulation so the 10-ms logical delay runs quickly.
    localparam integer TB_CLK_HZ  = 1_000_000;
    localparam integer TB_SCCB_HZ = 100_000;

    reg clk;
    reg rst_n;
    reg start;

    wire busy;
    wire done;
    wire error;

    wire sioc;
    wire siod_oe;
    wire siod_i;

    wire [4:0]  debug_index;
    wire        debug_write_pulse;
    wire [15:0] debug_reg_addr;
    wire [7:0]  debug_reg_data;
    wire [3:0]  debug_ack_bits;

    integer cycles;
    integer writes;
    integer errors;
    integer done_count;

    reg [15:0] exp_addr [0:10];
    reg [7:0]  exp_data [0:10];

    // ------------------------------------------------------------------------
    // Simple OV5640 ACK model.
    //
    // Whenever the master releases SIOD during an SCCB transaction, this
    // simulation slave pulls SIOD low. That produces ACK=0 for all ACK slots.
    // ------------------------------------------------------------------------
    assign siod_i = siod_oe ? 1'b0 : 1'b0;

    ov5640_init_ctrl_v1 #(
        .CLK_HZ(TB_CLK_HZ),
        .SCCB_HZ(TB_SCCB_HZ)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),

        .start(start),

        .busy(busy),
        .done(done),
        .error(error),

        .sioc(sioc),
        .siod_i(siod_i),
        .siod_oe(siod_oe),

        .debug_index(debug_index),
        .debug_write_pulse(debug_write_pulse),
        .debug_reg_addr(debug_reg_addr),
        .debug_reg_data(debug_reg_data),
        .debug_ack_bits(debug_ack_bits)
    );

    // 1 MHz clock.
    always #500 clk = ~clk;

    initial begin
        // Expected WRITE commands. The table also contains one delay command,
        // so there are 11 writes total.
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
        start = 1'b0;

        cycles = 0;
        writes = 0;
        errors = 0;
        done_count = 0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;

        repeat (3) @(posedge clk);

        @(negedge clk);
        start = 1'b1;

        @(negedge clk);
        start = 1'b0;

        wait (done === 1'b1);

        repeat (3) @(posedge clk);

        if (error) begin
            errors = errors + 1;
            $display("ERROR: init controller asserted error.");
        end

        if (writes != 11) begin
            errors = errors + 1;
            $display("ERROR: writes=%0d expected 11", writes);
        end

        if (done_count != 1) begin
            errors = errors + 1;
            $display("ERROR: done_count=%0d expected 1", done_count);
        end

        $display("");
        $display("============================================");
        $display("OV5640 INIT CONTROLLER TEST");
        $display("============================================");
        $display("Register writes : %0d / 11", writes);
        $display("Done pulses     : %0d / 1", done_count);
        $display("ACK samples     : %b", debug_ack_bits);
        $display("Controller error: %0d", error);
        $display("Cycles          : %0d", cycles);
        $display("TB errors       : %0d", errors);

        if ((writes == 11) &&
            (done_count == 1) &&
            (error == 0) &&
            (errors == 0)) begin
            $display("PASS: OV5640 init table -> SCCB sequence is correct.");
        end
        else begin
            $display("FAIL: OV5640 init-controller verification failed.");
        end

        $display("============================================");
        $finish;
    end

    always @(posedge clk) begin
        cycles = cycles + 1;

        if (debug_write_pulse) begin
            if (writes >= 11) begin
                errors = errors + 1;
                $display("ERROR: unexpected extra write 0x%04h <- 0x%02h",
                         debug_reg_addr, debug_reg_data);
            end
            else begin
                if ((debug_reg_addr !== exp_addr[writes]) ||
                    (debug_reg_data !== exp_data[writes])) begin
                    errors = errors + 1;
                    $display(
                        "ERROR write[%0d]: got 0x%04h <- 0x%02h, expected 0x%04h <- 0x%02h",
                        writes,
                        debug_reg_addr,
                        debug_reg_data,
                        exp_addr[writes],
                        exp_data[writes]
                    );
                end
            end

            writes = writes + 1;
        end

        if (done)
            done_count = done_count + 1;

        if (cycles > 50000) begin
            $display("TIMEOUT");
            $finish;
        end
    end

endmodule
