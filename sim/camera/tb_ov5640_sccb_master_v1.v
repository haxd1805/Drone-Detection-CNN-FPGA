`timescale 1ns/1ps

module tb_ov5640_sccb_master;

    reg clk;
    reg rst_n;
    reg start;

    reg  [15:0] reg_addr;
    reg  [7:0]  wr_data;

    wire busy;
    wire done;
    wire sioc;
    wire siod_oe;
    wire [3:0] ack_bits;

    // Simulated shared SIOD line.
    // The master can only pull it low. During ACK slots, this simple
    // camera model pulls it low too.
    reg camera_ack_low;
    wire siod_line =
        (siod_oe || camera_ack_low) ? 1'b0 : 1'b1;

    integer cycles;
    integer saw_busy;
    integer saw_done;

    ov5640_sccb_master #(
        .CLK_HZ(50_000_000),
        .SCCB_HZ(100_000)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),

        .start(start),
        .reg_addr(reg_addr),
        .wr_data(wr_data),

        .busy(busy),
        .done(done),

        .sioc(sioc),
        .siod_i(siod_line),
        .siod_oe(siod_oe),

        .ack_bits(ack_bits)
    );

    always #10 clk = ~clk; // 50 MHz

    // Very small ACK model:
    // whenever SIOC is low and the master has released SIOD while busy,
    // pull SIOD low. This is enough to exercise ACK sampling.
    always @* begin
        camera_ack_low = busy && !siod_oe && !sioc;
    end

    initial begin
        clk      = 1'b0;
        rst_n    = 1'b0;
        start    = 1'b0;
        reg_addr = 16'h3008;
        wr_data  = 8'h82;

        cycles   = 0;
        saw_busy = 0;
        saw_done = 0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;

        repeat (3) @(posedge clk);

        @(negedge clk);
        start = 1'b1;

        @(negedge clk);
        start = 1'b0;

        wait (done === 1'b1);

        if (busy)
            $display("ERROR: busy still high when done asserted.");

        $display("");
        $display("============================================");
        $display("OV5640 SCCB MASTER TEST");
        $display("============================================");
        $display("Register write : 0x%04h <- 0x%02h", reg_addr, wr_data);
        $display("ACK samples    : %b", ack_bits);
        $display("Cycles         : %0d", cycles);

        if (saw_busy && (ack_bits == 4'b0000)) begin
            $display("PASS: SCCB write transaction completed.");
        end
        else begin
            $display("FAIL: SCCB transaction/ACK check failed.");
        end

        $display("============================================");
        $finish;
    end

    always @(posedge clk) begin
        cycles <= cycles + 1;

        if (busy)
            saw_busy <= 1;

        if (done)
            saw_done <= 1;

        if (cycles > 100000) begin
            $display("TIMEOUT");
            $finish;
        end
    end

endmodule
