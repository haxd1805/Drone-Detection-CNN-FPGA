`timescale 1ns/1ps

module tb_ov5640_dvp_rx_v1;

    reg pclk;
    reg rst_n;

    reg       vsync;
    reg       href;
    reg [7:0] d;

    wire       frame_active;
    wire       frame_start;
    wire       frame_end;
    wire       line_start;
    wire       line_end;
    wire       byte_valid;
    wire [7:0] byte_data;
    wire [11:0] byte_x;
    wire [11:0] line_y;

    integer errors;
    integer rx_count;
    integer frame_start_count;
    integer frame_end_count;
    integer line_start_count;
    integer line_end_count;

    reg [7:0] expected [0:23];

    integer i;
    integer row;
    integer col;

    ov5640_dvp_rx_v1 dut (
        .pclk(pclk),
        .rst_n(rst_n),

        .vsync(vsync),
        .href(href),
        .d(d),

        .frame_active(frame_active),
        .frame_start(frame_start),
        .frame_end(frame_end),

        .line_start(line_start),
        .line_end(line_end),

        .byte_valid(byte_valid),
        .byte_data(byte_data),
        .byte_x(byte_x),
        .line_y(line_y)
    );

    // 25 MHz simulated camera pixel clock.
    always #20 pclk = ~pclk;

    task send_byte;
        input [7:0] value;
        begin
            @(negedge pclk);
            d = value;
            href = 1'b1;
        end
    endtask

    task end_line;
        begin
            @(negedge pclk);
            href = 1'b0;
            d = 8'h00;

            // Give the receiver two PCLK cycles between lines.
            repeat (2) @(negedge pclk);
        end
    endtask

    initial begin
        for (i = 0; i < 24; i = i + 1)
            expected[i] = 8'h20 + i;

        pclk  = 1'b0;
        rst_n = 1'b0;
        vsync = 1'b0;
        href  = 1'b0;
        d     = 8'h00;

        errors = 0;
        rx_count = 0;
        frame_start_count = 0;
        frame_end_count = 0;
        line_start_count = 0;
        line_end_count = 0;

        repeat (5) @(posedge pclk);
        rst_n = 1'b1;

        // Initial VSYNC active period.
        repeat (3) @(negedge pclk);
        vsync = 1'b1;

        repeat (4) @(negedge pclk);

        // Falling VSYNC starts the frame.
        vsync = 1'b0;

        repeat (3) @(negedge pclk);

        // Simulate 3 lines, each with 8 valid DVP bytes.
        for (row = 0; row < 3; row = row + 1) begin
            for (col = 0; col < 8; col = col + 1) begin
                send_byte(8'h20 + row*8 + col);
            end
            end_line();
        end

        // End frame by asserting VSYNC.
        @(negedge pclk);
        vsync = 1'b1;

        repeat (4) @(posedge pclk);

        $display("");
        $display("============================================");
        $display("OV5640 DVP RECEIVER TEST");
        $display("============================================");
        $display("Received bytes : %0d / 24", rx_count);
        $display("Frame starts   : %0d", frame_start_count);
        $display("Frame ends     : %0d", frame_end_count);
        $display("Line starts    : %0d / 3", line_start_count);
        $display("Line ends      : %0d / 3", line_end_count);
        $display("Errors         : %0d", errors);

        if ((rx_count == 24) &&
            (frame_start_count == 1) &&
            (frame_end_count >= 1) &&
            (line_start_count == 3) &&
            (line_end_count == 3) &&
            (errors == 0)) begin
            $display("PASS: DVP byte capture and sync detection are correct.");
        end
        else begin
            $display("FAIL: DVP receiver check failed.");
        end

        $display("============================================");
        $finish;
    end

    always @(posedge pclk) begin
        #1;

        if (frame_start)
            frame_start_count = frame_start_count + 1;

        if (frame_end)
            frame_end_count = frame_end_count + 1;

        if (line_start)
            line_start_count = line_start_count + 1;

        if (line_end)
            line_end_count = line_end_count + 1;

        if (byte_valid) begin
            if (rx_count >= 24) begin
                errors = errors + 1;
                $display("ERROR: received unexpected extra byte 0x%02h", byte_data);
            end
            else if (byte_data !== expected[rx_count]) begin
                errors = errors + 1;
                $display(
                    "ERROR byte[%0d]: got 0x%02h, expected 0x%02h",
                    rx_count, byte_data, expected[rx_count]
                );
            end

            // Check coordinates for the current valid byte.
            if (byte_x !== ((rx_count % 8) + 1)) begin
                errors = errors + 1;
                $display(
                    "ERROR byte_x at byte[%0d]: got %0d, expected %0d",
                    rx_count, byte_x, (rx_count % 8) + 1
                );
            end

            if (line_y !== (rx_count / 8)) begin
                errors = errors + 1;
                $display(
                    "ERROR line_y at byte[%0d]: got %0d, expected %0d",
                    rx_count, line_y, rx_count / 8
                );
            end

            rx_count = rx_count + 1;
        end
    end

endmodule
