`timescale 1ns/1ps

module tb_ov5640_yuv422_gray_v1;

    reg pclk;
    reg rst_n;

    reg frame_start;
    reg frame_end;
    reg line_start;
    reg line_end;

    reg byte_valid;
    reg [7:0] byte_data;

    wire gray_valid;
    wire [7:0] gray_data;
    wire [11:0] gray_x;
    wire [11:0] gray_y;

    wire gray_frame_start;
    wire gray_frame_end;
    wire gray_line_start;
    wire gray_line_end;

    integer errors;
    integer gray_count;
    integer frame_start_count;
    integer frame_end_count;
    integer line_start_count;
    integer line_end_count;

    integer i;

    reg [7:0] expected_y [0:7];

    ov5640_yuv422_gray_v1 #(
        .X_W(12),
        .Y_W(12),
        .Y_BYTE_PARITY(0) // YUYV-like stream: Y at even byte positions
    ) dut (
        .pclk(pclk),
        .rst_n(rst_n),

        .frame_start(frame_start),
        .frame_end(frame_end),
        .line_start(line_start),
        .line_end(line_end),

        .byte_valid(byte_valid),
        .byte_data(byte_data),

        .gray_valid(gray_valid),
        .gray_data(gray_data),
        .gray_x(gray_x),
        .gray_y(gray_y),

        .gray_frame_start(gray_frame_start),
        .gray_frame_end(gray_frame_end),
        .gray_line_start(gray_line_start),
        .gray_line_end(gray_line_end)
    );

    always #20 pclk = ~pclk; // 25 MHz

    task pulse_frame_start;
        begin
            @(negedge pclk);
            frame_start = 1'b1;
            @(negedge pclk);
            frame_start = 1'b0;
        end
    endtask

    task pulse_frame_end;
        begin
            @(negedge pclk);
            frame_end = 1'b1;
            @(negedge pclk);
            frame_end = 1'b0;
        end
    endtask

    task start_line;
        begin
            @(negedge pclk);
            line_start = 1'b1;
        end
    endtask

    task send_byte;
        input [7:0] value;
        begin
            byte_valid = 1'b1;
            byte_data  = value;
            @(negedge pclk);
            line_start = 1'b0;
        end
    endtask

    task stop_bytes;
        begin
            byte_valid = 1'b0;
            byte_data  = 8'h00;
        end
    endtask

    task finish_line;
        begin
            stop_bytes();
            line_end = 1'b1;
            @(negedge pclk);
            line_end = 1'b0;
            @(negedge pclk);
        end
    endtask

    initial begin
        // 2 lines x 4 pixels:
        expected_y[0] = 8'h11;
        expected_y[1] = 8'h22;
        expected_y[2] = 8'h33;
        expected_y[3] = 8'h44;
        expected_y[4] = 8'h55;
        expected_y[5] = 8'h66;
        expected_y[6] = 8'h77;
        expected_y[7] = 8'h88;

        pclk        = 1'b0;
        rst_n       = 1'b0;

        frame_start = 1'b0;
        frame_end   = 1'b0;
        line_start  = 1'b0;
        line_end    = 1'b0;

        byte_valid  = 1'b0;
        byte_data   = 8'h00;

        errors = 0;
        gray_count = 0;
        frame_start_count = 0;
        frame_end_count = 0;
        line_start_count = 0;
        line_end_count = 0;

        repeat (5) @(posedge pclk);
        rst_n = 1'b1;

        // -----------------------------
        // Frame start
        // -----------------------------
        pulse_frame_start();

        // -----------------------------
        // Line 0:
        // Y0 U0 Y1 V0 Y2 U1 Y3 V1
        // -----------------------------
        start_line();

        send_byte(8'h11); // Y0
        send_byte(8'hA0); // U0
        send_byte(8'h22); // Y1
        send_byte(8'hB0); // V0
        send_byte(8'h33); // Y2
        send_byte(8'hA1); // U1
        send_byte(8'h44); // Y3
        send_byte(8'hB1); // V1

        finish_line();

        // -----------------------------
        // Line 1
        // -----------------------------
        start_line();

        send_byte(8'h55); // Y0
        send_byte(8'hC0); // U0
        send_byte(8'h66); // Y1
        send_byte(8'hD0); // V0
        send_byte(8'h77); // Y2
        send_byte(8'hC1); // U1
        send_byte(8'h88); // Y3
        send_byte(8'hD1); // V1

        finish_line();

        pulse_frame_end();

        repeat (4) @(posedge pclk);

        $display("");
        $display("============================================");
        $display("OV5640 YUV422 -> GRAYSCALE TEST");
        $display("============================================");
        $display("Gray pixels    : %0d / 8", gray_count);
        $display("Frame starts   : %0d / 1", frame_start_count);
        $display("Frame ends     : %0d / 1", frame_end_count);
        $display("Line starts    : %0d / 2", line_start_count);
        $display("Line ends      : %0d / 2", line_end_count);
        $display("Errors         : %0d", errors);

        if ((gray_count == 8) &&
            (frame_start_count == 1) &&
            (frame_end_count == 1) &&
            (line_start_count == 2) &&
            (line_end_count == 2) &&
            (errors == 0)) begin
            $display("PASS: YUV422 Y-channel extraction is correct.");
        end
        else begin
            $display("FAIL: YUV422 grayscale extraction failed.");
        end

        $display("============================================");
        $finish;
    end

    always @(posedge pclk) begin
        #1;

        if (gray_frame_start)
            frame_start_count = frame_start_count + 1;

        if (gray_frame_end)
            frame_end_count = frame_end_count + 1;

        if (gray_line_start)
            line_start_count = line_start_count + 1;

        if (gray_line_end)
            line_end_count = line_end_count + 1;

        if (gray_valid) begin
            if (gray_count >= 8) begin
                errors = errors + 1;
                $display("ERROR: extra gray pixel 0x%02h", gray_data);
            end
            else begin
                if (gray_data !== expected_y[gray_count]) begin
                    errors = errors + 1;
                    $display(
                        "ERROR gray[%0d]: got 0x%02h expected 0x%02h",
                        gray_count, gray_data, expected_y[gray_count]
                    );
                end

                if (gray_x !== (gray_count % 4)) begin
                    errors = errors + 1;
                    $display(
                        "ERROR gray_x[%0d]: got %0d expected %0d",
                        gray_count, gray_x, gray_count % 4
                    );
                end

                if (gray_y !== (gray_count / 4)) begin
                    errors = errors + 1;
                    $display(
                        "ERROR gray_y[%0d]: got %0d expected %0d",
                        gray_count, gray_y, gray_count / 4
                    );
                end
            end

            gray_count = gray_count + 1;
        end
    end

endmodule
