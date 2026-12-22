`timescale 1ns/1ps

module tb_gray96_framebuffer_dc_v1;

    localparam integer FRAME_W = 96;
    localparam integer FRAME_H = 96;
    localparam integer DEPTH   = 9216;

    reg cam_pclk;
    reg cam_rst_n;

    reg        gray_frame_start;
    reg        gray_frame_end;
    reg        gray_valid;
    reg [7:0]  gray_data;
    reg [11:0] gray_x;
    reg [11:0] gray_y;

    wire cam_capturing;
    wire cam_frame_locked;
    wire cam_frame_error;

    reg sys_clk;
    reg sys_rst_n;

    wire frame_ready;
    wire frame_available;
    reg  frame_release;

    reg         rd_en;
    reg [13:0]  rd_addr;
    wire [7:0]  rd_data;

    integer x;
    integer y;
    integer addr;
    integer errors;
    integer ready_count;

    reg [7:0] expected;

    gray96_framebuffer_dc_v1 dut (
        .cam_pclk(cam_pclk),
        .cam_rst_n(cam_rst_n),

        .gray_frame_start(gray_frame_start),
        .gray_frame_end(gray_frame_end),
        .gray_valid(gray_valid),
        .gray_data(gray_data),
        .gray_x(gray_x),
        .gray_y(gray_y),

        .cam_capturing(cam_capturing),
        .cam_frame_locked(cam_frame_locked),
        .cam_frame_error(cam_frame_error),

        .sys_clk(sys_clk),
        .sys_rst_n(sys_rst_n),

        .frame_ready(frame_ready),
        .frame_available(frame_available),
        .frame_release(frame_release),

        .rd_en(rd_en),
        .rd_addr(rd_addr),
        .rd_data(rd_data)
    );

    // Camera PCLK = 25 MHz.
    always #20 cam_pclk = ~cam_pclk;

    // FPGA system clock = 50 MHz.
    always #10 sys_clk = ~sys_clk;

    function [7:0] pixel_value;
        input integer px;
        input integer py;
        integer tmp;
        begin
            tmp = px + 3*py + 8'h25;
            pixel_value = tmp[7:0];
        end
    endfunction

    task send_frame_start;
        begin
            @(negedge cam_pclk);
            gray_frame_start = 1'b1;

            @(negedge cam_pclk);
            gray_frame_start = 1'b0;
        end
    endtask

    task send_pixel;
        input integer px;
        input integer py;
        begin
            gray_valid = 1'b1;
            gray_x     = px[11:0];
            gray_y     = py[11:0];
            gray_data  = pixel_value(px, py);

            @(negedge cam_pclk);
        end
    endtask

    task send_frame_end;
        begin
            gray_valid = 1'b0;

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

        frame_release = 1'b0;

        rd_en   = 1'b0;
        rd_addr = 14'd0;

        errors = 0;
        ready_count = 0;

        repeat (6) @(posedge sys_clk);
        sys_rst_n = 1'b1;

        repeat (4) @(posedge cam_pclk);
        cam_rst_n = 1'b1;

        // ------------------------------------------------------------
        // Capture one complete 96x96 grayscale frame.
        // ------------------------------------------------------------
        send_frame_start();

        for (y = 0; y < FRAME_H; y = y + 1) begin
            for (x = 0; x < FRAME_W; x = x + 1) begin
                send_pixel(x, y);
            end
        end

        send_frame_end();

        // Wait for the camera->system CDC event.
        wait (frame_available === 1'b1);

        repeat (3) @(posedge sys_clk);

        if (cam_frame_error) begin
            errors = errors + 1;
            $display("ERROR: camera-side frame size check failed.");
        end

        if (!cam_frame_locked) begin
            errors = errors + 1;
            $display("ERROR: frame buffer was not locked after capture.");
        end

        // ------------------------------------------------------------
        // Read the entire frame through the 50-MHz system port.
        // ------------------------------------------------------------
        for (addr = 0; addr < DEPTH; addr = addr + 1) begin
            @(negedge sys_clk);
            rd_en   = 1'b1;
            rd_addr = addr[13:0];

            @(posedge sys_clk);
            #1;

            expected = pixel_value(addr % FRAME_W, addr / FRAME_W);

            if (rd_data !== expected) begin
                errors = errors + 1;

                if (errors <= 20) begin
                    $display(
                        "ERROR addr=%0d: got 0x%02h expected 0x%02h",
                        addr, rd_data, expected
                    );
                end
            end
        end

        @(negedge sys_clk);
        rd_en = 1'b0;

        // Consumer releases the frame so the next camera frame may overwrite it.
        @(negedge sys_clk);
        frame_release = 1'b1;

        @(negedge sys_clk);
        frame_release = 1'b0;

        wait (frame_available === 1'b0);

        // Give release CDC enough time to unlock camera domain.
        repeat (6) @(posedge cam_pclk);

        if (cam_frame_locked) begin
            errors = errors + 1;
            $display("ERROR: camera buffer did not unlock after frame_release.");
        end

        $display("");
        $display("============================================");
        $display("96x96 DUAL-CLOCK FRAME BUFFER TEST");
        $display("============================================");
        $display("Pixels checked : %0d / %0d", DEPTH, DEPTH);
        $display("frame_ready    : %0d pulse(s)", ready_count);
        $display("Frame error    : %0d", cam_frame_error);
        $display("Errors         : %0d", errors);

        if ((errors == 0) && (ready_count == 1)) begin
            $display("PASS: 96x96 frame capture, CDC and readback are correct.");
        end
        else begin
            $display("FAIL: frame-buffer verification failed.");
        end

        $display("============================================");
        $finish;
    end

    always @(posedge sys_clk) begin
        if (frame_ready)
            ready_count = ready_count + 1;
    end

endmodule
