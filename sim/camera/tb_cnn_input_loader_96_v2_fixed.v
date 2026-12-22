`timescale 1ns/1ps

module tb_cnn_input_loader_96_v2_fixed;

    localparam integer FRAME_PIXELS = 9216;

    reg clk;
    reg rst_n;

    reg frame_available;
    wire frame_release;

    wire        fb_rd_en;
    wire [13:0] fb_rd_addr;
    reg  [7:0]  fb_rd_data;

    wire        cnn_in_we;
    wire [13:0] cnn_in_addr;
    wire [7:0]  cnn_in_data;

    wire cnn_start;
    reg  cnn_busy;
    reg  cnn_done;

    wire loader_busy;
    wire inference_done;

    reg [7:0] fb_mem [0:FRAME_PIXELS-1];

    integer i;
    integer errors;
    integer write_count;
    integer start_count;
    integer release_count;
    integer done_count;
    integer cycles;

    function [7:0] pixel_value;
        input integer addr;
        integer tmp;
        begin
            tmp = addr*5 + 8'h31;
            pixel_value = tmp[7:0];
        end
    endfunction

    cnn_input_loader_96_v1 #(
        .FRAME_PIXELS(FRAME_PIXELS)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),

        .frame_available(frame_available),
        .frame_release(frame_release),

        .fb_rd_en(fb_rd_en),
        .fb_rd_addr(fb_rd_addr),
        .fb_rd_data(fb_rd_data),

        .cnn_in_we(cnn_in_we),
        .cnn_in_addr(cnn_in_addr),
        .cnn_in_data(cnn_in_data),

        .cnn_start(cnn_start),
        .cnn_busy(cnn_busy),
        .cnn_done(cnn_done),

        .loader_busy(loader_busy),
        .inference_done(inference_done)
    );

    always #10 clk = ~clk; // 50 MHz

    // Synchronous frame-buffer read model.
    always @(posedge clk) begin
        if (fb_rd_en)
            fb_rd_data <= fb_mem[fb_rd_addr];
    end

    // Minimal CNN model:
    // start -> busy for 20 cycles -> done goes high.
    integer cnn_countdown;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnn_busy       <= 1'b0;
            cnn_done       <= 1'b0;
            cnn_countdown  <= 0;
        end
        else begin
            if (cnn_start && !cnn_busy && !cnn_done) begin
                cnn_busy      <= 1'b1;
                cnn_countdown <= 20;
            end
            else if (cnn_busy) begin
                if (cnn_countdown == 1) begin
                    cnn_busy      <= 1'b0;
                    cnn_done      <= 1'b1;
                    cnn_countdown <= 0;
                end
                else begin
                    cnn_countdown <= cnn_countdown - 1;
                end
            end
        end
    end

    initial begin
        for (i = 0; i < FRAME_PIXELS; i = i + 1)
            fb_mem[i] = pixel_value(i);

        clk = 1'b0;
        rst_n = 1'b0;

        frame_available = 1'b0;
        fb_rd_data = 8'd0;

        errors = 0;
        write_count = 0;
        start_count = 0;
        release_count = 0;
        done_count = 0;
        cycles = 0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;

        repeat (3) @(posedge clk);

        // Publish one frame.
        @(negedge clk);
        frame_available = 1'b1;

        wait (inference_done === 1'b1);

        repeat (3) @(posedge clk);

        $display("");
        $display("============================================");
        $display("CNN INPUT LOADER 96x96 TEST");
        $display("============================================");
        $display("CNN input writes : %0d / %0d", write_count, FRAME_PIXELS);
        $display("CNN start pulses : %0d / 1", start_count);
        $display("Frame releases   : %0d / 1", release_count);
        $display("Inference done   : %0d / 1", done_count);
        $display("Cycles           : %0d", cycles);
        $display("Errors           : %0d", errors);

        if ((write_count == FRAME_PIXELS) &&
            (start_count == 1) &&
            (release_count == 1) &&
            (done_count == 1) &&
            (errors == 0)) begin
            $display("PASS: framebuffer -> CNN loading/control is correct.");
        end
        else begin
            $display("FAIL: CNN input-loader verification failed.");
        end

        $display("============================================");
        $finish;
    end

    always @(posedge clk) begin
        cycles = cycles + 1;

        if (cnn_in_we) begin
            if (cnn_in_addr !== write_count[13:0]) begin
                errors = errors + 1;
                if (errors <= 20) begin
                    $display(
                        "ERROR address at write %0d: got %0d expected %0d",
                        write_count, cnn_in_addr, write_count
                    );
                end
            end

            if (cnn_in_data !== pixel_value(write_count)) begin
                errors = errors + 1;
                if (errors <= 20) begin
                    $display(
                        "ERROR data at write %0d: got 0x%02h expected 0x%02h",
                        write_count, cnn_in_data, pixel_value(write_count)
                    );
                end
            end

            write_count = write_count + 1;
        end

        if (cnn_start) begin
            start_count = start_count + 1;

            if (write_count != FRAME_PIXELS) begin
                errors = errors + 1;
                $display(
                    "ERROR: cnn_start before full frame load: %0d / %0d",
                    write_count, FRAME_PIXELS
                );
            end
        end

        if (frame_release)
            release_count = release_count + 1;

        if (inference_done)
            done_count = done_count + 1;

        if (cycles > 60000) begin
            $display("TIMEOUT");
            $finish;
        end
    end

endmodule
