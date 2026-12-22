`timescale 1ns/1ps

module tb_cnn_input_loader_96_multiframe_v1;

    localparam integer FRAME_PIXELS = 9216;

    reg clk;
    reg rst_n;

    reg  frame_available;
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
    integer cycles;
    integer active_frame;
    integer write_index;
    integer write_count_1;
    integer write_count_2;
    integer start_count;
    integer release_count;
    integer inference_done_count;
    integer cnn_countdown;
    integer release_clear_countdown;

    function [7:0] pixel_value;
        input integer frame_no;
        input integer addr;
        integer tmp;
        begin
            if (frame_no == 1)
                tmp = addr*5 + 8'h31;
            else
                tmp = addr*7 + 8'h53;

            pixel_value = tmp[7:0];
        end
    endfunction

    task fill_frame;
        input integer frame_no;
        integer j;
        begin
            for (j = 0; j < FRAME_PIXELS; j = j + 1)
                fb_mem[j] = pixel_value(frame_no, j);
        end
    endtask

    task publish_frame;
        input integer frame_no;
        begin
            fill_frame(frame_no);
            @(negedge clk);
            active_frame    = frame_no;
            write_index     = 0;
            frame_available = 1'b1;
            $display("[LOADER-MF] Published frame %0d.", frame_no);
        end
    endtask

    cnn_input_loader_96_multiframe_v1 #(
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

    always #10 clk = ~clk;

    always @(posedge clk) begin
        if (fb_rd_en)
            fb_rd_data <= fb_mem[fb_rd_addr];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnn_busy      <= 1'b0;
            cnn_done      <= 1'b0;
            cnn_countdown <= 0;
        end
        else begin
            cnn_done <= 1'b0;

            if (cnn_start && !cnn_busy) begin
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

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            release_clear_countdown <= 0;
        end
        else begin
            if (frame_release) begin
                release_clear_countdown <= 3;
            end
            else if (release_clear_countdown > 0) begin
                if (release_clear_countdown == 1) begin
                    frame_available <= 1'b0;
                    release_clear_countdown <= 0;
                end
                else begin
                    release_clear_countdown <= release_clear_countdown - 1;
                end
            end
        end
    end

    initial begin
        clk             = 1'b0;
        rst_n           = 1'b0;
        frame_available = 1'b0;
        fb_rd_data      = 8'd0;

        cnn_busy        = 1'b0;
        cnn_done        = 1'b0;

        errors                 = 0;
        cycles                 = 0;
        active_frame           = 0;
        write_index            = 0;
        write_count_1          = 0;
        write_count_2          = 0;
        start_count            = 0;
        release_count          = 0;
        inference_done_count   = 0;
        cnn_countdown          = 0;
        release_clear_countdown = 0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;

        repeat (3) @(posedge clk);

        publish_frame(1);
        wait (inference_done_count == 1);

        if (frame_available !== 1'b0) begin
            errors = errors + 1;
            $display("ERROR: inference_done1 before frame_available cleared.");
        end

        repeat (5) @(posedge clk);

        if (start_count != 1) begin
            errors = errors + 1;
            $display("ERROR: duplicate start after frame1, start_count=%0d", start_count);
        end

        publish_frame(2);
        wait (inference_done_count == 2);

        if (frame_available !== 1'b0) begin
            errors = errors + 1;
            $display("ERROR: inference_done2 before frame_available cleared.");
        end

        repeat (5) @(posedge clk);

        if (write_count_1 != FRAME_PIXELS) begin
            errors = errors + 1;
            $display("ERROR frame1 writes=%0d expected %0d", write_count_1, FRAME_PIXELS);
        end

        if (write_count_2 != FRAME_PIXELS) begin
            errors = errors + 1;
            $display("ERROR frame2 writes=%0d expected %0d", write_count_2, FRAME_PIXELS);
        end

        if (start_count != 2) begin
            errors = errors + 1;
            $display("ERROR starts=%0d expected 2", start_count);
        end

        if (release_count != 2) begin
            errors = errors + 1;
            $display("ERROR releases=%0d expected 2", release_count);
        end

        if (inference_done_count != 2) begin
            errors = errors + 1;
            $display("ERROR inference_done=%0d expected 2", inference_done_count);
        end

        $display("");
        $display("========================================================");
        $display("CNN INPUT LOADER 96x96 MULTI-FRAME TEST");
        $display("========================================================");
        $display("Frame 1 writes      : %0d / %0d", write_count_1, FRAME_PIXELS);
        $display("Frame 2 writes      : %0d / %0d", write_count_2, FRAME_PIXELS);
        $display("CNN start pulses    : %0d / 2", start_count);
        $display("Frame releases      : %0d / 2", release_count);
        $display("Inference done      : %0d / 2", inference_done_count);
        $display("Reset between frames: NO");
        $display("Errors              : %0d", errors);

        if ((errors == 0) &&
            (write_count_1 == FRAME_PIXELS) &&
            (write_count_2 == FRAME_PIXELS) &&
            (start_count == 2) &&
            (release_count == 2) &&
            (inference_done_count == 2)) begin
            $display("PASS: loader consumes two frames exactly once with safe release/re-arm.");
        end
        else begin
            $display("FAIL: multi-frame loader verification failed.");
        end

        $display("========================================================");
        $finish;
    end

    always @(posedge clk) begin
        cycles = cycles + 1;

        if (cnn_in_we) begin
            if (cnn_in_addr !== write_index[13:0]) begin
                errors = errors + 1;
                if (errors <= 20)
                    $display("ERROR frame%0d address[%0d]: got %0d",
                             active_frame, write_index, cnn_in_addr);
            end

            if (cnn_in_data !== pixel_value(active_frame, write_index)) begin
                errors = errors + 1;
                if (errors <= 20)
                    $display("ERROR frame%0d data[%0d]: got 0x%02h expected 0x%02h",
                             active_frame, write_index, cnn_in_data,
                             pixel_value(active_frame, write_index));
            end

            if (active_frame == 1)
                write_count_1 = write_count_1 + 1;
            else if (active_frame == 2)
                write_count_2 = write_count_2 + 1;
            else begin
                errors = errors + 1;
                $display("ERROR: write with invalid active_frame.");
            end

            write_index = write_index + 1;
        end

        if (cnn_start) begin
            start_count = start_count + 1;

            if (write_index != FRAME_PIXELS) begin
                errors = errors + 1;
                $display("ERROR frame%0d: cnn_start at %0d/%0d writes",
                         active_frame, write_index, FRAME_PIXELS);
            end
        end

        if (frame_release)
            release_count = release_count + 1;

        if (inference_done)
            inference_done_count = inference_done_count + 1;

        if (cycles > 100000) begin
            $display("TIMEOUT");
            $finish;
        end
    end

endmodule
