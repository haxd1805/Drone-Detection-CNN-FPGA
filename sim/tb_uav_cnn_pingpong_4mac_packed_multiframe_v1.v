`timescale 1ns/1ps

module tb_uav_cnn_pingpong_4mac_packed_multiframe_v1;

    localparam integer INPUT_SIZE = 96 * 96;
    localparam integer HEAD_SIZE  = 5 * 24 * 24;

    reg clk;
    reg rst_n;

    reg        in_we;
    reg [13:0] in_addr;
    reg [7:0]  in_data;

    reg start;

    wire busy;
    wire done;

    reg         out_re;
    reg [11:0]  out_addr;
    wire [7:0]  out_data;

    wire [2:0] debug_layer;
    wire [3:0] debug_state;

    reg [7:0] input_vec [0:INPUT_SIZE-1];
    reg [7:0] golden    [0:HEAD_SIZE-1];

    integer errors;
    integer total_cycles;
    integer done_count;

    integer run1_cycles;
    integer run2_cycles;
    integer run_cycle_counter;
    integer run_active;

    uav_cnn_pingpong_4mac_packed_multiframe_v1 dut (
        .clk(clk),
        .rst_n(rst_n),

        .in_we(in_we),
        .in_addr(in_addr),
        .in_data(in_data),

        .start(start),

        .busy(busy),
        .done(done),

        .out_re(out_re),
        .out_addr(out_addr),
        .out_data(out_data),

        .debug_layer(debug_layer),
        .debug_state(debug_state)
    );

    always #5 clk = ~clk;

    initial begin
        $readmemh("data/uav_v3_s1/input_u8.hex", input_vec);
        $readmemh("data/uav_v3_s1/head_s8.hex", golden);
    end

    task load_input;
        integer j;
        begin
            if (busy || done) begin
                errors = errors + 1;
                $display(
                    "ERROR: load_input while busy=%0d done=%0d",
                    busy, done
                );
            end

            for (j = 0; j < INPUT_SIZE; j = j + 1) begin
                @(negedge clk);
                in_we   = 1'b1;
                in_addr = j[13:0];
                in_data = input_vec[j];
            end

            @(negedge clk);
            in_we = 1'b0;
        end
    endtask

    task pulse_start;
        begin
            @(negedge clk);
            start = 1'b1;

            @(negedge clk);
            start = 1'b0;
        end
    endtask

    task check_head;
        input integer run_no;
        integer j;
        begin
            for (j = 0; j < HEAD_SIZE; j = j + 1) begin
                @(negedge clk);
                out_re   = 1'b1;
                out_addr = j[11:0];

                @(posedge clk);
                #1;

                if (out_data !== golden[j]) begin
                    errors = errors + 1;

                    if (errors <= 20) begin
                        $display(
                            "RUN%0d mismatch[%0d]: RTL=0x%02h (%0d), GOLD=0x%02h (%0d)",
                            run_no,
                            j,
                            out_data,
                            $signed(out_data),
                            golden[j],
                            $signed(golden[j])
                        );
                    end
                end
            end

            @(negedge clk);
            out_re = 1'b0;
        end
    endtask

    initial begin
        clk          = 1'b0;
        rst_n        = 1'b0;
        in_we        = 1'b0;
        in_addr      = 14'd0;
        in_data      = 8'd0;
        start        = 1'b0;
        out_re       = 1'b0;
        out_addr     = 12'd0;

        errors       = 0;
        total_cycles = 0;
        done_count   = 0;

        run1_cycles       = 0;
        run2_cycles       = 0;
        run_cycle_counter = 0;
        run_active        = 0;

        repeat (4) @(posedge clk);

        @(negedge clk);
        rst_n = 1'b1;

        // ============================================================
        // RUN 1
        // ============================================================
        $display("");
        $display("[MULTIFRAME] Loading frame 1...");
        load_input();

        repeat (2) @(posedge clk);

        run_cycle_counter = 0;
        run_active = 1;
        pulse_start();

        wait (done === 1'b1);
        #1;
        run1_cycles = run_cycle_counter;
        run_active = 0;

        $display("[MULTIFRAME] Frame 1 inference done: %0d cycles", run1_cycles);

        // One clock later S_DONE must have returned to S_IDLE.
        @(posedge clk);
        #1;

        if (done !== 1'b0) begin
            errors = errors + 1;
            $display("ERROR: done did not return low after frame 1.");
        end

        if (busy !== 1'b0) begin
            errors = errors + 1;
            $display("ERROR: core did not return idle after frame 1.");
        end

        // Verify Head is still readable while the core is IDLE.
        check_head(1);

        // ============================================================
        // RUN 2 -- deliberately no reset
        // ============================================================
        $display("");
        $display("[MULTIFRAME] Loading frame 2 WITHOUT RESET...");
        load_input();

        repeat (2) @(posedge clk);

        run_cycle_counter = 0;
        run_active = 1;
        pulse_start();

        wait (done === 1'b1);
        #1;
        run2_cycles = run_cycle_counter;
        run_active = 0;

        $display("[MULTIFRAME] Frame 2 inference done: %0d cycles", run2_cycles);

        @(posedge clk);
        #1;

        if (done !== 1'b0) begin
            errors = errors + 1;
            $display("ERROR: done did not return low after frame 2.");
        end

        if (busy !== 1'b0) begin
            errors = errors + 1;
            $display("ERROR: core did not return idle after frame 2.");
        end

        check_head(2);

        if (done_count != 2) begin
            errors = errors + 1;
            $display("ERROR: done pulses=%0d expected 2", done_count);
        end

        if (run1_cycles != run2_cycles) begin
            errors = errors + 1;
            $display(
                "ERROR: inference cycles differ: run1=%0d run2=%0d",
                run1_cycles, run2_cycles
            );
        end

        $display("");
        $display("========================================================");
        $display("4-MAC PACKED MULTI-FRAME RE-ARM TEST");
        $display("========================================================");
        $display("Run 1 cycles       : %0d", run1_cycles);
        $display("Run 2 cycles       : %0d", run2_cycles);
        $display("Done pulses        : %0d / 2", done_count);
        $display("Head checks        : 2880 + 2880");
        $display("Reset between runs : NO");
        $display("Errors             : %0d", errors);

        if ((errors == 0) &&
            (done_count == 2) &&
            (run1_cycles == run2_cycles)) begin
            $display("PASS: 4-MAC CNN re-arms and produces exact output on two consecutive inferences.");
        end
        else begin
            $display("FAIL: multi-frame CNN re-arm verification failed.");
        end

        $display("========================================================");
        $finish;
    end

    always @(posedge clk) begin
        total_cycles = total_cycles + 1;

        if (run_active)
            run_cycle_counter = run_cycle_counter + 1;

        if (done)
            done_count = done_count + 1;

        if (total_cycles > 13000000) begin
            $display("TIMEOUT: multi-frame CNN test exceeded 13M total cycles.");
            $finish;
        end
    end

endmodule
