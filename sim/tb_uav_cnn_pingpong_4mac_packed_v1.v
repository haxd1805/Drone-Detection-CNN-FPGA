`timescale 1ns/1ps

module tb_uav_cnn_pingpong_4mac_packed;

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

    integer i;
    integer errors;
    integer cycles;

    reg [2:0] last_layer;

    uav_cnn_pingpong_4mac_packed dut (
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

    initial begin
        clk        = 1'b0;
        rst_n      = 1'b0;
        in_we      = 1'b0;
        in_addr    = 14'd0;
        in_data    = 8'd0;
        start      = 1'b0;
        out_re     = 1'b0;
        out_addr   = 12'd0;
        errors     = 0;
        cycles     = 0;
        last_layer = 3'd7;

        repeat (4) @(posedge clk);

        @(negedge clk);
        rst_n = 1'b1;

        $display("");
        $display("[4MAC-PACKED] Loading input image...");

        for (i = 0; i < INPUT_SIZE; i = i + 1) begin
            @(negedge clk);
            in_we   = 1'b1;
            in_addr = i[13:0];
            in_data = input_vec[i];
        end

        @(negedge clk);
        in_we = 1'b0;

        $display("[4MAC-PACKED] Input load complete.");

        repeat (2) @(posedge clk);

        @(negedge clk);
        start = 1'b1;

        @(negedge clk);
        start = 1'b0;

        wait (done === 1'b1);

        $display("");
        $display("[4MAC-PACKED] Inference done.");

        for (i = 0; i < HEAD_SIZE; i = i + 1) begin
            @(negedge clk);
            out_re   = 1'b1;
            out_addr = i[11:0];

            @(posedge clk);
            #1;

            if (out_data !== golden[i]) begin
                errors = errors + 1;

                if (errors <= 20) begin
                    $display(
                        "Mismatch [%0d]: RTL=0x%02h (%0d), GOLD=0x%02h (%0d)",
                        i,
                        out_data,
                        $signed(out_data),
                        golden[i],
                        $signed(golden[i])
                    );
                end
            end
        end

        @(negedge clk);
        out_re = 1'b0;

        $display("");
        $display("====================================================");
        $display("4-MAC PACKED-WEIGHT CNN vs INTEGER GOLDEN");
        $display("====================================================");
        $display("Inference cycles: %0d", cycles);

        if (errors == 0) begin
            $display("PASS: %0d / %0d outputs exact match.",
                     HEAD_SIZE, HEAD_SIZE);
            $display("4-MAC PACKED FULL CNN EXACT MATCH = 100.0000%%");
        end
        else begin
            $display("FAIL: %0d mismatches / %0d outputs.",
                     errors, HEAD_SIZE);
        end

        $display("====================================================");
        $finish;
    end

    always @(posedge clk) begin
        if (busy)
            cycles <= cycles + 1;

        if (busy && (cycles != 0) && ((cycles % 500000) == 0)) begin
            $display(
                "[4MAC-PACKED] progress: cycles=%0d layer=%0d state=%0d",
                cycles, debug_layer, debug_state
            );
        end

        if (busy && (debug_layer != last_layer)) begin
            case (debug_layer)
                3'd0: $display("[4MAC-PACKED] Layer 0: Conv1");
                3'd1: $display("[4MAC-PACKED] Layer 1: Conv2");
                3'd2: $display("[4MAC-PACKED] Layer 2: Conv3");
                3'd3: $display("[4MAC-PACKED] Layer 3: Conv4");
                3'd4: $display("[4MAC-PACKED] Layer 4: Head");
                default: ;
            endcase
            last_layer <= debug_layer;
        end

        if (cycles > 8000000) begin
            $display("TIMEOUT: 4-MAC packed design exceeded 8M cycles.");
            $finish;
        end
    end

endmodule
