`timescale 1ns/1ps

module tb_cnn_head_argmax_v1;

    localparam integer HEAD_SIZE = 2880;
    localparam integer CELLS     = 576;

    reg clk;
    reg rst_n;
    reg start;

    wire busy;
    wire done;

    wire        head_re;
    wire [11:0] head_addr;
    reg  [7:0]  head_data;

    wire [9:0] best_cell;
    wire [4:0] best_x;
    wire [4:0] best_y;

    wire signed [7:0] best_obj;
    wire signed [7:0] best_tx;
    wire signed [7:0] best_ty;
    wire signed [7:0] best_tw;
    wire signed [7:0] best_th;

    reg [7:0] head_mem [0:HEAD_SIZE-1];

    integer i;
    integer errors;
    integer cycles;

    integer exp_cell;
    integer exp_x;
    integer exp_y;
    integer signed exp_obj_i;
    reg signed [7:0] exp_obj;
    reg signed [7:0] exp_tx;
    reg signed [7:0] exp_ty;
    reg signed [7:0] exp_tw;
    reg signed [7:0] exp_th;

    cnn_head_argmax_v1 dut (
        .clk(clk),
        .rst_n(rst_n),

        .start(start),
        .busy(busy),
        .done(done),

        .head_re(head_re),
        .head_addr(head_addr),
        .head_data(head_data),

        .best_cell(best_cell),
        .best_x(best_x),
        .best_y(best_y),

        .best_obj(best_obj),
        .best_tx(best_tx),
        .best_ty(best_ty),
        .best_tw(best_tw),
        .best_th(best_th)
    );

    always #10 clk = ~clk; // 50 MHz

    // Synchronous CNN-output memory model.
    always @(posedge clk) begin
        if (head_re)
            head_data <= head_mem[head_addr];
    end

    initial begin
        $readmemh("data/uav_v3_s1/head_s8.hex", head_mem);

        // Independent software-like reference calculation in the TB.
        exp_cell  = 0;
        exp_obj_i = -128;

        for (i = 0; i < CELLS; i = i + 1) begin
            if ($signed(head_mem[i]) > exp_obj_i) begin
                exp_obj_i = $signed(head_mem[i]);
                exp_cell  = i;
            end
        end

        exp_x   = exp_cell % 24;
        exp_y   = exp_cell / 24;
        exp_obj = head_mem[exp_cell];
        exp_tx  = head_mem[576  + exp_cell];
        exp_ty  = head_mem[1152 + exp_cell];
        exp_tw  = head_mem[1728 + exp_cell];
        exp_th  = head_mem[2304 + exp_cell];
    end

    initial begin
        clk   = 1'b0;
        rst_n = 1'b0;
        start = 1'b0;
        head_data = 8'd0;

        errors = 0;
        cycles = 0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;

        repeat (3) @(posedge clk);

        @(negedge clk);
        start = 1'b1;

        @(negedge clk);
        start = 1'b0;

        wait (done === 1'b1);

        if (best_cell !== exp_cell[9:0]) begin
            errors = errors + 1;
            $display("ERROR best_cell: got %0d expected %0d", best_cell, exp_cell);
        end

        if (best_x !== exp_x[4:0]) begin
            errors = errors + 1;
            $display("ERROR best_x: got %0d expected %0d", best_x, exp_x);
        end

        if (best_y !== exp_y[4:0]) begin
            errors = errors + 1;
            $display("ERROR best_y: got %0d expected %0d", best_y, exp_y);
        end

        if (best_obj !== exp_obj) begin
            errors = errors + 1;
            $display("ERROR best_obj: got %0d expected %0d", best_obj, exp_obj);
        end

        if (best_tx !== exp_tx) begin
            errors = errors + 1;
            $display("ERROR best_tx: got %0d expected %0d", best_tx, exp_tx);
        end

        if (best_ty !== exp_ty) begin
            errors = errors + 1;
            $display("ERROR best_ty: got %0d expected %0d", best_ty, exp_ty);
        end

        if (best_tw !== exp_tw) begin
            errors = errors + 1;
            $display("ERROR best_tw: got %0d expected %0d", best_tw, exp_tw);
        end

        if (best_th !== exp_th) begin
            errors = errors + 1;
            $display("ERROR best_th: got %0d expected %0d", best_th, exp_th);
        end

        $display("");
        $display("============================================");
        $display("CNN HEAD ARGMAX / RAW DETECTION TEST");
        $display("============================================");
        $display("Best cell      : %0d", best_cell);
        $display("Best grid x,y  : (%0d, %0d)", best_x, best_y);
        $display("Objectness s8  : %0d", best_obj);
        $display("tx,ty,tw,th    : %0d, %0d, %0d, %0d",
                 best_tx, best_ty, best_tw, best_th);
        $display("Cycles         : %0d", cycles);
        $display("Errors         : %0d", errors);

        if (errors == 0)
            $display("PASS: best head cell and raw INT8 box values are exact.");
        else
            $display("FAIL: head argmax/raw extraction mismatch.");

        $display("============================================");
        $finish;
    end

    always @(posedge clk) begin
        cycles = cycles + 1;

        if (cycles > 10000) begin
            $display("TIMEOUT");
            $finish;
        end
    end

endmodule
