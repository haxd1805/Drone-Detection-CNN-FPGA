`timescale 1ns/1ps

module tb_cnn_postprocess_top_v1;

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

    wire detected;
    wire [7:0] score_q8;

    wire [6:0] box_x1;
    wire [6:0] box_y1;
    wire [6:0] box_x2;
    wire [6:0] box_y2;

    wire [9:0] best_cell;
    wire [4:0] best_x;
    wire [4:0] best_y;

    wire signed [7:0] best_obj;
    wire signed [7:0] best_tx;
    wire signed [7:0] best_ty;
    wire signed [7:0] best_tw;
    wire signed [7:0] best_th;

    reg [7:0] head_mem [0:HEAD_SIZE-1];
    reg [7:0] lut_ref [0:255];

    integer i;
    integer errors;
    integer total_cycles;
    integer pp_cycles;
    integer running;

    integer exp_cell;
    integer exp_x;
    integer exp_y;
    integer signed exp_obj_i;

    reg signed [7:0] exp_obj;
    reg signed [7:0] exp_tx;
    reg signed [7:0] exp_ty;
    reg signed [7:0] exp_tw;
    reg signed [7:0] exp_th;

    integer tx_l;
    integer ty_l;
    integer tw_l;
    integer th_l;

    integer x1_num;
    integer y1_num;
    integer x2_num;
    integer y2_num;

    integer exp_x1;
    integer exp_y1;
    integer exp_x2;
    integer exp_y2;

    function integer clip_round_ref;
        input integer numerator;
        integer rounded;
        begin
            if (numerator <= 0)
                clip_round_ref = 0;
            else if (numerator >= (95 * 255))
                clip_round_ref = 95;
            else begin
                rounded = (numerator + 127) / 255;

                if (rounded < 0)
                    clip_round_ref = 0;
                else if (rounded > 95)
                    clip_round_ref = 95;
                else
                    clip_round_ref = rounded;
            end
        end
    endfunction

    cnn_postprocess_top_v1 #(
        .OBJ_THRESH_S8(8'sd9)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),

        .start(start),
        .busy(busy),
        .done(done),

        .head_re(head_re),
        .head_addr(head_addr),
        .head_data(head_data),

        .detected(detected),
        .score_q8(score_q8),

        .box_x1(box_x1),
        .box_y1(box_y1),
        .box_x2(box_x2),
        .box_y2(box_y2),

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

    // Synchronous CNN head memory model.
    always @(posedge clk) begin
        if (head_re)
            head_data <= head_mem[head_addr];
    end

    // ------------------------------------------------------------------------
    // Independent reference calculation from the golden files.
    // ------------------------------------------------------------------------
    initial begin
        $readmemh("data/uav_v3_s1/head_s8.hex", head_mem);
        $readmemh("data/uav_v3_s1/sigmoid_head_q8.hex", lut_ref);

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

        tx_l = lut_ref[exp_tx[7:0]];
        ty_l = lut_ref[exp_ty[7:0]];
        tw_l = lut_ref[exp_tw[7:0]];
        th_l = lut_ref[exp_th[7:0]];

        x1_num = 4*exp_x*255 + 4*tx_l - 48*tw_l;
        x2_num = 4*exp_x*255 + 4*tx_l + 48*tw_l;
        y1_num = 4*exp_y*255 + 4*ty_l - 48*th_l;
        y2_num = 4*exp_y*255 + 4*ty_l + 48*th_l;

        exp_x1 = clip_round_ref(x1_num);
        exp_x2 = clip_round_ref(x2_num);
        exp_y1 = clip_round_ref(y1_num);
        exp_y2 = clip_round_ref(y2_num);
    end

    initial begin
        clk       = 1'b0;
        rst_n     = 1'b0;
        start     = 1'b0;
        head_data = 8'd0;

        errors       = 0;
        total_cycles = 0;
        pp_cycles    = 0;
        running      = 0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;

        repeat (3) @(posedge clk);

        @(negedge clk);
        start   = 1'b1;
        running = 1;

        @(negedge clk);
        start = 1'b0;

        wait (done === 1'b1);

        #1;
        running = 0;

        // ------------------------------------------------------------
        // Raw candidate checks
        // ------------------------------------------------------------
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

        // ------------------------------------------------------------
        // Final detection checks
        // ------------------------------------------------------------
        if (detected !== (exp_obj >= 8'sd9)) begin
            errors = errors + 1;
            $display(
                "ERROR detected: got %0d expected %0d",
                detected, (exp_obj >= 8'sd9)
            );
        end

        if (score_q8 !== lut_ref[exp_obj[7:0]]) begin
            errors = errors + 1;
            $display(
                "ERROR score_q8: got %0d expected %0d",
                score_q8, lut_ref[exp_obj[7:0]]
            );
        end

        if (box_x1 !== exp_x1[6:0]) begin
            errors = errors + 1;
            $display("ERROR x1: got %0d expected %0d", box_x1, exp_x1);
        end

        if (box_y1 !== exp_y1[6:0]) begin
            errors = errors + 1;
            $display("ERROR y1: got %0d expected %0d", box_y1, exp_y1);
        end

        if (box_x2 !== exp_x2[6:0]) begin
            errors = errors + 1;
            $display("ERROR x2: got %0d expected %0d", box_x2, exp_x2);
        end

        if (box_y2 !== exp_y2[6:0]) begin
            errors = errors + 1;
            $display("ERROR y2: got %0d expected %0d", box_y2, exp_y2);
        end

        $display("");
        $display("====================================================");
        $display("CNN COMPLETE POST-PROCESSING TEST");
        $display("====================================================");
        $display("Best cell         : %0d", best_cell);
        $display("Best grid x,y     : (%0d, %0d)", best_x, best_y);
        $display("obj,tx,ty,tw,th   : %0d, %0d, %0d, %0d, %0d",
                 best_obj, best_tx, best_ty, best_tw, best_th);
        $display("Detected          : %0d", detected);
        $display("Score q8          : %0d / 255", score_q8);
        $display("BBox xyxy @96px   : (%0d,%0d) - (%0d,%0d)",
                 box_x1, box_y1, box_x2, box_y2);
        $display("Postprocess cycles: %0d", pp_cycles);
        $display("Errors            : %0d", errors);

        if (errors == 0)
            $display("PASS: argmax + confidence threshold + bbox decode are exact end-to-end.");
        else
            $display("FAIL: complete post-processing mismatch.");

        $display("====================================================");
        $finish;
    end

    always @(posedge clk) begin
        total_cycles = total_cycles + 1;

        if (running)
            pp_cycles = pp_cycles + 1;

        if (total_cycles > 10000) begin
            $display("TIMEOUT");
            $finish;
        end
    end

endmodule
