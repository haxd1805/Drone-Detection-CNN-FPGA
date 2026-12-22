`timescale 1ns/1ps

module tb_cnn_bbox_decode_v2_fixed;

    reg clk;
    reg rst_n;
    reg start;

    reg [4:0] best_x;
    reg [4:0] best_y;

    reg signed [7:0] best_obj;
    reg signed [7:0] best_tx;
    reg signed [7:0] best_ty;
    reg signed [7:0] best_tw;
    reg signed [7:0] best_th;

    wire busy;
    wire done;
    wire detected;
    wire [7:0] score_q8;

    wire [6:0] box_x1;
    wire [6:0] box_y1;
    wire [6:0] box_x2;
    wire [6:0] box_y2;

    reg [7:0] lut_ref [0:255];

    integer errors;
    integer cycles;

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

    cnn_bbox_decode_v2_fixed #(
        .OBJ_THRESH_S8(8'sd9)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),

        .start(start),

        .best_x(best_x),
        .best_y(best_y),

        .best_obj(best_obj),
        .best_tx(best_tx),
        .best_ty(best_ty),
        .best_tw(best_tw),
        .best_th(best_th),

        .busy(busy),
        .done(done),

        .detected(detected),
        .score_q8(score_q8),

        .box_x1(box_x1),
        .box_y1(box_y1),
        .box_x2(box_x2),
        .box_y2(box_y2)
    );

    always #10 clk = ~clk; // 50 MHz

    task pulse_start;
        begin
            @(negedge clk);
            start = 1'b1;

            @(negedge clk);
            start = 1'b0;
        end
    endtask

    initial begin
        $readmemh("data/uav_v3_s1/sigmoid_head_q8.hex", lut_ref);

        clk   = 1'b0;
        rst_n = 1'b0;
        start = 1'b0;

        best_x   = 5'd0;
        best_y   = 5'd0;
        best_obj = 8'sd0;
        best_tx  = 8'sd0;
        best_ty  = 8'sd0;
        best_tw  = 8'sd0;
        best_th  = 8'sd0;

        errors = 0;
        cycles = 0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;

        repeat (3) @(posedge clk);

        // ============================================================
        // TEST 1: current golden candidate
        // ============================================================
        best_x   = 5'd17;
        best_y   = 5'd18;
        best_obj = 8'sd14;
        best_tx  = 8'sd0;
        best_ty  = -8'sd1;
        best_tw  = -8'sd11;
        best_th  = -8'sd11;

        tx_l = lut_ref[8'h00];
        ty_l = lut_ref[8'hFF];
        tw_l = lut_ref[8'hF5];
        th_l = lut_ref[8'hF5];

        x1_num = 4*17*255 + 4*tx_l - 48*tw_l;
        x2_num = 4*17*255 + 4*tx_l + 48*tw_l;
        y1_num = 4*18*255 + 4*ty_l - 48*th_l;
        y2_num = 4*18*255 + 4*ty_l + 48*th_l;

        exp_x1 = clip_round_ref(x1_num);
        exp_x2 = clip_round_ref(x2_num);
        exp_y1 = clip_round_ref(y1_num);
        exp_y2 = clip_round_ref(y2_num);

        pulse_start();
        wait (done === 1'b1);

        if (!detected) begin
            errors = errors + 1;
            $display("ERROR TEST1: detected=0, expected 1");
        end

        if (score_q8 !== lut_ref[8'h0E]) begin
            errors = errors + 1;
            $display(
                "ERROR TEST1 score_q8: got %0d expected %0d",
                score_q8, lut_ref[8'h0E]
            );
        end

        if (box_x1 !== exp_x1[6:0]) begin
            errors = errors + 1;
            $display("ERROR TEST1 x1: got %0d expected %0d", box_x1, exp_x1);
        end

        if (box_y1 !== exp_y1[6:0]) begin
            errors = errors + 1;
            $display("ERROR TEST1 y1: got %0d expected %0d", box_y1, exp_y1);
        end

        if (box_x2 !== exp_x2[6:0]) begin
            errors = errors + 1;
            $display("ERROR TEST1 x2: got %0d expected %0d", box_x2, exp_x2);
        end

        if (box_y2 !== exp_y2[6:0]) begin
            errors = errors + 1;
            $display("ERROR TEST1 y2: got %0d expected %0d", box_y2, exp_y2);
        end

        $display("");
        $display("[TEST1] Golden candidate");
        $display("  score_q8  : %0d / 255", score_q8);
        $display("  detected  : %0d", detected);
        $display(
            "  bbox xyxy : (%0d,%0d) - (%0d,%0d)",
            box_x1, box_y1, box_x2, box_y2
        );

        // ============================================================
        // TEST 2: objectness just below threshold
        // ============================================================
        repeat (3) @(posedge clk);

        best_obj = 8'sd8;

        pulse_start();
        wait (done === 1'b1);

        if (detected) begin
            errors = errors + 1;
            $display("ERROR TEST2: detected=1, expected 0");
        end

        if (score_q8 !== lut_ref[8'h08]) begin
            errors = errors + 1;
            $display(
                "ERROR TEST2 score_q8: got %0d expected %0d",
                score_q8, lut_ref[8'h08]
            );
        end

        if ((box_x1 != 0) || (box_y1 != 0) ||
            (box_x2 != 0) || (box_y2 != 0)) begin
            errors = errors + 1;
            $display("ERROR TEST2: bbox should be zero when not detected.");
        end

        $display("");
        $display("[TEST2] Below-threshold candidate");
        $display("  obj_s8    : 8");
        $display("  score_q8  : %0d / 255", score_q8);
        $display("  detected  : %0d", detected);

        $display("");
        $display("====================================================");
        $display("CNN BBOX DECODER V2 FIXED TEST");
        $display("====================================================");
        $display("OBJ threshold s8 : 9");
        $display("Golden obj s8    : 14");
        $display("Golden score_q8  : %0d / 255", lut_ref[8'h0E]);
        $display(
            "Golden bbox       : (%0d,%0d) - (%0d,%0d)",
            exp_x1, exp_y1, exp_x2, exp_y2
        );
        $display("Errors            : %0d", errors);

        if (errors == 0)
            $display("PASS: synchronous LUT timing + threshold + bbox decode are exact.");
        else
            $display("FAIL: bbox post-processing mismatch.");

        $display("====================================================");
        $finish;
    end

    always @(posedge clk) begin
        cycles = cycles + 1;

        if (cycles > 1000) begin
            $display("TIMEOUT");
            $finish;
        end
    end

endmodule
