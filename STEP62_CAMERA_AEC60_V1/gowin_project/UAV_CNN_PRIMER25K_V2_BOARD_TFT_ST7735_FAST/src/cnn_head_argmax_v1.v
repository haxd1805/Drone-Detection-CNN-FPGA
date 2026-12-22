`timescale 1ns/1ps

// ===========================================================================
// CNN head argmax / raw detection extractor - v1
//
// Head layout (channel-major, CxHxW = 5x24x24):
//   channel 0: objectness logit  -> addresses    0 ..  575
//   channel 1: tx                -> addresses  576 .. 1151
//   channel 2: ty                -> addresses 1152 .. 1727
//   channel 3: tw                -> addresses 1728 .. 2303
//   channel 4: th                -> addresses 2304 .. 2879
//
// Operation:
//   1) Scan all 576 signed INT8 objectness values.
//   2) Find the cell with maximum objectness.
//   3) Read tx/ty/tw/th for the same cell.
//   4) Return best cell coordinate + raw INT8 values.
//
// This module intentionally DOES NOT implement sigmoid/exp yet.
// That keeps v1 exact, small, and easy to verify in RTL.
// ============================================================================

module cnn_head_argmax_v1 (
    input  wire              clk,
    input  wire              rst_n,

    input  wire              start,
    output reg               busy,
    output reg               done,

    // Synchronous CNN head read port
    output reg               head_re,
    output reg  [11:0]       head_addr,
    input  wire [7:0]        head_data,

    // Best detection candidate
    output reg  [9:0]        best_cell,
    output reg  [4:0]        best_x,
    output reg  [4:0]        best_y,

    output reg signed [7:0]  best_obj,
    output reg signed [7:0]  best_tx,
    output reg signed [7:0]  best_ty,
    output reg signed [7:0]  best_tw,
    output reg signed [7:0]  best_th
);

    localparam integer CELLS   = 576;
    localparam integer TX_BASE = 576;
    localparam integer TY_BASE = 1152;
    localparam integer TW_BASE = 1728;
    localparam integer TH_BASE = 2304;

    localparam [3:0]
        S_IDLE       = 4'd0,
        S_OBJ_REQ    = 4'd1,
        S_OBJ_WAIT   = 4'd2,
        S_OBJ_EVAL   = 4'd3,
        S_TX_REQ     = 4'd4,
        S_TX_WAIT    = 4'd5,
        S_TX_CAP     = 4'd6,
        S_TY_REQ     = 4'd7,
        S_TY_WAIT    = 4'd8,
        S_TY_CAP     = 4'd9,
        S_TW_REQ     = 4'd10,
        S_TW_WAIT    = 4'd11,
        S_TW_CAP     = 4'd12,
        S_TH_REQ     = 4'd13,
        S_TH_WAIT    = 4'd14,
        S_TH_CAP     = 4'd15;

    reg [3:0] state;

    reg [9:0] scan_cell;
    reg [4:0] scan_x;
    reg [4:0] scan_y;

    wire signed [7:0] head_data_s = $signed(head_data);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= S_IDLE;
            busy      <= 1'b0;
            done      <= 1'b0;

            head_re   <= 1'b0;
            head_addr <= 12'd0;

            scan_cell <= 10'd0;
            scan_x    <= 5'd0;
            scan_y    <= 5'd0;

            best_cell <= 10'd0;
            best_x    <= 5'd0;
            best_y    <= 5'd0;

            best_obj  <= -8'sd128;
            best_tx   <= 8'sd0;
            best_ty   <= 8'sd0;
            best_tw   <= 8'sd0;
            best_th   <= 8'sd0;
        end
        else begin
            done    <= 1'b0;
            head_re <= 1'b0;

            case (state)

                S_IDLE: begin
                    busy <= 1'b0;

                    if (start) begin
                        busy      <= 1'b1;

                        scan_cell <= 10'd0;
                        scan_x    <= 5'd0;
                        scan_y    <= 5'd0;

                        best_cell <= 10'd0;
                        best_x    <= 5'd0;
                        best_y    <= 5'd0;
                        best_obj  <= -8'sd128;

                        best_tx   <= 8'sd0;
                        best_ty   <= 8'sd0;
                        best_tw   <= 8'sd0;
                        best_th   <= 8'sd0;

                        state <= S_OBJ_REQ;
                    end
                end

                // ----------------------------------------------------------------
                // Scan objectness channel
                // ----------------------------------------------------------------
                S_OBJ_REQ: begin
                    head_re   <= 1'b1;
                    head_addr <= {2'b00, scan_cell};
                    state     <= S_OBJ_WAIT;
                end

                // Explicit wait for synchronous head memory.
                S_OBJ_WAIT: begin
                    state <= S_OBJ_EVAL;
                end

                S_OBJ_EVAL: begin
                    if (head_data_s > best_obj) begin
                        best_obj  <= head_data_s;
                        best_cell <= scan_cell;
                        best_x    <= scan_x;
                        best_y    <= scan_y;
                    end

                    if (scan_cell == CELLS - 1) begin
                        state <= S_TX_REQ;
                    end
                    else begin
                        scan_cell <= scan_cell + 1'b1;

                        if (scan_x == 5'd23) begin
                            scan_x <= 5'd0;
                            scan_y <= scan_y + 1'b1;
                        end
                        else begin
                            scan_x <= scan_x + 1'b1;
                        end

                        state <= S_OBJ_REQ;
                    end
                end

                // ----------------------------------------------------------------
                // Read tx
                // ----------------------------------------------------------------
                S_TX_REQ: begin
                    head_re   <= 1'b1;
                    head_addr <= TX_BASE + best_cell;
                    state     <= S_TX_WAIT;
                end

                S_TX_WAIT: begin
                    state <= S_TX_CAP;
                end

                S_TX_CAP: begin
                    best_tx <= head_data_s;
                    state   <= S_TY_REQ;
                end

                // ----------------------------------------------------------------
                // Read ty
                // ----------------------------------------------------------------
                S_TY_REQ: begin
                    head_re   <= 1'b1;
                    head_addr <= TY_BASE + best_cell;
                    state     <= S_TY_WAIT;
                end

                S_TY_WAIT: begin
                    state <= S_TY_CAP;
                end

                S_TY_CAP: begin
                    best_ty <= head_data_s;
                    state   <= S_TW_REQ;
                end

                // ----------------------------------------------------------------
                // Read tw
                // ----------------------------------------------------------------
                S_TW_REQ: begin
                    head_re   <= 1'b1;
                    head_addr <= TW_BASE + best_cell;
                    state     <= S_TW_WAIT;
                end

                S_TW_WAIT: begin
                    state <= S_TW_CAP;
                end

                S_TW_CAP: begin
                    best_tw <= head_data_s;
                    state   <= S_TH_REQ;
                end

                // ----------------------------------------------------------------
                // Read th
                // ----------------------------------------------------------------
                S_TH_REQ: begin
                    head_re   <= 1'b1;
                    head_addr <= TH_BASE + best_cell;
                    state     <= S_TH_WAIT;
                end

                S_TH_WAIT: begin
                    state <= S_TH_CAP;
                end

                S_TH_CAP: begin
                    best_th <= head_data_s;
                    busy    <= 1'b0;
                    done    <= 1'b1;
                    state   <= S_IDLE;
                end

                default: begin
                    state <= S_IDLE;
                    busy  <= 1'b0;
                end
            endcase
        end
    end

endmodule
