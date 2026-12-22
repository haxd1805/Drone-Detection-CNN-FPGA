`timescale 1ns/1ps

// ============================================================================
// OV5640 SCCB write master
//
// Purpose:
//   Write one OV5640 register per transaction.
//
// Transaction:
//   START
//   0x78                 // OV5640 default SCCB write ID
//   ACK slot
//   reg_addr[15:8]
//   ACK slot
//   reg_addr[7:0]
//   ACK slot
//   wr_data
//   ACK slot
//   STOP
//
// Notes:
//   * 0x78 is the 8-bit write ID corresponding to 7-bit address 0x3C.
//   * SIOD is modeled as open-drain: drive low or release.
//   * SIOC is driven directly by the FPGA.
//   * ACK is sampled after SIOC has been high for a full tick. A write
//     always completes; the init controller reports failed ACK slots.
//   * Some SCCB devices document phase-9 as Don't Care. This diagnostic
//     displays raw slot values and is NOT a substitute for sensor-ID read.
// ============================================================================

module ov5640_sccb_master_v4 #(
    parameter integer CLK_HZ  = 50_000_000,
    parameter integer SCCB_HZ = 100_000
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        start,
    input  wire [15:0] reg_addr,
    input  wire [7:0]  wr_data,

    output reg         busy,
    output reg         done,

    output reg         sioc,
    input  wire        siod_i,
    output reg         siod_oe,   // 1: drive SIOD low, 0: release SIOD

    output reg  [3:0]  ack_bits   // sampled ACK slots, 0 = ACK
);

    // Each ordinary data bit has one low tick and one high tick.
    // Thus tick divider must be half a requested SIOC period.
    localparam integer QUARTER_DIV_RAW = CLK_HZ / (SCCB_HZ * 2);
    localparam integer QUARTER_DIV = (QUARTER_DIV_RAW < 1) ? 1 : QUARTER_DIV_RAW;

    localparam [4:0]
        ST_IDLE       = 5'd0,
        ST_START_A    = 5'd1,
        ST_START_B    = 5'd2,
        ST_BIT_LOW    = 5'd3,
        ST_BIT_HIGH   = 5'd4,
        ST_ACK_LOW    = 5'd5,
        ST_ACK_HIGH   = 5'd6,
        ST_NEXT_BYTE  = 5'd7,
        ST_STOP_A     = 5'd8,
        ST_STOP_B     = 5'd9,
        ST_STOP_C     = 5'd10,
        ST_DONE       = 5'd11,
        ST_ACK_SAMPLE = 5'd12;

    reg [4:0] state;

    reg [31:0] div_cnt;
    wire tick = (div_cnt == QUARTER_DIV - 1);

    reg [1:0] byte_idx;     // 0..3
    reg [2:0] bit_idx;      // 7..0
    reg [7:0] tx_byte;

    reg [15:0] reg_addr_q;
    reg [7:0]  wr_data_q;

    function [7:0] select_byte;
        input [1:0] idx;
        input [15:0] addr;
        input [7:0] data;
        begin
            case (idx)
                2'd0: select_byte = 8'h78;
                2'd1: select_byte = addr[15:8];
                2'd2: select_byte = addr[7:0];
                default: select_byte = data;
            endcase
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            div_cnt <= 32'd0;
        end
        else if (busy) begin
            if (tick)
                div_cnt <= 32'd0;
            else
                div_cnt <= div_cnt + 1'b1;
        end
        else begin
            div_cnt <= 32'd0;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= ST_IDLE;
            busy       <= 1'b0;
            done       <= 1'b0;

            sioc       <= 1'b1;
            siod_oe    <= 1'b0;

            byte_idx   <= 2'd0;
            bit_idx    <= 3'd7;
            tx_byte    <= 8'd0;

            reg_addr_q <= 16'd0;
            wr_data_q  <= 8'd0;

            ack_bits   <= 4'hF;
        end
        else begin
            done <= 1'b0;

            case (state)
                ST_IDLE: begin
                    busy    <= 1'b0;
                    sioc    <= 1'b1;
                    siod_oe <= 1'b0;

                    if (start) begin
                        busy       <= 1'b1;
                        reg_addr_q <= reg_addr;
                        wr_data_q  <= wr_data;
                        byte_idx   <= 2'd0;
                        bit_idx    <= 3'd7;
                        tx_byte    <= 8'h78;
                        ack_bits   <= 4'hF;
                        state      <= ST_START_A;
                    end
                end

                // Bus idle -> START: SIOD high-to-low while SIOC is high.
                ST_START_A: begin
                    if (tick) begin
                        sioc    <= 1'b1;
                        siod_oe <= 1'b0;
                        state   <= ST_START_B;
                    end
                end

                ST_START_B: begin
                    if (tick) begin
                        sioc    <= 1'b1;
                        siod_oe <= 1'b1;
                        state   <= ST_BIT_LOW;
                    end
                end

                // Prepare one data bit while clock is low.
                ST_BIT_LOW: begin
                    if (tick) begin
                        sioc <= 1'b0;

                        // Open-drain data:
                        // bit 0 -> drive low
                        // bit 1 -> release
                        siod_oe <= ~tx_byte[bit_idx];

                        state <= ST_BIT_HIGH;
                    end
                end

                // Clock high: receiver samples the bit.
                ST_BIT_HIGH: begin
                    if (tick) begin
                        sioc <= 1'b1;

                        if (bit_idx == 0) begin
                            state <= ST_ACK_LOW;
                        end
                        else begin
                            bit_idx <= bit_idx - 1'b1;
                            state   <= ST_BIT_LOW;
                        end
                    end
                end

                // Release SIOD for the slave ACK bit.
                ST_ACK_LOW: begin
                    if (tick) begin
                        sioc    <= 1'b0;
                        siod_oe <= 1'b0;
                        state   <= ST_ACK_HIGH;
                    end
                end

                // Raise SIOC first, and only sample SIOD in a later tick.
                // The old V1 sampled on the very edge that raised SIOC.
                ST_ACK_HIGH: begin
                    if (tick) begin
                        sioc <= 1'b1;
                        state <= ST_ACK_SAMPLE;
                    end
                end

                ST_ACK_SAMPLE: begin
                    if (tick) begin
                        ack_bits[byte_idx] <= siod_i;
                        state <= ST_NEXT_BYTE;
                    end
                end

                ST_NEXT_BYTE: begin
                    if (tick) begin
                        sioc <= 1'b0;

                        if (byte_idx == 2'd3) begin
                            // Keep SIOD low before STOP.
                            siod_oe <= 1'b1;
                            state   <= ST_STOP_A;
                        end
                        else begin
                            byte_idx <= byte_idx + 1'b1;
                            bit_idx  <= 3'd7;
                            tx_byte  <= select_byte(
                                byte_idx + 1'b1,
                                reg_addr_q,
                                wr_data_q
                            );
                            state <= ST_BIT_LOW;
                        end
                    end
                end

                // STOP: with SIOC low, hold SIOD low...
                ST_STOP_A: begin
                    if (tick) begin
                        sioc    <= 1'b0;
                        siod_oe <= 1'b1;
                        state   <= ST_STOP_B;
                    end
                end

                // ...raise SIOC...
                ST_STOP_B: begin
                    if (tick) begin
                        sioc    <= 1'b1;
                        siod_oe <= 1'b1;
                        state   <= ST_STOP_C;
                    end
                end

                // ...then release SIOD high while SIOC stays high.
                ST_STOP_C: begin
                    if (tick) begin
                        sioc    <= 1'b1;
                        siod_oe <= 1'b0;
                        state   <= ST_DONE;
                    end
                end

                ST_DONE: begin
                    if (tick) begin
                        busy  <= 1'b0;
                        done  <= 1'b1;
                        state <= ST_IDLE;
                    end
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end

endmodule
