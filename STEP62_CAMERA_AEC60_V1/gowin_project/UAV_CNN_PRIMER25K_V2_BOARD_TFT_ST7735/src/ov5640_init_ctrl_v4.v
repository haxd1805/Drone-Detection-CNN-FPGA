`timescale 1ns/1ps

module ov5640_init_ctrl_v4 #(
    parameter integer CLK_HZ  = 50_000_000,
    parameter integer SCCB_HZ = 100_000
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        start,

    output reg         busy,
    output reg         done,
    output reg         error,

    output wire        sioc,
    input  wire        siod_i,
    output wire        siod_oe,

    output reg  [7:0]  debug_index,
    output reg         debug_write_pulse,
    output reg  [15:0] debug_reg_addr,
    output reg  [7:0]  debug_reg_data,
    output wire [3:0]  debug_ack_bits,
    output reg  [7:0]  debug_write_count,
    output reg  [3:0]  debug_last_ack,
    output reg  [3:0]  debug_ack_or,
    output reg         debug_first_bad_valid,
    output reg  [7:0]  debug_first_bad_index,
    output reg  [3:0]  debug_first_bad_ack
);

    localparam integer CYCLES_PER_MS_RAW = CLK_HZ / 1000;
    localparam integer CYCLES_PER_MS =
        (CYCLES_PER_MS_RAW < 1) ? 1 : CYCLES_PER_MS_RAW;

    localparam [3:0]
        S_IDLE        = 4'd0,
        S_FETCH       = 4'd1,
        S_HANDLE      = 4'd2,
        S_WRITE_START = 4'd3,
        S_WRITE_WAIT  = 4'd4,
        S_DELAY       = 4'd5,
        S_NEXT        = 4'd6,
        S_DONE        = 4'd7;

    reg [3:0] state;
    reg [7:0] index;

    wire        tbl_valid;
    wire        tbl_is_delay;
    wire        tbl_last;
    wire [15:0] tbl_reg_addr;
    wire [7:0]  tbl_reg_data;
    wire [15:0] tbl_delay_ms;

    ov5640_init_table_v1 u_table (
        .index(index),

        .valid(tbl_valid),
        .is_delay(tbl_is_delay),
        .last(tbl_last),

        .reg_addr(tbl_reg_addr),
        .reg_data(tbl_reg_data),
        .delay_ms(tbl_delay_ms)
    );

    reg        cmd_is_delay;
    reg        cmd_last;
    reg [15:0] cmd_reg_addr;
    reg [7:0]  cmd_reg_data;
    reg [15:0] cmd_delay_ms;

    reg sccb_start;
    wire sccb_busy;
    wire sccb_done;
    wire [3:0] sccb_ack_bits;

    ov5640_sccb_master_v4 #(
        .CLK_HZ(CLK_HZ),
        .SCCB_HZ(SCCB_HZ)
    ) u_sccb (
        .clk(clk),
        .rst_n(rst_n),

        .start(sccb_start),
        .reg_addr(cmd_reg_addr),
        .wr_data(cmd_reg_data),

        .busy(sccb_busy),
        .done(sccb_done),

        .sioc(sioc),
        .siod_i(siod_i),
        .siod_oe(siod_oe),

        .ack_bits(sccb_ack_bits)
    );

    assign debug_ack_bits = sccb_ack_bits;

    reg [31:0] delay_count;
    reg [31:0] delay_target;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state                 <= S_IDLE;
            index                 <= 8'd0;

            busy                  <= 1'b0;
            done                  <= 1'b0;
            error                 <= 1'b0;

            sccb_start            <= 1'b0;

            cmd_is_delay          <= 1'b0;
            cmd_last              <= 1'b0;
            cmd_reg_addr          <= 16'd0;
            cmd_reg_data          <= 8'd0;
            cmd_delay_ms          <= 16'd0;

            delay_count           <= 32'd0;
            delay_target          <= 32'd0;

            debug_index           <= 8'd0;
            debug_write_pulse     <= 1'b0;
            debug_reg_addr        <= 16'd0;
            debug_reg_data        <= 8'd0;
            debug_write_count     <= 8'd0;
            debug_last_ack        <= 4'd0;
            debug_ack_or          <= 4'd0;
            debug_first_bad_valid <= 1'b0;
            debug_first_bad_index <= 8'd0;
            debug_first_bad_ack   <= 4'd0;
        end
        else begin
            done              <= 1'b0;
            sccb_start        <= 1'b0;
            debug_write_pulse <= 1'b0;

            case (state)

                S_IDLE: begin
                    busy <= 1'b0;

                    if (start) begin
                        busy  <= 1'b1;
                        error <= 1'b0;
                        index <= 8'd0;
                        state <= S_FETCH;
                    end
                end

                S_FETCH: begin
                    debug_index <= index;

                    if (!tbl_valid) begin
                        error <= 1'b1;
                        state <= S_DONE;
                    end
                    else begin
                        cmd_is_delay <= tbl_is_delay;
                        cmd_last     <= tbl_last;
                        cmd_reg_addr <= tbl_reg_addr;
                        cmd_reg_data <= tbl_reg_data;
                        cmd_delay_ms <= tbl_delay_ms;
                        state        <= S_HANDLE;
                    end
                end

                S_HANDLE: begin
                    if (cmd_is_delay) begin
                        delay_count  <= 32'd0;
                        delay_target <= cmd_delay_ms * CYCLES_PER_MS;

                        if (cmd_delay_ms == 0)
                            state <= S_NEXT;
                        else
                            state <= S_DELAY;
                    end
                    else begin
                        state <= S_WRITE_START;
                    end
                end

                S_WRITE_START: begin
                    if (!sccb_busy) begin
                        sccb_start <= 1'b1;

                        debug_write_pulse <= 1'b1;
                        debug_reg_addr    <= cmd_reg_addr;
                        debug_reg_data    <= cmd_reg_data;

                        state <= S_WRITE_WAIT;
                    end
                end

                S_WRITE_WAIT: begin
                    if (sccb_done) begin
                        debug_write_count <= debug_write_count + 1'b1;
                        debug_last_ack    <= sccb_ack_bits;
                        debug_ack_or      <= debug_ack_or | sccb_ack_bits;
                        if (sccb_ack_bits != 4'b0000) begin
                            error <= 1'b1;
                            if (!debug_first_bad_valid) begin
                                debug_first_bad_valid <= 1'b1;
                                debug_first_bad_index <= index;
                                debug_first_bad_ack   <= sccb_ack_bits;
                            end
                        end

                        state <= S_NEXT;
                    end
                end

                S_DELAY: begin
                    if (delay_count + 1 >= delay_target) begin
                        delay_count <= 32'd0;
                        state       <= S_NEXT;
                    end
                    else begin
                        delay_count <= delay_count + 1'b1;
                    end
                end

                S_NEXT: begin
                    if (cmd_last) begin
                        state <= S_DONE;
                    end
                    else begin
                        index <= index + 1'b1;
                        state <= S_FETCH;
                    end
                end

                S_DONE: begin
                    busy  <= 1'b0;
                    done  <= 1'b1;
                    state <= S_IDLE;
                end

                default: begin
                    state <= S_IDLE;
                    busy  <= 1'b0;
                    error <= 1'b1;
                end
            endcase
        end
    end

endmodule