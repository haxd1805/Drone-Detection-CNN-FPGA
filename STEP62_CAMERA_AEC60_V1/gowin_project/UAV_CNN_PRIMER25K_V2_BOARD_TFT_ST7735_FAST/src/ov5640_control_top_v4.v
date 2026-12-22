`timescale 1ns/1ps

module ov5640_control_top_v4 #(
    parameter integer CLK_HZ          = 50_000_000,
    parameter integer SCCB_HZ         = 100_000,
    parameter integer POWER_WAIT_MS   = 2,
    parameter integer RESET_WAIT_MS   = 2,
    parameter integer STARTUP_WAIT_MS = 20
)(
    input  wire        clk,
    input  wire        rst_n,

    // OV5640 hardware control
    output wire        cam_xclk,
    output wire        cam_pwdn,
    output wire        cam_reset_n,

    // OV5640 SCCB
    output wire        cam_sioc,
    input  wire        cam_siod_i,
    output wire        cam_siod_oe,

    // Final configuration status
    output wire        init_busy,
    output wire        init_done_pulse,
    output wire        init_error,
    output reg         camera_config_done,

    // Debug
    output wire        debug_init_start,
    output wire [7:0]  debug_init_index,
    output wire        debug_write_pulse,
    output wire [15:0] debug_reg_addr,
    output wire [7:0]  debug_reg_data,
    output wire [3:0]  debug_ack_bits,
    output wire [7:0]  debug_write_count,
    output wire [3:0]  debug_last_ack,
    output wire [3:0]  debug_ack_or,
    output wire        debug_first_bad_valid,
    output wire [7:0]  debug_first_bad_index,
    output wire [3:0]  debug_first_bad_ack
);

    wire init_start;
    wire power_sequence_ready;

    ov5640_power_seq_v1 #(
        .CLK_HZ(CLK_HZ),
        .POWER_WAIT_MS(POWER_WAIT_MS),
        .RESET_WAIT_MS(RESET_WAIT_MS),
        .STARTUP_WAIT_MS(STARTUP_WAIT_MS)
    ) u_power_seq (
        .clk(clk),
        .rst_n(rst_n),

        .cam_xclk(cam_xclk),
        .cam_pwdn(cam_pwdn),
        .cam_reset_n(cam_reset_n),

        .init_start(init_start),
        .camera_ready(power_sequence_ready)
    );

    assign debug_init_start = init_start;

    ov5640_init_ctrl_v4 #(
        .CLK_HZ(CLK_HZ),
        .SCCB_HZ(SCCB_HZ)
    ) u_init_ctrl (
        .clk(clk),
        .rst_n(rst_n),

        .start(init_start),

        .busy(init_busy),
        .done(init_done_pulse),
        .error(init_error),

        .sioc(cam_sioc),
        .siod_i(cam_siod_i),
        .siod_oe(cam_siod_oe),

        .debug_index(debug_init_index),
        .debug_write_pulse(debug_write_pulse),
        .debug_reg_addr(debug_reg_addr),
        .debug_reg_data(debug_reg_data),
        .debug_ack_bits(debug_ack_bits),
        .debug_write_count(debug_write_count),
        .debug_last_ack(debug_last_ack),
        .debug_ack_or(debug_ack_or),
        .debug_first_bad_valid(debug_first_bad_valid),
        .debug_first_bad_index(debug_first_bad_index),
        .debug_first_bad_ack(debug_first_bad_ack)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            camera_config_done <= 1'b0;
        end
        else begin
            if (init_start)
                camera_config_done <= 1'b0;

            if (init_done_pulse && !init_error)
                camera_config_done <= 1'b1;
        end
    end

endmodule