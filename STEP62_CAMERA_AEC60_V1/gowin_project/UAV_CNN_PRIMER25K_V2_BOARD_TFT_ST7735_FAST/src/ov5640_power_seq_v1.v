`timescale 1ns/1ps

// ============================================================================
// OV5640 XCLK + RESETB + PWDN power-up sequencer - v1
//
// Intended hardware clock:
//   clk = 50 MHz
//   cam_xclk = 25 MHz by divide-by-2
//
// OV5640 control polarity:
//   PWDN   : active HIGH
//   RESETB : active LOW
//
// Sequence after rst_n is released:
//   1) XCLK runs continuously.
//   2) Hold PWDN=1 and RESETB=0 for POWER_WAIT_MS.
//   3) Set PWDN=0, keep RESETB=0 for RESET_WAIT_MS.
//   4) Set RESETB=1.
//   5) Wait STARTUP_WAIT_MS.
//   6) Pulse init_start for one clk cycle.
//   7) camera_ready stays high.
//
// The default delays are intentionally conservative for first board bring-up.
// ============================================================================

module ov5640_power_seq_v1 #(
    parameter integer CLK_HZ          = 50_000_000,
    parameter integer POWER_WAIT_MS   = 2,
    parameter integer RESET_WAIT_MS   = 2,
    parameter integer STARTUP_WAIT_MS = 20
)(
    input  wire clk,
    input  wire rst_n,

    output wire cam_xclk,
    output reg  cam_pwdn,
    output reg  cam_reset_n,

    output reg  init_start,
    output reg  camera_ready
);

    localparam integer CYCLES_PER_MS_RAW = CLK_HZ / 1000;
    localparam integer CYCLES_PER_MS =
        (CYCLES_PER_MS_RAW < 1) ? 1 : CYCLES_PER_MS_RAW;

    localparam integer POWER_CYCLES =
        (POWER_WAIT_MS < 1) ? 1 : POWER_WAIT_MS * CYCLES_PER_MS;

    localparam integer RESET_CYCLES =
        (RESET_WAIT_MS < 1) ? 1 : RESET_WAIT_MS * CYCLES_PER_MS;

    localparam integer STARTUP_CYCLES =
        (STARTUP_WAIT_MS < 1) ? 1 : STARTUP_WAIT_MS * CYCLES_PER_MS;

    localparam [2:0]
        S_POWER_HOLD = 3'd0,
        S_PWDN_LOW   = 3'd1,
        S_RESET_REL  = 3'd2,
        S_INIT_PULSE = 3'd3,
        S_READY      = 3'd4;

    reg [2:0]  state;
    reg [31:0] count;

    // 50 MHz -> 25 MHz camera XVCLK.
    // This output is only for the external camera pin.
    reg xclk_div2;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            xclk_div2 <= 1'b0;
        else
            xclk_div2 <= ~xclk_div2;
    end

    assign cam_xclk = xclk_div2;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_POWER_HOLD;
            count        <= 32'd0;

            cam_pwdn     <= 1'b1;
            cam_reset_n  <= 1'b0;

            init_start   <= 1'b0;
            camera_ready <= 1'b0;
        end
        else begin
            init_start <= 1'b0;

            case (state)

                // Sensor held in hardware standby + reset.
                S_POWER_HOLD: begin
                    cam_pwdn     <= 1'b1;
                    cam_reset_n  <= 1'b0;
                    camera_ready <= 1'b0;

                    if (count + 1 >= POWER_CYCLES) begin
                        count    <= 32'd0;
                        cam_pwdn <= 1'b0;
                        state    <= S_PWDN_LOW;
                    end
                    else begin
                        count <= count + 1'b1;
                    end
                end

                // Power-down released, reset still asserted.
                S_PWDN_LOW: begin
                    cam_pwdn    <= 1'b0;
                    cam_reset_n <= 1'b0;

                    if (count + 1 >= RESET_CYCLES) begin
                        count       <= 32'd0;
                        cam_reset_n <= 1'b1;
                        state       <= S_RESET_REL;
                    end
                    else begin
                        count <= count + 1'b1;
                    end
                end

                // Hardware reset released; allow sensor to settle.
                S_RESET_REL: begin
                    cam_pwdn    <= 1'b0;
                    cam_reset_n <= 1'b1;

                    if (count + 1 >= STARTUP_CYCLES) begin
                        count <= 32'd0;
                        state <= S_INIT_PULSE;
                    end
                    else begin
                        count <= count + 1'b1;
                    end
                end

                // One-cycle trigger for ov5640_init_ctrl_v1.
                S_INIT_PULSE: begin
                    init_start <= 1'b1;
                    state      <= S_READY;
                end

                S_READY: begin
                    cam_pwdn     <= 1'b0;
                    cam_reset_n  <= 1'b1;
                    camera_ready <= 1'b1;
                end

                default: begin
                    state        <= S_POWER_HOLD;
                    count        <= 32'd0;
                    cam_pwdn     <= 1'b1;
                    cam_reset_n  <= 1'b0;
                    camera_ready <= 1'b0;
                end
            endcase
        end
    end

endmodule
