// STEP60 optional *CANDIDATE* cycle manager, not connected to the frozen board.
// IMPORTANT: only use after verifying capture_done, inference_done, and
// uart_packet_done are synchronous one-clock completion pulses from the ACTUAL
// camera/inference/UART modules. In particular uart_packet_done must be asserted
// after the last STOP BIT of Q, not when NMS finishes or F is latched.
// The module does NOT reset the CNN, reconfigure OV5640 or replace NMS.
module step60_rearm_controller_candidate (
    input  wire clk,
    input  wire rst_n,
    input  wire run_en,
    input  wire capture_done,
    input  wire inference_done,
    input  wire uart_packet_done,
    output reg  capture_start,
    output reg  inference_start,
    output reg  uart_packet_start,
    output wire busy,
    output reg  [31:0] frame_seq
);
    localparam [2:0] IDLE=3'd0, CAPTURE=3'd1, INFER=3'd2,
                     SEND=3'd3, WAIT_RUN_LOW=3'd4;
    reg [2:0] state;
    assign busy = (state != IDLE && state != WAIT_RUN_LOW);
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= IDLE;
            capture_start <= 1'b0;
            inference_start <= 1'b0;
            uart_packet_start <= 1'b0;
            frame_seq <= 32'd0;
        end else begin
            capture_start <= 1'b0;
            inference_start <= 1'b0;
            uart_packet_start <= 1'b0;
            case (state)
                IDLE: if (run_en) begin
                    capture_start <= 1'b1;
                    state <= CAPTURE;
                end
                CAPTURE: if (capture_done) begin
                    inference_start <= 1'b1;
                    state <= INFER;
                end
                INFER: if (inference_done) begin
                    uart_packet_start <= 1'b1;
                    state <= SEND;
                end
                SEND: if (uart_packet_done) begin
                    frame_seq <= frame_seq + 32'd1;
                    // Complete transmission before touching the shared image.
                    if (run_en) begin
                        capture_start <= 1'b1;
                        state <= CAPTURE;
                    end else begin
                        state <= IDLE;
                    end
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule
