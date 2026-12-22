`timescale 1ns/1ps
// Hold the camera frame until BOTH the existing RAM arbiter has completed
// its four tile transfers AND CNN C47 has finished inference on tile 3.
// Insert between uav_cam85_uart_tile_share_v1.camera_frame_consumed and
// the camera capture module's frame_consumed pin. Leave arbiter unchanged.
// Acknowledge is exactly one clock pulse. Inputs may arrive in either order.
module uav_cam85_cnn_ack_guard_v1 (
    input  wire clk,
    input  wire rst_n,
    input  wire frame_active,
    input  wire arbiter_frame_consumed,
    input  wire cnn_frame_inference_done,
    output reg  camera_frame_consumed
);
    reg saw_arbiter_ack, saw_cnn_done, released;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            saw_arbiter_ack <= 1'b0;
            saw_cnn_done <= 1'b0;
            released <= 1'b0;
            camera_frame_consumed <= 1'b0;
        end else begin
            camera_frame_consumed <= 1'b0;
            if (!frame_active) begin
                saw_arbiter_ack <= 1'b0;
                saw_cnn_done <= 1'b0;
                released <= 1'b0;
            end else if (!released) begin
                if (arbiter_frame_consumed)
                    saw_arbiter_ack <= 1'b1;
                if (cnn_frame_inference_done)
                    saw_cnn_done <= 1'b1;
                if ((saw_arbiter_ack || arbiter_frame_consumed) &&
                    (saw_cnn_done || cnn_frame_inference_done)) begin
                    camera_frame_consumed <= 1'b1;
                    released <= 1'b1;
                end
            end
        end
    end
endmodule
