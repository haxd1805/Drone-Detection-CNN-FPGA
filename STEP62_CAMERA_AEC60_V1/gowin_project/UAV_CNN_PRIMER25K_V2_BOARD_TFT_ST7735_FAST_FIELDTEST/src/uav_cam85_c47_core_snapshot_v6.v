`timescale 1ns/1ps
// INTEGRATION CHECKPOINT: FULL camera capture + real C47 + unsigned NMS V1.2.
// SYNTHESIS AND HARDWARE APPROVAL PENDING. NOT A BOARD TOP.
// Existing OV5640 PLL/SCCB, pin constraints, UART serializer are NOT part
// of this core. UART_FIRST=0 deliberately bypasses binary frame UART.
// ROM / LUT $readmemh files currently resolve only from src/preprocess
// in Icarus. Gowin ROM data initialization and timing remain to validate.
module uav_cam85_c47_core_snapshot_v6 (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        cam_enable,
    input  wire        cam_pclk,
    input  wire        cam_vsync,
    input  wire        cam_href,
    input  wire [7:0]  cam_data,
    input  wire        snapshot_hold,
    input  wire [14:0] snapshot_read_addr,
    output wire [7:0] snapshot_read_data,
    output wire        frame_ready,
    output wire        frame_ack,
    output wire        frame_complete,
    output wire        result_valid,
    output wire [1:0]  result_tile,
    output wire [7:0]  result_score_q8,
    output wire [7:0]  result_x1,
    output wire [6:0]  result_y1,
    output wire [7:0]  result_x2,
    output wire [6:0]  result_y2,
    output wire        fault,
    output wire [4:0]  control_state,
    output wire        dbg_cand_valid,
    output wire [1:0]  dbg_cand_tile,
    output wire        dbg_cand_detected,
    output wire [7:0]  dbg_cand_score_q8,
    output wire [7:0]  dbg_cand_x1,
    output wire [6:0]  dbg_cand_y1,
    output wire [7:0]  dbg_cand_x2,
    output wire [6:0]  dbg_cand_y2
);
    wire [14:0] cam_read_addr;
    wire [14:0] camera_read_addr_mux = snapshot_hold ? snapshot_read_addr : cam_read_addr;
    wire core_frame_active = frame_ready && !snapshot_hold;
    wire [7:0] cam_read_data;
    wire arb_ack, arb_all_tiles;
    wire [2:0] arb_state;
    wire [7:0] uart_unused_data;
    wire uart_unused_available;
    wire pixel_valid, pixel_last, reader_busy, reader_done;
    wire pixel_ready, adapter_pixel_ready, stream_enable;
    wire [1:0] pixel_tile_id, active_tile, tile_id;
    wire [13:0] pixel_index;
    wire [7:0] pixel_data;
    wire cnn_in_we,cnn_start, cnn_busy, cnn_done, cnn_rst_n;
    wire [13:0] cnn_in_addr;
    wire [7:0] cnn_in_data;
    wire tile_inference_done_pulse,frame_inference_done_pulse,adapter_fault;
    wire [2:0] adapter_state, cnn_layer;
    wire [3:0] cnn_state;
    wire head_re;
    wire [11:0] head_addr;
    wire [7:0] head_data;
    wire arg_start,arg_busy,arg_done,dec_start,dec_busy,dec_done,detected;
    wire [9:0] best_cell;
    wire [4:0] best_x,best_y;
    wire signed [7:0] best_obj,best_tx,best_ty,best_tw,best_th;
    wire [7:0] score_q8,frame_x1,frame_x2;
    wire [6:0] box_x1,box_y1,box_x2,box_y2,frame_y1,frame_y2;
    wire nms_start,nms_cand,nms_finish,nms_busy,nms_done,nms_error;

    ov5640_gray_capture_banked_v2 cam (
        .sys_clk(clk),.rst_n(rst_n),.enable(cam_enable),
        .cam_pclk(cam_pclk),.cam_vsync(cam_vsync),.cam_href(cam_href),
        .cam_data(cam_data),.read_addr(camera_read_addr_mux),
        .read_data(cam_read_data),.frame_ready(frame_ready),.frame_consumed(frame_ack)
    );
    assign snapshot_read_data = cam_read_data;
    uav_cam85_uart_tile_share_v1 #(.UART_FIRST(0)) arbiter (
        .clk(clk),.rst_n(rst_n),.camera_frame_ready(core_frame_active),
        .camera_frame_consumed(arb_ack),.camera_read_addr(cam_read_addr),
        .camera_read_data(cam_read_data),.uart_read_addr(15'd0),
        .uart_read_data(uart_unused_data),.uart_frame_available(uart_unused_available),
        .uart_frame_done(1'b0),.tile_pixel_valid(pixel_valid),
        .tile_pixel_ready(pixel_ready),.tile_pixel_data(pixel_data),
        .tile_pixel_index(pixel_index),.tile_pixel_id(pixel_tile_id),
        .tile_pixel_last(pixel_last),.tile_reader_busy(reader_busy),
        .tile_reader_done(reader_done),.all_tiles_done_pulse(arb_all_tiles),
        .debug_state(arb_state)
    );
    assign pixel_ready = stream_enable && adapter_pixel_ready;
    uav_tile96_to_cnn_c47_input_v1 adapter (
        .clk(clk),.rst_n(rst_n),.frame_active(core_frame_active),
        .tile_pixel_valid(pixel_valid && stream_enable),
        .tile_pixel_ready(adapter_pixel_ready),.tile_pixel_id(pixel_tile_id),
        .tile_pixel_index(pixel_index),.tile_pixel_data(pixel_data),
        .tile_pixel_last(pixel_last),.cnn_in_we(cnn_in_we),
        .cnn_in_addr(cnn_in_addr),.cnn_in_data(cnn_in_data),
        .cnn_start(cnn_start),.cnn_busy(cnn_busy),.cnn_done(cnn_done),
        .tile_inference_done_pulse(tile_inference_done_pulse),
        .frame_inference_done_pulse(frame_inference_done_pulse),
        .protocol_fault(adapter_fault),.active_tile(active_tile),
        .debug_state(adapter_state)
    );
    uav_cnn_pingpong_4mac_packed_moderate_v1 cnn (
        .clk(clk),.rst_n(cnn_rst_n),.in_we(cnn_in_we),
        .in_addr(cnn_in_addr),.in_data(cnn_in_data),.start(cnn_start),
        .busy(cnn_busy),.done(cnn_done),.out_re(head_re),
        .out_addr(head_addr),.out_data(head_data),
        .debug_layer(cnn_layer),.debug_state(cnn_state)
    );
    cnn_head_argmax_v1 argmax (
        .clk(clk),.rst_n(rst_n),.start(arg_start),.busy(arg_busy),.done(arg_done),
        .head_re(head_re),.head_addr(head_addr),.head_data(head_data),
        .best_cell(best_cell),.best_x(best_x),.best_y(best_y),
        .best_obj(best_obj),.best_tx(best_tx),.best_ty(best_ty),
        .best_tw(best_tw),.best_th(best_th)
    );
    uav_c47_bbox_decoder_contract05_v1_1 bbox (
        .clk(clk),.rst_n(rst_n),.start(dec_start),.tile_id(tile_id),
        .best_x(best_x),.best_y(best_y),.best_obj(best_obj),
        .best_tx(best_tx),.best_ty(best_ty),.best_tw(best_tw),.best_th(best_th),
        .busy(dec_busy),.done(dec_done),.detected(detected),
        .score_q8(score_q8),.box_x1(box_x1),.box_y1(box_y1),
        .box_x2(box_x2),.box_y2(box_y2),
        .frame_x1(frame_x1),.frame_y1(frame_y1),
        .frame_x2(frame_x2),.frame_y2(frame_y2)
    );
    // STEP57 read-only diagnostic taps at the exact NMS candidate handshake.
    assign dbg_cand_valid = nms_cand;
    assign dbg_cand_tile = tile_id;
    assign dbg_cand_detected = detected;
    assign dbg_cand_score_q8 = score_q8;
    assign dbg_cand_x1 = frame_x1;
    assign dbg_cand_y1 = frame_y1;
    assign dbg_cand_x2 = frame_x2;
    assign dbg_cand_y2 = frame_y2;
    uav_c47_four_tile_nms_pipelined_v1_3 nms (
        .clk(clk),.rst_n(rst_n),.frame_start(nms_start),
        .cand_valid(nms_cand),.cand_tile(tile_id),
        .cand_detected(detected),.cand_score_q8(score_q8),
        .cand_x1(frame_x1),.cand_y1(frame_y1),
        .cand_x2(frame_x2),.cand_y2(frame_y2),
        .frame_finish(nms_finish),.result_valid(result_valid),
        .result_tile(result_tile),.result_score_q8(result_score_q8),
        .result_x1(result_x1),.result_y1(result_y1),
        .result_x2(result_x2),.result_y2(result_y2),
        .frame_done(nms_done),.frame_error(nms_error),.busy(nms_busy)
    );
    uav_cam85_c47_hw_fsm_candidate_v1 scheduler (
        .clk(clk),.rst_n(rst_n),.frame_active(core_frame_active),
        .tile_pixel_valid(pixel_valid),.tile_pixel_ready(adapter_pixel_ready),
        .tile_pixel_last(pixel_last),.tile_pixel_id(pixel_tile_id),
        .tile_pixel_index(pixel_index),
        .tile_inference_done_pulse(tile_inference_done_pulse),
        .adapter_protocol_fault(adapter_fault),
        .cnn_busy(cnn_busy),.cnn_done(cnn_done),
        .arg_busy(arg_busy),.arg_done(arg_done),
        .dec_busy(dec_busy),.dec_done(dec_done),
        .nms_busy(nms_busy),.nms_done(nms_done),.nms_error(nms_error),
        .stream_enable(stream_enable),.cnn_rst_n(cnn_rst_n),
        .arg_start(arg_start),.dec_start(dec_start),
        .nms_frame_start(nms_start),.nms_cand_valid(nms_cand),
        .nms_frame_finish(nms_finish),.tile_id(tile_id),
        .frame_complete_pulse(frame_complete),.fault(fault),
        .debug_state(control_state)
    );
    // The second ack guard input MUST be full NMS done, not CNN tile3 done.
    uav_cam85_cnn_ack_guard_v1 ack_guard (
        .clk(clk),.rst_n(rst_n),.frame_active(core_frame_active),
        .arbiter_frame_consumed(arb_ack),
        .cnn_frame_inference_done(nms_done),
        .camera_frame_consumed(frame_ack)
    );
endmodule
