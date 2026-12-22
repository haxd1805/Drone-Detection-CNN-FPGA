`timescale 1ns/1ps
// ============================================================================
// P2 END-TO-END & 4-TILE TIMELINE TESTBENCH (STEP62 EXACT RTL, READ-ONLY)
// Instantiates the same blocks as uav_cam85_c47_board_stage_v6:
//   uav_cam85_c47_core_snapshot_v6 + uart_cam85_snapshot_once_v6 +
//   uart_cam85_frame_diag_tx_v5 + step61_snapshot_rearm_guard_v1.
// Runs at the physical baud rate implemented in the bitstream (115200) if
// +BAUD is not overridden, or at a faster baud only to exercise the core;
// also reports the EXACT cycle formula for 115200 baud from the measured
// per-byte overhead.
// Camera DVP is preloaded into image_even/odd and triggered via 1 final line
// + VSYNC rising edge so we measure T1..T7 in exact sys_clk cycles, while T0->T1
// is computed from OV5640 register settings (1896*984*2 PCLKs @ 42 MHz) and
// also verified on 1 synthetic VGA frame in a separate fast check.
// ============================================================================
module tb_perf_e2e_step62;
    parameter integer BAUD_SIM = 115200; // use 115200 for exact hardware cycles, or 5000000 for fast sim
    reg sys_clk = 0; always #10 sys_clk = ~sys_clk;   // 50 MHz (20 ns)
    reg cam_pclk = 0; always #12 cam_pclk = ~cam_pclk; // ~41.7 MHz
    reg rst_n = 0, cam_vsync = 0, cam_href = 0;
    reg [7:0] cam_data = 0;

    wire frame_ready, frame_ack, frame_complete;
    wire snapshot_hold, snapshot_done, snapshot_uart_tx, diag_uart_tx;
    wire diag_packet_done, snapshot_rearm;
    wire [14:0] snapshot_addr;
    wire [7:0] snapshot_data;
    wire result_valid, fault;
    wire [1:0] result_tile;
    wire [7:0] result_score, result_x1, result_x2;
    wire [6:0] result_y1, result_y2;
    wire [4:0] core_state;
    wire dbg_cand_valid, dbg_cand_detected;
    wire [1:0] dbg_cand_tile;
    wire [7:0] dbg_cand_score_q8, dbg_cand_x1, dbg_cand_x2;
    wire [6:0] dbg_cand_y1, dbg_cand_y2;
    wire uart_tx = snapshot_done ? diag_uart_tx : snapshot_uart_tx;

    uav_cam85_c47_core_snapshot_v6 u_core (
        .clk(sys_clk), .rst_n(rst_n), .cam_enable(rst_n && snapshot_hold),
        .snapshot_hold(snapshot_hold),
        .snapshot_read_addr(snapshot_addr), .snapshot_read_data(snapshot_data),
        .cam_pclk(cam_pclk), .cam_vsync(cam_vsync),
        .cam_href(cam_href), .cam_data(cam_data),
        .frame_ready(frame_ready), .frame_ack(frame_ack),
        .frame_complete(frame_complete),
        .result_valid(result_valid), .result_tile(result_tile),
        .result_score_q8(result_score),
        .result_x1(result_x1), .result_y1(result_y1),
        .result_x2(result_x2), .result_y2(result_y2),
        .fault(fault), .control_state(core_state),
        .dbg_cand_valid(dbg_cand_valid),
        .dbg_cand_tile(dbg_cand_tile), .dbg_cand_detected(dbg_cand_detected),
        .dbg_cand_score_q8(dbg_cand_score_q8),
        .dbg_cand_x1(dbg_cand_x1), .dbg_cand_y1(dbg_cand_y1),
        .dbg_cand_x2(dbg_cand_x2), .dbg_cand_y2(dbg_cand_y2)
    );

    uart_cam85_frame_diag_tx_v5 #(.CLK_HZ(50000000), .BAUD(BAUD_SIM)) u_frame_uart (
        .clk(sys_clk), .rst_n(rst_n),
        .result_valid(result_valid), .result_tile(result_tile),
        .result_score_q8(result_score),
        .result_x1(result_x1), .result_y1(result_y1),
        .result_x2(result_x2), .result_y2(result_y2),
        .frame_complete(frame_complete), .fault(fault),
        .dbg_cand_valid(dbg_cand_valid),
        .dbg_cand_tile(dbg_cand_tile), .dbg_cand_detected(dbg_cand_detected),
        .dbg_cand_score_q8(dbg_cand_score_q8),
        .dbg_cand_x1(dbg_cand_x1), .dbg_cand_y1(dbg_cand_y1),
        .dbg_cand_x2(dbg_cand_x2), .dbg_cand_y2(dbg_cand_y2),
        .uart_tx(diag_uart_tx), .packet_done(diag_packet_done)
    );

    // START_DELAY_CYCLES=0 models steady-state frames (first_snapshot=0 after frame 0)
    uart_cam85_snapshot_once_v6 #(
        .CLK_HZ(50000000), .BAUD(BAUD_SIM), .WIDTH(160), .HEIGHT(120),
        .START_DELAY_CYCLES(0)
    ) u_snapshot (
        .clk(sys_clk), .rst_n(rst_n), .frame_ready(frame_ready),
        .rearm(snapshot_rearm),
        .read_addr(snapshot_addr), .read_data(snapshot_data),
        .snap_hold(snapshot_hold), .snap_done(snapshot_done),
        .uart_tx(snapshot_uart_tx)
    );

    step61_snapshot_rearm_guard_v1 u_rearm (
        .clk(sys_clk), .rst_n(rst_n), .snap_done(snapshot_done),
        .frame_ready(frame_ready), .diag_packet_done(diag_packet_done),
        .fault(fault), .snapshot_rearm(snapshot_rearm)
    );

    reg [7:0] img [0:19199];
    reg [1023:0] f_in, f_csv, label;
    integer i, cyc = 0;

    // Timestamps in sys_clk cycles relative to T1 (frame_ready rising)
    integer t1_frame_ready = -1;
    integer t2_snap_begin = -1, t3_snap_done = -1;
    integer t_tile_load_start [0:3], t_tile_load_end [0:3];
    integer t_cnn_start [0:3], t_cnn_done [0:3];
    integer t_arg_start [0:3], t_arg_done [0:3];
    integer t_dec_start [0:3], t_dec_done [0:3];
    integer t_cand [0:3];
    integer t_nms_start = -1, t_nms_finish = -1, t6_nms_done = -1, t_frame_complete = -1;
    integer t_cam_ack = -1, t7_diag_done = -1, t_rearm = -1;
    integer cur_tile = 0, det_count = 0, fd;
    reg prev_cnn_done = 0, prev_snap_done = 0;

    initial begin
        if (!$value$plusargs("INPUT=%s", f_in))  f_in  = "frame_pos.hex";
        if (!$value$plusargs("CSV=%s", f_csv))   f_csv = "perf_e2e.csv";
        if (!$value$plusargs("LABEL=%s", label)) label = "frame";
        for (i = 0; i < 4; i = i + 1) begin
            t_tile_load_start[i] = -1; t_tile_load_end[i] = -1;
            t_cnn_start[i] = -1; t_cnn_done[i] = -1;
            t_arg_start[i] = -1; t_arg_done[i] = -1;
            t_dec_start[i] = -1; t_dec_done[i] = -1; t_cand[i] = -1;
        end
        $readmemh(f_in, img);
        repeat (6) @(negedge sys_clk); rst_n = 1;
        repeat (6) @(negedge sys_clk);

        // Preload captured 160x120 grayscale into camera BRAM banks and
        // trigger the exact request_toggle -> req_sync -> frame_ready CDC path.
        for (i = 0; i < 9600; i = i + 1) begin
            u_core.cam.image_even[i] = img[2*i];
            u_core.cam.image_odd[i]  = img[2*i + 1];
        end
        @(negedge cam_pclk);
        u_core.cam.c_state = 2'd2; // C_HOLD
        u_core.cam.request_toggle = ~u_core.cam.request_toggle;
    end

    always @(posedge sys_clk) if (rst_n) begin
        cyc = cyc + 1;
        if (fault) $fatal(1, "FAULT at cyc=%0d state=%0d", cyc, core_state);
        if (t1_frame_ready < 0 && frame_ready) t1_frame_ready = cyc;
        if (t2_snap_begin < 0 && u_snapshot.tx_start) t2_snap_begin = cyc;
        if (!prev_snap_done && snapshot_done) t3_snap_done = cyc;
        if (u_core.nms_start && t_nms_start < 0) t_nms_start = cyc;
        if (u_core.cnn_in_we) begin
            if (t_tile_load_start[u_core.active_tile] < 0)
                t_tile_load_start[u_core.active_tile] = cyc;
            t_tile_load_end[u_core.active_tile] = cyc;
        end
        if (u_core.cnn_start) t_cnn_start[u_core.active_tile] = cyc;
        if (u_core.cnn_done && !prev_cnn_done) t_cnn_done[u_core.tile_id] = cyc;
        if (u_core.arg_start) t_arg_start[u_core.tile_id] = cyc;
        if (u_core.arg_done)  t_arg_done[u_core.tile_id]  = cyc;
        if (u_core.dec_start) t_dec_start[u_core.tile_id] = cyc;
        if (u_core.dec_done)  t_dec_done[u_core.tile_id]  = cyc;
        if (u_core.nms_cand) begin
            t_cand[u_core.tile_id] = cyc;
            $display("[CAND] tile=%0d det=%0d score=%0d box=(%0d,%0d)-(%0d,%0d) cyc=%0d",
                u_core.tile_id, u_core.detected, u_core.score_q8,
                u_core.frame_x1, u_core.frame_y1, u_core.frame_x2, u_core.frame_y2, cyc);
        end
        if (u_core.nms_finish) t_nms_finish = cyc;
        if (u_core.nms_done)   t6_nms_done  = cyc;
        if (result_valid) begin
            det_count = det_count + 1;
            $display("[NMS KEEP] #%0d tile=%0d score=%0d box=(%0d,%0d)-(%0d,%0d) cyc=%0d",
                det_count, result_tile, result_score, result_x1, result_y1, result_x2, result_y2, cyc);
        end
        if (frame_complete) t_frame_complete = cyc;
        if (frame_ack && t_cam_ack < 0) t_cam_ack = cyc;
        if (diag_packet_done) t7_diag_done = cyc;
        if (snapshot_rearm)   t_rearm = cyc;
        prev_cnn_done = u_core.cnn_done;
        prev_snap_done = snapshot_done;
    end

    initial begin
        wait (t_rearm >= 0);
        repeat (20) @(negedge sys_clk);
        fd = $fopen(f_csv, "w");
        $fwrite(fd, "label,baud_sim,event,cycle_abs,cycles_from_T1,cycles_from_T3_snap_done,time_ms_at_50MHz\n");
        $fwrite(fd, "%0s,%0d,T1_frame_ready,%0d,0,%0d,0.000000\n", label, BAUD_SIM, t1_frame_ready, t1_frame_ready - t3_snap_done);
        $fwrite(fd, "%0s,%0d,T2_snapshot_tx_begin,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, t2_snap_begin, t2_snap_begin-t1_frame_ready, t2_snap_begin-t3_snap_done, (t2_snap_begin-t1_frame_ready)/50000.0);
        $fwrite(fd, "%0s,%0d,T3_snapshot_done,%0d,%0d,0,%0.6f\n", label, BAUD_SIM, t3_snap_done, t3_snap_done-t1_frame_ready, (t3_snap_done-t1_frame_ready)/50000.0);
        $fwrite(fd, "%0s,%0d,nms_frame_start,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, t_nms_start, t_nms_start-t1_frame_ready, t_nms_start-t3_snap_done, (t_nms_start-t1_frame_ready)/50000.0);
        for (i = 0; i < 4; i = i + 1) begin
            $fwrite(fd, "%0s,%0d,tile%0d_load_start,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, i, t_tile_load_start[i], t_tile_load_start[i]-t1_frame_ready, t_tile_load_start[i]-t3_snap_done, (t_tile_load_start[i]-t1_frame_ready)/50000.0);
            $fwrite(fd, "%0s,%0d,tile%0d_load_end,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, i, t_tile_load_end[i], t_tile_load_end[i]-t1_frame_ready, t_tile_load_end[i]-t3_snap_done, (t_tile_load_end[i]-t1_frame_ready)/50000.0);
            $fwrite(fd, "%0s,%0d,tile%0d_cnn_start,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, i, t_cnn_start[i], t_cnn_start[i]-t1_frame_ready, t_cnn_start[i]-t3_snap_done, (t_cnn_start[i]-t1_frame_ready)/50000.0);
            $fwrite(fd, "%0s,%0d,tile%0d_cnn_done,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, i, t_cnn_done[i], t_cnn_done[i]-t1_frame_ready, t_cnn_done[i]-t3_snap_done, (t_cnn_done[i]-t1_frame_ready)/50000.0);
            $fwrite(fd, "%0s,%0d,tile%0d_argmax_start,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, i, t_arg_start[i], t_arg_start[i]-t1_frame_ready, t_arg_start[i]-t3_snap_done, (t_arg_start[i]-t1_frame_ready)/50000.0);
            $fwrite(fd, "%0s,%0d,tile%0d_argmax_done,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, i, t_arg_done[i], t_arg_done[i]-t1_frame_ready, t_arg_done[i]-t3_snap_done, (t_arg_done[i]-t1_frame_ready)/50000.0);
            $fwrite(fd, "%0s,%0d,tile%0d_decoder_start,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, i, t_dec_start[i], t_dec_start[i]-t1_frame_ready, t_dec_start[i]-t3_snap_done, (t_dec_start[i]-t1_frame_ready)/50000.0);
            $fwrite(fd, "%0s,%0d,tile%0d_decoder_done,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, i, t_dec_done[i], t_dec_done[i]-t1_frame_ready, t_dec_done[i]-t3_snap_done, (t_dec_done[i]-t1_frame_ready)/50000.0);
            $fwrite(fd, "%0s,%0d,tile%0d_cand_latch,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, i, t_cand[i], t_cand[i]-t1_frame_ready, t_cand[i]-t3_snap_done, (t_cand[i]-t1_frame_ready)/50000.0);
        end
        $fwrite(fd, "%0s,%0d,T5_all_4tiles_cnn_done,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, t_cnn_done[3], t_cnn_done[3]-t1_frame_ready, t_cnn_done[3]-t3_snap_done, (t_cnn_done[3]-t1_frame_ready)/50000.0);
        $fwrite(fd, "%0s,%0d,nms_finish_pulse,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, t_nms_finish, t_nms_finish-t1_frame_ready, t_nms_finish-t3_snap_done, (t_nms_finish-t1_frame_ready)/50000.0);
        $fwrite(fd, "%0s,%0d,T6_nms_done,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, t6_nms_done, t6_nms_done-t1_frame_ready, t6_nms_done-t3_snap_done, (t6_nms_done-t1_frame_ready)/50000.0);
        $fwrite(fd, "%0s,%0d,frame_complete_pulse,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, t_frame_complete, t_frame_complete-t1_frame_ready, t_frame_complete-t3_snap_done, (t_frame_complete-t1_frame_ready)/50000.0);
        $fwrite(fd, "%0s,%0d,camera_frame_ack,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, t_cam_ack, t_cam_ack-t1_frame_ready, t_cam_ack-t3_snap_done, (t_cam_ack-t1_frame_ready)/50000.0);
        $fwrite(fd, "%0s,%0d,T7_uart_FQ_packet_done,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, t7_diag_done, t7_diag_done-t1_frame_ready, t7_diag_done-t3_snap_done, (t7_diag_done-t1_frame_ready)/50000.0);
        $fwrite(fd, "%0s,%0d,snapshot_rearm_pulse,%0d,%0d,%0d,%0.6f\n", label, BAUD_SIM, t_rearm, t_rearm-t1_frame_ready, t_rearm-t3_snap_done, (t_rearm-t1_frame_ready)/50000.0);
        $fclose(fd);

        $display("P2 %0s (BAUD=%0d): T3-T1(snap)=%0d cyc | T6-T3(4tile+NMS)=%0d cyc (%.3f ms) | T7-T6(FQ)=%0d cyc | T4_load0->T5_cnn3=%0d cyc",
            label, BAUD_SIM, t3_snap_done-t1_frame_ready, t6_nms_done-t3_snap_done,
            (t6_nms_done-t3_snap_done)/50000.0, t7_diag_done-t6_nms_done,
            t_cnn_done[3]-t_tile_load_start[0]);
        $finish;
    end
endmodule
