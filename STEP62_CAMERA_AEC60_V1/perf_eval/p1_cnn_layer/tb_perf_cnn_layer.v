`timescale 1ns/1ps
// ============================================================================
// P1 PERFORMANCE TESTBENCH - STEP62 CNN (READ-ONLY USE OF CHECKPOINT RTL)
// DUT : STEP62_CAMERA_AEC60_V1/.../src/uav_cnn_pingpong_4mac_packed_moderate_v1.v
// ROM : same src/rom/*.hex as the bitstream (run vvp with cwd = .../src)
// Measures cycles per layer and per FSM state. Does NOT modify any RTL.
// ============================================================================
module tb_perf_cnn_layer;
    localparam real F_CLK_HZ = 50.0e6;   // sys_clk, SDC period 20 ns, no PLL

    reg clk = 0; always #10 clk = ~clk;  // 20 ns -> 50 MHz
    reg rst_n = 0, in_we = 0, start = 0, out_re = 0;
    reg [13:0] in_addr = 0; reg [7:0] in_data = 0;
    reg [11:0] out_addr = 0;
    wire busy, done; wire [7:0] out_data;
    wire [2:0] debug_layer; wire [3:0] debug_state;

    uav_cnn_pingpong_4mac_packed_moderate_v1 dut(
        .clk(clk), .rst_n(rst_n), .in_we(in_we), .in_addr(in_addr), .in_data(in_data),
        .start(start), .busy(busy), .done(done), .out_re(out_re), .out_addr(out_addr),
        .out_data(out_data), .debug_layer(debug_layer), .debug_state(debug_state));

    reg [7:0] input_px [0:9215];
    reg [7:0] head_out [0:2879];

    integer cnt [0:79];
    integer mac_cnt [0:4];
    integer lstart [0:4];
    integer lend   [0:4];
    integer cyc = 0, start_cyc = -1, done_cyc = -1, load_start_cyc = -1, load_end_cyc = -1;
    integer i, l, s, fd, lanes, total_busy, total_mac;
    reg [1023:0] f_in, f_csv, f_scsv, f_head, label;
    reg running = 0;

    function integer out_c; input integer ll;
        begin
            case (ll) 0: out_c = 6; 1: out_c = 10; 2: out_c = 14; 3: out_c = 14; default: out_c = 5; endcase
        end
    endfunction

    function integer mac_theory; input integer ll;
        begin
            case (ll)
                0: mac_theory = 96*96*6*1*9;
                1: mac_theory = 48*48*10*6*9;
                2: mac_theory = 24*24*14*10*9;
                3: mac_theory = 24*24*14*14*9;
                default: mac_theory = 24*24*5*14;
            endcase
        end
    endfunction

    initial begin
        if (!$value$plusargs("INPUT=%s", f_in))     f_in   = "input.hex";
        if (!$value$plusargs("CSV=%s", f_csv))      f_csv  = "perf_layers.csv";
        if (!$value$plusargs("STATECSV=%s", f_scsv)) f_scsv = "perf_states.csv";
        if (!$value$plusargs("HEADOUT=%s", f_head)) f_head = "head_out.hex";
        if (!$value$plusargs("LABEL=%s", label))    label  = "tile";
        for (i = 0; i < 80; i = i + 1) cnt[i] = 0;
        for (i = 0; i < 5; i = i + 1) begin mac_cnt[i] = 0; lstart[i] = -1; lend[i] = -1; end
        $readmemh(f_in, input_px);

        repeat (4) @(negedge clk); rst_n = 1;
        load_start_cyc = cyc;
        for (i = 0; i < 9216; i = i + 1) begin
            @(negedge clk); in_we = 1; in_addr = i; in_data = input_px[i];
        end
        @(negedge clk); in_we = 0; in_addr = 0; in_data = 0; load_end_cyc = cyc; start = 1;
        @(negedge clk); start = 0;
    end

    always @(posedge clk) begin
        cyc = cyc + 1;
        if (rst_n && !running && start_cyc < 0 && start && dut.state == 4'd0) begin
            running = 1; start_cyc = cyc;
        end
        if (cyc > 8000000) $fatal(1, "timeout cyc=%0d layer=%0d state=%0d", cyc, debug_layer, debug_state);
    end

    always @(negedge clk) if (rst_n) begin
        if (running && dut.state != 4'd0 && dut.state != 4'd12) begin
            l = dut.layer; s = dut.state;
            cnt[l*16 + s] = cnt[l*16 + s] + 1;
            if (lstart[l] < 0) lstart[l] = cyc;
            lend[l] = cyc;
            if (s == 5) begin
                lanes = 1;
                if ((dut.oc + 1) < out_c(l)) lanes = lanes + 1;
                if ((dut.oc + 2) < out_c(l)) lanes = lanes + 1;
                if ((dut.oc + 3) < out_c(l)) lanes = lanes + 1;
                mac_cnt[l] = mac_cnt[l] + lanes;
            end
        end
        if (running && done && done_cyc < 0) begin
            done_cyc = cyc; running = 0;
        end
    end

    initial begin
        wait (done_cyc >= 0);
        for (i = 0; i < 2880; i = i + 1) begin
            @(negedge clk); out_re = 1; out_addr = i;
            @(posedge clk); #1; head_out[i] = out_data;
        end
        @(negedge clk); out_re = 0;
        $writememh(f_head, head_out);

        total_busy = 0; total_mac = 0;
        fd = $fopen(f_csv, "w");
        $fwrite(fd, "label,layer,start_cycle,end_cycle,cycles,mac_issue_accum_cycles,pos_done_pool_cycles,requant_cycles,write_advance_cycles,init_cycles,mac_measured,mac_theory,clock_hz,time_ms\n");
        for (l = 0; l < 5; l = l + 1) begin
            total_busy = total_busy + (lend[l] - lstart[l] + 1);
            total_mac  = total_mac + mac_cnt[l];
            $fwrite(fd, "%0s,%0s,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0.6f\n",
                label,
                (l==0)?"Conv1+Pool1":(l==1)?"Conv2+Pool2":(l==2)?"Conv3":(l==3)?"Conv4":"Head1x1",
                lstart[l], lend[l], lend[l]-lstart[l]+1,
                cnt[l*16+4] + cnt[l*16+5],
                cnt[l*16+6],
                cnt[l*16+7] + cnt[l*16+8] + cnt[l*16+9],
                cnt[l*16+10] + cnt[l*16+11],
                cnt[l*16+1] + cnt[l*16+2] + cnt[l*16+3],
                mac_cnt[l], mac_theory(l), 50000000,
                1000.0 * (lend[l]-lstart[l]+1) / F_CLK_HZ);
        end
        $fwrite(fd, "%0s,CNN_tile_start_to_done,%0d,%0d,%0d,,,,,,%0d,%0d,50000000,%0.6f\n",
            label, start_cyc, done_cyc, done_cyc - start_cyc, total_mac, 3523968,
            1000.0 * (done_cyc - start_cyc) / F_CLK_HZ);
        $fwrite(fd, "%0s,input_load_9216px,%0d,%0d,%0d,,,,,,,,50000000,%0.6f\n",
            label, load_start_cyc, load_end_cyc, load_end_cyc - load_start_cyc,
            1000.0 * (load_end_cyc - load_start_cyc) / F_CLK_HZ);
        $fclose(fd);

        fd = $fopen(f_scsv, "w");
        $fwrite(fd, "label,layer,state_id,state_name,cycles\n");
        for (l = 0; l < 5; l = l + 1)
            for (s = 1; s < 12; s = s + 1)
                $fwrite(fd, "%0s,%0d,%0d,%0s,%0d\n", label, l, s,
                    (s==1)?"S_LAYER_INIT":(s==2)?"S_OUT_INIT":(s==3)?"S_MAC_ADDR":(s==4)?"S_MAC_ISSUE":
                    (s==5)?"S_MAC_ACCUM":(s==6)?"S_POS_DONE":(s==7)?"S_REQ_MUL":(s==8)?"S_REQ_ROUND":
                    (s==9)?"S_REQ_FINISH":(s==10)?"S_WRITE":"S_ADVANCE", cnt[l*16+s]);
        $fclose(fd);

        $display("P1 %0s: start=%0d done=%0d CNN_cycles=%0d (%.3f ms @50MHz) busy_sum=%0d MAC=%0d/3523968",
            label, start_cyc, done_cyc, done_cyc - start_cyc,
            1000.0 * (done_cyc - start_cyc) / F_CLK_HZ, total_busy, total_mac);
        $finish;
    end
endmodule
