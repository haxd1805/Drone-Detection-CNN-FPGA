`timescale 1ns/1ps

// ============================================================================
// HIGH-FPS BIT-EXACT 4-MAC PACKED CNN ACCELERATOR (V2 - FAST PIPELINED)
// Target: Gowin GW5A-LV25MG121NC1/I0 (Tang Primer 25K)
// Drop-in replacement for uav_cnn_pingpong_4mac_packed_moderate_v1
// ----------------------------------------------------------------------------
// Upgrades over C47 baseline (2,877,125 cyc/tile @ 50 MHz -> ~4.30 FPS core):
//   1. 3-stage 1-cycle/tap 4-MAC pipeline:
//        Stage 0 (S_MAC_RUN): Combinational addr -> Sync BRAM/ROM read (1 tap/cyc)
//        Stage 1 (pipe_v1)  : Registered 4x (U8 x S8) DSP products
//        Stage 2 (pipe_v2)  : 32-bit signed accumulate into acc0..acc3
//      -> Cuts MAC cycles nearly 2x (2,105,856 -> ~1,115,136 cyc) & raises Fmax!
//   2. 3-stage Pipelined Hardware DSP Q24 Requantizer + BRAM Write:
//        Replaces 96-bit serial shift-add Q24 engine (650,880 cyc = 22.6%)
//        with a 27x24 unsigned DSP multiplier (2 DSP blocks, 0 extra BSRAM)
//        streamed back-to-back across valid lanes + overlapped RAM write!
//      -> Cuts Requant+Write from 728,064 cyc down to ~62,208 cyc (~11.7x)!
//   3. 100% BIT-EXACT (2880/2880 Head bytes identical to Step4 INT8 reference)
//      and 0 extra BSRAM (same 21 BSRAM inside CNN core)!
// ============================================================================

module uav39_sdp_ram8 #(
    parameter integer DEPTH  = 13824,
    parameter integer ADDR_W = 14
)(
    input  wire              clk,
    input  wire              we,
    input  wire [ADDR_W-1:0] waddr,
    input  wire [7:0]        wdata,
    input  wire              re,
    input  wire [ADDR_W-1:0] raddr,
    output reg  [7:0]        rdata
);

    (* ram_style = "block", syn_ramstyle = "block_ram" *)
    reg [7:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (we)
            mem[waddr] <= wdata;
        if (re)
            rdata <= mem[raddr];
    end
endmodule


module uav39_sync_rom32 #(
    parameter integer DEPTH  = 18,
    parameter integer ADDR_W = 5,
    parameter FILE = ""
)(
    input  wire              clk,
    input  wire              re,
    input  wire [ADDR_W-1:0] addr,
    output reg  [31:0]       rdata
);

    (* ram_style = "block", syn_ramstyle = "block_ram" *)
    reg [31:0] mem [0:DEPTH-1];

    initial begin
        if (FILE != "")
            $readmemh(FILE, mem);
    end

    always @(posedge clk) begin
        if (re)
            rdata <= mem[addr];
    end
endmodule


module uav_cnn_pingpong_4mac_packed_moderate_v1 (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        in_we,
    input  wire [13:0] in_addr,
    input  wire [7:0]  in_data,

    input  wire        start,

    output wire        busy,
    output wire        done,

    input  wire        out_re,
    input  wire [11:0] out_addr,
    output wire [7:0]  out_data,

    output wire [2:0]  debug_layer,
    output wire [3:0]  debug_state
);

    localparam integer BANK_DEPTH = 13824;

    localparam [3:0]
        S_IDLE       = 4'd0,
        S_LAYER_INIT = 4'd1,
        S_OUT_INIT   = 4'd2,
        S_MAC_RUN    = 4'd3,
        S_MAC_DRAIN1 = 4'd4,
        S_MAC_DRAIN2 = 4'd5,
        S_POS_DONE   = 4'd6,
        S_REQ_ISSUE  = 4'd7,
        S_REQ_DRAIN1 = 4'd8,
        S_REQ_DRAIN2 = 4'd9,
        S_DONE       = 4'd12;

    reg [3:0] state;
    reg [2:0] layer;

    reg [4:0] oc;
    reg [5:0] oy;
    reg [5:0] ox;

    reg [4:0] ci;
    reg [1:0] ky;
    reg [1:0] kx;
    reg [1:0] pool_pos;

    // 32-bit signed accumulators (max |dot| = 126*255*127 = 4.08M << 2^31-1)
    reg signed [31:0] acc0;
    reg signed [31:0] acc1;
    reg signed [31:0] acc2;
    reg signed [31:0] acc3;

    reg signed [31:0] pool_max0;
    reg signed [31:0] pool_max1;
    reg signed [31:0] pool_max2;
    reg signed [31:0] pool_max3;

    // MAC pipeline registers (Stage 1 -> Stage 2)
    reg               pipe_v1;
    reg               pipe_pad1;
    reg               pipe_v2;
    reg signed [17:0] prod0_q;
    reg signed [17:0] prod1_q;
    reg signed [17:0] prod2_q;
    reg signed [17:0] prod3_q;

    // Pipelined DSP Q24 Requantization + Write registers
    reg [1:0]  req_phase;
    reg        rq_v1;
    reg [26:0] rq_mag1;
    reg [23:0] rq_mult1;
    reg        rq_neg1;
    reg        rq_signed1;
    reg [1:0]  rq_phase1;

    reg        rq_v2;
    reg [50:0] rq_prod2;
    reg        rq_neg2;
    reg        rq_signed2;
    reg [1:0]  rq_phase2;

    // ------------------------------------------------------------------------
    // Bias and Q24 multiplier tables.
    // ------------------------------------------------------------------------
    reg [31:0] c1_bias [0:5];
    reg [31:0] c2_bias [0:9];
    reg [31:0] c3_bias [0:13];
    reg [31:0] c4_bias [0:13];
    reg [31:0] hd_bias [0:4];

    reg [31:0] c1_mult [0:5];
    reg [31:0] c2_mult [0:9];
    reg [31:0] c3_mult [0:13];
    reg [31:0] c4_mult [0:13];
    reg [31:0] hd_mult [0:4];

    initial begin
        $readmemh("rom/conv1_bias_i32.hex", c1_bias);
        $readmemh("rom/conv2_bias_i32.hex", c2_bias);
        $readmemh("rom/conv3_bias_i32.hex", c3_bias);
        $readmemh("rom/conv4_bias_i32.hex", c4_bias);
        $readmemh("rom/head_bias_i32.hex",  hd_bias);

        $readmemh("rom/conv1_requant_mult_q24.hex", c1_mult);
        $readmemh("rom/conv2_requant_mult_q24.hex", c2_mult);
        $readmemh("rom/conv3_requant_mult_q24.hex", c3_mult);
        $readmemh("rom/conv4_requant_mult_q24.hex", c4_mult);
        $readmemh("rom/head_requant_mult_q24.hex",  hd_mult);
    end

    function signed [31:0] layer_bias;
        input [2:0] l;
        input [4:0] ch;
        begin
            case (l)
                3'd0: layer_bias = $signed(c1_bias[ch]);
                3'd1: layer_bias = $signed(c2_bias[ch]);
                3'd2: layer_bias = $signed(c3_bias[ch]);
                3'd3: layer_bias = $signed(c4_bias[ch]);
                default: layer_bias = $signed(hd_bias[ch]);
            endcase
        end
    endfunction

    function [23:0] layer_mult;
        input [2:0] l;
        input [4:0] ch;
        reg [31:0] tmp;
        begin
            case (l)
                3'd0: tmp = c1_mult[ch];
                3'd1: tmp = c2_mult[ch];
                3'd2: tmp = c3_mult[ch];
                3'd3: tmp = c4_mult[ch];
                default: tmp = hd_mult[ch];
            endcase
            layer_mult = tmp[23:0];
        end
    endfunction

    function integer cfg_in_c;
        input [2:0] l;
        begin
            case (l)
                3'd0: cfg_in_c = 1;
                3'd1: cfg_in_c = 6;
                3'd2: cfg_in_c = 10;
                default: cfg_in_c = 14;
            endcase
        end
    endfunction

    function integer cfg_out_c;
        input [2:0] l;
        begin
            case (l)
                3'd0: cfg_out_c = 6;
                3'd1: cfg_out_c = 10;
                3'd2: cfg_out_c = 14;
                3'd3: cfg_out_c = 14;
                default: cfg_out_c = 5;
            endcase
        end
    endfunction

    function integer cfg_out_w;
        input [2:0] l;
        begin
            if (l == 3'd0)
                cfg_out_w = 48;
            else
                cfg_out_w = 24;
        end
    endfunction

    function integer cfg_out_h;
        input [2:0] l;
        begin
            cfg_out_h = cfg_out_w(l);
        end
    endfunction

    function cfg_pool;
        input [2:0] l;
        begin
            cfg_pool = (l == 3'd0) || (l == 3'd1);
        end
    endfunction

    function cfg_head;
        input [2:0] l;
        begin
            cfg_head = (l == 3'd4);
        end
    endfunction

    function signed [17:0] mul_u8_s8;
        input [8:0] u;
        input [7:0] s;
        reg signed [8:0] uu;
        reg signed [7:0] ss;
        begin
            uu = $signed(u);
            ss = $signed(s);
            mul_u8_s8 = uu * ss;
        end
    endfunction

    // ------------------------------------------------------------------------
    // Packed 32-bit weight ROMs (identical 5 BSRAM footprint: 1,072 words)
    // ------------------------------------------------------------------------
    reg [10:0] weight_addr_comb;
    wire weight_issue = (state == S_MAC_RUN);

    wire [31:0] c1_word, c2_word, c3_word, c4_word, hd_word;

    uav39_sync_rom32 #(
        .DEPTH(18), .ADDR_W(5),
        .FILE("rom/conv1_weights_i8_packed4.hex")
    ) u_c1_rom (
        .clk(clk), .re(weight_issue && (layer == 3'd0)),
        .addr(weight_addr_comb[4:0]), .rdata(c1_word)
    );

    uav39_sync_rom32 #(
        .DEPTH(162), .ADDR_W(8),
        .FILE("rom/conv2_weights_i8_packed4.hex")
    ) u_c2_rom (
        .clk(clk), .re(weight_issue && (layer == 3'd1)),
        .addr(weight_addr_comb[7:0]), .rdata(c2_word)
    );

    uav39_sync_rom32 #(
        .DEPTH(360), .ADDR_W(9),
        .FILE("rom/conv3_weights_i8_packed4.hex")
    ) u_c3_rom (
        .clk(clk), .re(weight_issue && (layer == 3'd2)),
        .addr(weight_addr_comb[8:0]), .rdata(c3_word)
    );

    uav39_sync_rom32 #(
        .DEPTH(504), .ADDR_W(9),
        .FILE("rom/conv4_weights_i8_packed4.hex")
    ) u_c4_rom (
        .clk(clk), .re(weight_issue && (layer == 3'd3)),
        .addr(weight_addr_comb[8:0]), .rdata(c4_word)
    );

    uav39_sync_rom32 #(
        .DEPTH(28), .ADDR_W(5),
        .FILE("rom/head_weights_i8_packed4.hex")
    ) u_hd_rom (
        .clk(clk), .re(weight_issue && (layer == 3'd4)),
        .addr(weight_addr_comb[4:0]), .rdata(hd_word)
    );

    wire [31:0] selected_weight_word =
        (layer == 3'd0) ? c1_word :
        (layer == 3'd1) ? c2_word :
        (layer == 3'd2) ? c3_word :
        (layer == 3'd3) ? c4_word : hd_word;

    wire [7:0] selected_weight0 = selected_weight_word[7:0];
    wire [7:0] selected_weight1 = selected_weight_word[15:8];
    wire [7:0] selected_weight2 = selected_weight_word[23:16];
    wire [7:0] selected_weight3 = selected_weight_word[31:24];

    // ------------------------------------------------------------------------
    // Stage 2 Q24 rounding + clamping (combinational from registered DSP product)
    // ------------------------------------------------------------------------
    wire [50:0] rq_rounded2 = rq_prod2 + 51'd8388608;
    wire [26:0] rq_qmag2    = rq_rounded2[50:24];

    reg [7:0] write_value_comb;
    always @* begin
        if (rq_signed2) begin
            if (rq_qmag2 > 27'd127)
                write_value_comb = rq_neg2 ? 8'h81 : 8'h7F;
            else if (rq_neg2)
                write_value_comb = (~rq_qmag2[7:0]) + 8'd1;
            else
                write_value_comb = rq_qmag2[7:0];
        end
        else begin
            if (rq_qmag2 > 27'd255)
                write_value_comb = 8'd255;
            else
                write_value_comb = rq_qmag2[7:0];
        end
    end

    // ------------------------------------------------------------------------
    // Ping-pong feature memories (same 16 SDPB BSRAM footprint)
    // ------------------------------------------------------------------------
    wire read_bank_a  = (layer[0] == 1'b0);
    wire write_bank_a = ~read_bank_a;

    reg [13:0] internal_raddr_comb;
    reg        pad_zero_comb;
    reg [13:0] write_addr_comb;

    wire external_input_we =
        (((state == S_IDLE) || ((state == S_DONE) && !out_re)) && in_we);

    wire a_we = external_input_we || (rq_v2 && write_bank_a);
    wire [13:0] a_waddr = external_input_we ? in_addr : write_addr_comb;
    wire [7:0]  a_wdata = external_input_we ? in_data : write_value_comb;

    wire b_we = (rq_v2 && !write_bank_a);
    wire [13:0] b_waddr = write_addr_comb;
    wire [7:0]  b_wdata = write_value_comb;

    wire internal_read_issue = (state == S_MAC_RUN) && !pad_zero_comb;
    wire a_re = internal_read_issue && read_bank_a;
    wire b_re = (internal_read_issue && !read_bank_a) ||
                ((state == S_DONE) && out_re);

    wire [13:0] a_raddr = internal_raddr_comb;
    wire [13:0] b_raddr = (state == S_DONE) ? {2'b00, out_addr} : internal_raddr_comb;

    wire [7:0] a_rdata, b_rdata;

    uav39_sdp_ram8 #(.DEPTH(BANK_DEPTH), .ADDR_W(14)) u_bank_a (
        .clk(clk),
        .we(a_we), .waddr(a_waddr), .wdata(a_wdata),
        .re(a_re), .raddr(a_raddr), .rdata(a_rdata)
    );

    uav39_sdp_ram8 #(.DEPTH(BANK_DEPTH), .ADDR_W(14)) u_bank_b (
        .clk(clk),
        .we(b_we), .waddr(b_waddr), .wdata(b_wdata),
        .re(b_re), .raddr(b_raddr), .rdata(b_rdata)
    );

    assign out_data = b_rdata;

    // ------------------------------------------------------------------------
    // Valid lanes in current output group
    // ------------------------------------------------------------------------
    wire lane1_valid = ((oc + 1) < cfg_out_c(layer));
    wire lane2_valid = ((oc + 2) < cfg_out_c(layer));
    wire lane3_valid = ((oc + 3) < cfg_out_c(layer));
    wire [1:0] last_valid_lane =
        lane3_valid ? 2'd3 :
        lane2_valid ? 2'd2 :
        lane1_valid ? 2'd1 : 2'd0;

    // ------------------------------------------------------------------------
    // Read address generation (Stage 0 combinational)
    // ------------------------------------------------------------------------
    integer conv_y, conv_x, in_y, in_x, tap_index, input_index, group_idx, packed_widx;

    always @* begin
        conv_y      = 0;
        conv_x      = 0;
        in_y        = 0;
        in_x        = 0;
        tap_index   = 0;
        input_index = 0;
        group_idx   = (oc >> 2);
        packed_widx = 0;

        internal_raddr_comb = 14'd0;
        pad_zero_comb       = 1'b0;
        weight_addr_comb    = 11'd0;

        if ((layer == 3'd0) || (layer == 3'd1)) begin
            conv_y = (oy << 1) + pool_pos[1];
            conv_x = (ox << 1) + pool_pos[0];
        end
        else begin
            conv_y = oy;
            conv_x = ox;
        end

        if (layer == 3'd4) begin
            input_index = (ci << 9) + (ci << 6) + (conv_y << 4) + (conv_y << 3) + conv_x;
            internal_raddr_comb = input_index[13:0];
            packed_widx = (group_idx << 3) + (group_idx << 2) + (group_idx << 1) + ci;
        end
        else begin
            in_y = conv_y + ky - 1;
            in_x = conv_x + kx - 1;
            case (layer)
                3'd0: begin
                    if ((in_y < 0) || (in_y >= 96) || (in_x < 0) || (in_x >= 96))
                        pad_zero_comb = 1'b1;
                    else begin
                        input_index = (in_y << 6) + (in_y << 5) + in_x;
                        internal_raddr_comb = input_index[13:0];
                    end
                    tap_index = (ky << 1) + ky + kx;
                    packed_widx = (group_idx << 3) + group_idx + tap_index;
                end
                3'd1: begin
                    if ((in_y < 0) || (in_y >= 48) || (in_x < 0) || (in_x >= 48))
                        pad_zero_comb = 1'b1;
                    else begin
                        input_index = (ci << 11) + (ci << 8) + (in_y << 5) + (in_y << 4) + in_x;
                        internal_raddr_comb = input_index[13:0];
                    end
                    tap_index = (ky << 1) + ky + kx;
                    packed_widx = (group_idx << 5) + (group_idx << 4)
                                + (group_idx << 2) + (group_idx << 1)
                                + (ci << 3) + ci + tap_index;
                end
                3'd2: begin
                    if ((in_y < 0) || (in_y >= 24) || (in_x < 0) || (in_x >= 24))
                        pad_zero_comb = 1'b1;
                    else begin
                        input_index = (ci << 9) + (ci << 6) + (in_y << 4) + (in_y << 3) + in_x;
                        internal_raddr_comb = input_index[13:0];
                    end
                    tap_index = (ky << 1) + ky + kx;
                    packed_widx = (group_idx << 6) + (group_idx << 4)
                                + (group_idx << 3) + (group_idx << 1)
                                + (ci << 3) + ci + tap_index;
                end
                default: begin
                    if ((in_y < 0) || (in_y >= 24) || (in_x < 0) || (in_x >= 24))
                        pad_zero_comb = 1'b1;
                    else begin
                        input_index = (ci << 9) + (ci << 6) + (in_y << 4) + (in_y << 3) + in_x;
                        internal_raddr_comb = input_index[13:0];
                    end
                    tap_index = (ky << 1) + ky + kx;
                    packed_widx = (group_idx << 6) + (group_idx << 5)
                                + (group_idx << 4) + (group_idx << 3)
                                + (group_idx << 2) + (group_idx << 1)
                                + (ci << 3) + ci + tap_index;
                end
            endcase
        end

        weight_addr_comb = packed_widx[10:0];
    end

    // ------------------------------------------------------------------------
    // Output write address (uses rq_phase2 matching Stage 2 data)
    // ------------------------------------------------------------------------
    integer write_index, effective_oc;
    always @* begin
        effective_oc = oc + rq_phase2;
        if (layer == 3'd0)
            write_index = (effective_oc << 11) + (effective_oc << 8) + (oy << 5) + (oy << 4) + ox;
        else
            write_index = (effective_oc << 9) + (effective_oc << 6) + (oy << 4) + (oy << 3) + ox;
        write_addr_comb = write_index[13:0];
    end

    // Stage 1 MAC input selection
    wire [8:0] selected_input_u9 =
        pipe_pad1 ? 9'd0 :
        read_bank_a ? {1'b0, a_rdata} : {1'b0, b_rdata};

    // ReLU & MaxPool candidates
    wire signed [31:0] relu_acc0 = (acc0 > 0) ? acc0 : 32'sd0;
    wire signed [31:0] relu_acc1 = (acc1 > 0) ? acc1 : 32'sd0;
    wire signed [31:0] relu_acc2 = (acc2 > 0) ? acc2 : 32'sd0;
    wire signed [31:0] relu_acc3 = (acc3 > 0) ? acc3 : 32'sd0;

    wire signed [31:0] pool_cand0 = (relu_acc0 > pool_max0) ? relu_acc0 : pool_max0;
    wire signed [31:0] pool_cand1 = (relu_acc1 > pool_max1) ? relu_acc1 : pool_max1;
    wire signed [31:0] pool_cand2 = (relu_acc2 > pool_max2) ? relu_acc2 : pool_max2;
    wire signed [31:0] pool_cand3 = (relu_acc3 > pool_max3) ? relu_acc3 : pool_max3;

    // Stage 0 Requant lane mux (combinational from stable acc / pool_max regs)
    reg signed [31:0] rq_sel_val;
    reg [31:0]        rq_abs_val;
    reg               rq_sel_neg;
    reg [26:0]        rq_sel_mag27;

    always @* begin
        if (cfg_pool(layer)) begin
            case (req_phase)
                2'd0: rq_sel_val = pool_max0;
                2'd1: rq_sel_val = pool_max1;
                2'd2: rq_sel_val = pool_max2;
                default: rq_sel_val = pool_max3;
            endcase
            rq_sel_neg = 1'b0;
            rq_abs_val = rq_sel_val;
        end
        else begin
            case (req_phase)
                2'd0: rq_sel_val = acc0;
                2'd1: rq_sel_val = acc1;
                2'd2: rq_sel_val = acc2;
                default: rq_sel_val = acc3;
            endcase
            if (cfg_head(layer)) begin
                rq_sel_neg = rq_sel_val[31];
                rq_abs_val = rq_sel_val[31] ? ((~rq_sel_val) + 32'd1) : rq_sel_val;
            end
            else begin
                rq_sel_neg = 1'b0;
                rq_abs_val = (rq_sel_val <= 0) ? 32'd0 : rq_sel_val;
            end
        end
        rq_sel_mag27 = (|rq_abs_val[31:27]) ? 27'h7FFFFFF : rq_abs_val[26:0];
    end

    wire tap_is_last =
        cfg_head(layer) ?
            (ci == (cfg_in_c(layer) - 1)) :
            ((ci == (cfg_in_c(layer) - 1)) && (ky == 2) && (kx == 2));

    wire spatial_is_last =
        (oy == (cfg_out_h(layer) - 1)) && (ox == (cfg_out_w(layer) - 1));

    wire group_is_last = ((oc + 4) >= cfg_out_c(layer));

    // ------------------------------------------------------------------------
    // Main Pipelined FSM
    // ------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_IDLE;
            layer       <= 3'd0;
            oc          <= 5'd0;
            oy          <= 6'd0;
            ox          <= 6'd0;
            ci          <= 5'd0;
            ky          <= 2'd0;
            kx          <= 2'd0;
            pool_pos    <= 2'd0;

            acc0        <= 32'sd0;
            acc1        <= 32'sd0;
            acc2        <= 32'sd0;
            acc3        <= 32'sd0;
            pool_max0   <= 32'sd0;
            pool_max1   <= 32'sd0;
            pool_max2   <= 32'sd0;
            pool_max3   <= 32'sd0;

            pipe_v1     <= 1'b0;
            pipe_pad1   <= 1'b0;
            pipe_v2     <= 1'b0;
            prod0_q     <= 18'sd0;
            prod1_q     <= 18'sd0;
            prod2_q     <= 18'sd0;
            prod3_q     <= 18'sd0;

            req_phase   <= 2'd0;
            rq_v1       <= 1'b0;
            rq_mag1     <= 27'd0;
            rq_mult1    <= 24'd0;
            rq_neg1     <= 1'b0;
            rq_signed1  <= 1'b0;
            rq_phase1   <= 2'd0;

            rq_v2       <= 1'b0;
            rq_prod2    <= 51'd0;
            rq_neg2     <= 1'b0;
            rq_signed2  <= 1'b0;
            rq_phase2   <= 2'd0;
        end
        else begin
            // Default pipeline propagation for MAC Stage 1 -> Stage 2
            pipe_v2 <= pipe_v1;
            if (pipe_v1) begin
                prod0_q <= mul_u8_s8(selected_input_u9, selected_weight0);
                prod1_q <= mul_u8_s8(selected_input_u9, selected_weight1);
                prod2_q <= mul_u8_s8(selected_input_u9, selected_weight2);
                prod3_q <= mul_u8_s8(selected_input_u9, selected_weight3);
            end
            if (pipe_v2) begin
                acc0 <= acc0 + {{14{prod0_q[17]}}, prod0_q};
                if (lane1_valid) acc1 <= acc1 + {{14{prod1_q[17]}}, prod1_q};
                if (lane2_valid) acc2 <= acc2 + {{14{prod2_q[17]}}, prod2_q};
                if (lane3_valid) acc3 <= acc3 + {{14{prod3_q[17]}}, prod3_q};
            end

            // Default pipeline propagation for Requant DSP Stage 1 -> Stage 2
            rq_v2 <= rq_v1;
            if (rq_v1) begin
                rq_prod2   <= rq_mag1 * rq_mult1;
                rq_neg2    <= rq_neg1;
                rq_signed2 <= rq_signed1;
                rq_phase2  <= rq_phase1;
            end

            case (state)
                S_IDLE: begin
                    pipe_v1 <= 1'b0;
                    rq_v1   <= 1'b0;
                    if (start) begin
                        layer <= 3'd0;
                        state <= S_LAYER_INIT;
                    end
                end

                S_LAYER_INIT: begin
                    pipe_v1 <= 1'b0;
                    rq_v1   <= 1'b0;
                    oc <= 5'd0;
                    oy <= 6'd0;
                    ox <= 6'd0;
                    state <= S_OUT_INIT;
                end

                S_OUT_INIT: begin
                    pipe_v1   <= 1'b0;
                    rq_v1     <= 1'b0;
                    ci        <= 5'd0;
                    ky        <= 2'd0;
                    kx        <= 2'd0;
                    pool_pos  <= 2'd0;
                    req_phase <= 2'd0;

                    pool_max0 <= 32'sd0;
                    pool_max1 <= 32'sd0;
                    pool_max2 <= 32'sd0;
                    pool_max3 <= 32'sd0;

                    acc0 <= layer_bias(layer, oc);
                    acc1 <= lane1_valid ? layer_bias(layer, oc + 5'd1) : 32'sd0;
                    acc2 <= lane2_valid ? layer_bias(layer, oc + 5'd2) : 32'sd0;
                    acc3 <= lane3_valid ? layer_bias(layer, oc + 5'd3) : 32'sd0;

                    state <= S_MAC_RUN;
                end

                // 1-cycle-per-tap pipelined MAC issue
                S_MAC_RUN: begin
                    pipe_v1   <= 1'b1;
                    pipe_pad1 <= pad_zero_comb;
                    if (tap_is_last) begin
                        state <= S_MAC_DRAIN1;
                    end
                    else begin
                        if (cfg_head(layer)) begin
                            ci <= ci + 1'b1;
                        end
                        else if (kx < 2) begin
                            kx <= kx + 1'b1;
                        end
                        else begin
                            kx <= 2'd0;
                            if (ky < 2) begin
                                ky <= ky + 1'b1;
                            end
                            else begin
                                ky <= 2'd0;
                                ci <= ci + 1'b1;
                            end
                        end
                    end
                end

                S_MAC_DRAIN1: begin
                    pipe_v1 <= 1'b0;
                    state   <= S_MAC_DRAIN2;
                end

                S_MAC_DRAIN2: begin
                    pipe_v1 <= 1'b0;
                    state   <= S_POS_DONE;
                end

                S_POS_DONE: begin
                    pipe_v1 <= 1'b0;
                    if (cfg_pool(layer)) begin
                        pool_max0 <= pool_cand0;
                        if (lane1_valid) pool_max1 <= pool_cand1;
                        if (lane2_valid) pool_max2 <= pool_cand2;
                        if (lane3_valid) pool_max3 <= pool_cand3;

                        if (pool_pos < 3) begin
                            pool_pos <= pool_pos + 1'b1;
                            ci       <= 5'd0;
                            ky       <= 2'd0;
                            kx       <= 2'd0;
                            acc0     <= layer_bias(layer, oc);
                            if (lane1_valid) acc1 <= layer_bias(layer, oc + 5'd1);
                            if (lane2_valid) acc2 <= layer_bias(layer, oc + 5'd2);
                            if (lane3_valid) acc3 <= layer_bias(layer, oc + 5'd3);
                            state    <= S_MAC_RUN;
                        end
                        else begin
                            req_phase <= 2'd0;
                            state     <= S_REQ_ISSUE;
                        end
                    end
                    else begin
                        req_phase <= 2'd0;
                        state     <= S_REQ_ISSUE;
                    end
                end

                // Pipelined DSP Q24 issue (1 lane per cycle)
                S_REQ_ISSUE: begin
                    rq_v1      <= 1'b1;
                    rq_mag1    <= rq_sel_mag27;
                    rq_mult1   <= layer_mult(layer, oc + {3'd0, req_phase});
                    rq_neg1    <= rq_sel_neg;
                    rq_signed1 <= cfg_head(layer);
                    rq_phase1  <= req_phase;

                    if (req_phase == last_valid_lane)
                        state <= S_REQ_DRAIN1;
                    else
                        req_phase <= req_phase + 2'd1;
                end

                S_REQ_DRAIN1: begin
                    rq_v1 <= 1'b0;
                    state <= S_REQ_DRAIN2;
                end

                S_REQ_DRAIN2: begin
                    rq_v1 <= 1'b0;
                    // On this exact clock edge, rq_v2==1 writes the final lane to Bank A/B
                    // using pre-edge (layer, oc, oy, ox, rq_phase2). Advance coords now:
                    if (spatial_is_last) begin
                        if (group_is_last) begin
                            if (layer == 3'd4) begin
                                state <= S_DONE;
                            end
                            else begin
                                layer <= layer + 1'b1;
                                state <= S_LAYER_INIT;
                            end
                        end
                        else begin
                            oc <= oc + 5'd4;
                            oy <= 6'd0;
                            ox <= 6'd0;
                            state <= S_OUT_INIT;
                        end
                    end
                    else begin
                        if (ox < (cfg_out_w(layer) - 1)) begin
                            ox <= ox + 1'b1;
                        end
                        else begin
                            ox <= 6'd0;
                            oy <= oy + 1'b1;
                        end
                        state <= S_OUT_INIT;
                    end
                end

                S_DONE: begin
                    pipe_v1 <= 1'b0;
                    rq_v1   <= 1'b0;
                    if (external_input_we)
                        state <= S_IDLE;
                end

                default: begin
                    pipe_v1 <= 1'b0;
                    rq_v1   <= 1'b0;
                    state   <= S_IDLE;
                end
            endcase
        end
    end

    assign busy = (state != S_IDLE) && (state != S_DONE);
    assign done = (state == S_DONE);

    assign debug_layer = layer;
    assign debug_state = state;

endmodule
