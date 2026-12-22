`timescale 1ns/1ps

// ============================================================================
// C44 ISOLATED EARLY-EXIT Q24 VARIANT - SAME TOP MODULE NAME AS C39.
// Do not compile C39 and C44 RTL together; no FPGA validation.
// C46 two-cycle MAC scheduling experiment. C44 baseline untouched.
// Combinational addresses are sampled by synchronous RAM/ROM during ISSUE.
// Must validate full bit-exact and Gowin timing before FPGA use.
// EXPERIMENTAL MODERATE 6-10-14-14 - isolated 4MAC RTL, NOT FPGA VERIFIED
//
// Derived from the verified 2-MAC ping-pong design.
// One feature value is shared by four parallel MAC lanes:
//   oc, oc+1, oc+2, oc+3.
//
// Feature-map bandwidth remains one byte/cycle.  Weight ROMs expose four
// synchronous read ports; synthesis may replicate ROM storage to realize
// those ports.
//
// Arithmetic is unchanged from the integer golden reference:
//   activation U8, weight S8, signed accumulator, Q24 requantization,
//   round-to-nearest / half-away-from-zero,
//   Conv1..4 ReLU, signed Head output.
//
// IMPORTANT: Script39 tests ROM+addresses ONLY.
//   * FIRST verify 2880/2880 exact match to Script36 INTEGER reference in Icarus.
//   * Only after exact PASS, synthesize/P&R on Tang Primer 25K.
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

    // One 32-bit ROM word contains four signed INT8 weights:
    //   rdata[ 7: 0] = lane 0 / oc+0
    //   rdata[15: 8] = lane 1 / oc+1
    //   rdata[23:16] = lane 2 / oc+2
    //   rdata[31:24] = lane 3 / oc+3
    //
    // This avoids implementing four independent read ports, which caused
    // Gowin to replicate the weight ROMs in the previous 4-MAC design.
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
        S_IDLE        = 4'd0,
        S_LAYER_INIT  = 4'd1,
        S_OUT_INIT    = 4'd2,
        S_MAC_ADDR    = 4'd3,
        S_MAC_ISSUE   = 4'd4,
        S_MAC_ACCUM   = 4'd5,
        S_POS_DONE    = 4'd6,
        S_REQ_MUL     = 4'd7,
        S_REQ_ROUND   = 4'd8,
        S_REQ_FINISH  = 4'd9,
        S_WRITE       = 4'd10,
        S_ADVANCE     = 4'd11,
        S_DONE        = 4'd12;

    reg [3:0] state;
    reg [2:0] layer;

    // oc is the first channel in the current group of up to four outputs.
    reg [4:0] oc;
    reg [5:0] oy;
    reg [5:0] ox;

    reg [4:0] ci;
    reg [1:0] ky;
    reg [1:0] kx;
    reg [1:0] pool_pos;

    reg signed [63:0] acc0;
    reg signed [63:0] acc1;
    reg signed [63:0] acc2;
    reg signed [63:0] acc3;

    reg signed [63:0] pool_max0;
    reg signed [63:0] pool_max1;
    reg signed [63:0] pool_max2;
    reg signed [63:0] pool_max3;

    // Which member of the current 4-channel group is being requantized/written.
    reg [1:0] group_phase;

    reg [7:0] write_value;
    reg       pad_zero_q;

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
        $readmemh("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/conv1_bias_i32.hex", c1_bias);
        $readmemh("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/conv2_bias_i32.hex", c2_bias);
        $readmemh("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/conv3_bias_i32.hex", c3_bias);
        $readmemh("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/conv4_bias_i32.hex", c4_bias);
        $readmemh("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/head_bias_i32.hex",  hd_bias);

        $readmemh("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/conv1_requant_mult_q24.hex", c1_mult);
        $readmemh("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/conv2_requant_mult_q24.hex", c2_mult);
        $readmemh("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/conv3_requant_mult_q24.hex", c3_mult);
        $readmemh("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/conv4_requant_mult_q24.hex", c4_mult);
        $readmemh("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/head_requant_mult_q24.hex",  hd_mult);
    end

    function [31:0] layer_bias;
        input [2:0] l;
        input [4:0] ch;
        begin
            case (l)
                3'd0: layer_bias = c1_bias[ch];
                3'd1: layer_bias = c2_bias[ch];
                3'd2: layer_bias = c3_bias[ch];
                3'd3: layer_bias = c4_bias[ch];
                default: layer_bias = hd_bias[ch];
            endcase
        end
    endfunction

    function [31:0] layer_mult;
        input [2:0] l;
        input [4:0] ch;
        begin
            case (l)
                3'd0: layer_mult = c1_mult[ch];
                3'd1: layer_mult = c2_mult[ch];
                3'd2: layer_mult = c3_mult[ch];
                3'd3: layer_mult = c4_mult[ch];
                default: layer_mult = hd_mult[ch];
            endcase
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

    function signed [63:0] bias_s64;
        input [31:0] b;
        begin
            bias_s64 = {{32{b[31]}}, b};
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
    // Shared serial Q24 requantization engine.
    // ------------------------------------------------------------------------
    reg        req_signed;
    reg        req_negative;
    reg [5:0]  req_count;
    reg [31:0] req_multiplier;
    reg [95:0] req_multiplicand;
    reg [95:0] req_product;
    reg [95:0] req_rounded;

    wire [95:0] req_qmag = req_rounded >> 24;

    // ------------------------------------------------------------------------
    // Packed 32-bit weight ROM interface.
    //
    // Original 4-MAC:
    //   four byte-wide read ports -> ROM replication.
    //
    // Packed 4-MAC:
    //   one 32-bit word per tap -> {lane3,lane2,lane1,lane0}.
    // ------------------------------------------------------------------------
    reg [10:0] weight_addr_comb;

    wire weight_issue = (state == S_MAC_ISSUE);

    wire [31:0] c1_word;
    wire [31:0] c2_word;
    wire [31:0] c3_word;
    wire [31:0] c4_word;
    wire [31:0] hd_word;

    // Packed depths:
    // Conv1: ceil(6/4)  * 9   = 18
    // Conv2: ceil(10/4) * 54  = 162
    // Conv3: ceil(14/4) * 90 = 360
    // Conv4: ceil(14/4) * 126 = 504
    // Head : ceil(5/4)  * 14  = 28

    uav39_sync_rom32 #(
        .DEPTH(18), .ADDR_W(5),
        .FILE("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/conv1_weights_i8_packed4.hex")
    ) u_c1_rom (
        .clk(clk),
        .re(weight_issue && (layer == 3'd0)),
        .addr(weight_addr_comb[4:0]),
        .rdata(c1_word)
    );

    uav39_sync_rom32 #(
        .DEPTH(162), .ADDR_W(8),
        .FILE("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/conv2_weights_i8_packed4.hex")
    ) u_c2_rom (
        .clk(clk),
        .re(weight_issue && (layer == 3'd1)),
        .addr(weight_addr_comb[7:0]),
        .rdata(c2_word)
    );

    uav39_sync_rom32 #(
        .DEPTH(360), .ADDR_W(9),
        .FILE("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/conv3_weights_i8_packed4.hex")
    ) u_c3_rom (
        .clk(clk),
        .re(weight_issue && (layer == 3'd2)),
        .addr(weight_addr_comb[8:0]),
        .rdata(c3_word)
    );

    uav39_sync_rom32 #(
        .DEPTH(504), .ADDR_W(9),
        .FILE("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/conv4_weights_i8_packed4.hex")
    ) u_c4_rom (
        .clk(clk),
        .re(weight_issue && (layer == 3'd3)),
        .addr(weight_addr_comb[8:0]),
        .rdata(c4_word)
    );

    uav39_sync_rom32 #(
        .DEPTH(28), .ADDR_W(5),
        .FILE("C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/reports/roboflow_c47_gowin_synth_step42/20261028_203510_736697/rom/head_weights_i8_packed4.hex")
    ) u_hd_rom (
        .clk(clk),
        .re(weight_issue && (layer == 3'd4)),
        .addr(weight_addr_comb[4:0]),
        .rdata(hd_word)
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
    // Ping-pong feature memories.
    // ------------------------------------------------------------------------
    wire read_bank_a  = (layer[0] == 1'b0);
    wire write_bank_a = ~read_bank_a;

    reg [13:0] internal_raddr_comb;
    reg        pad_zero_comb;

    reg [13:0] write_addr_comb;

    wire external_input_we =
        (((state == S_IDLE) || ((state == S_DONE) && !out_re)) && in_we);

    wire a_we =
        external_input_we ||
        ((state == S_WRITE) && write_bank_a);

    wire [13:0] a_waddr =
        external_input_we ? in_addr : write_addr_comb;

    wire [7:0] a_wdata =
        external_input_we ? in_data : write_value;

    wire b_we =
        (state == S_WRITE) && !write_bank_a;

    wire [13:0] b_waddr = write_addr_comb;
    wire [7:0]  b_wdata = write_value;

    wire internal_read_issue =
        (state == S_MAC_ISSUE) && !pad_zero_comb;

    wire a_re = internal_read_issue && read_bank_a;

    wire b_re =
        (internal_read_issue && !read_bank_a) ||
        ((state == S_DONE) && out_re);

    wire [13:0] a_raddr = internal_raddr_comb;

    wire [13:0] b_raddr =
        (state == S_DONE) ? {2'b00, out_addr} : internal_raddr_comb;

    wire [7:0] a_rdata;
    wire [7:0] b_rdata;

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
    // Valid lanes in current output group.
    // ------------------------------------------------------------------------
    wire lane1_valid = ((oc + 1) < cfg_out_c(layer));
    wire lane2_valid = ((oc + 2) < cfg_out_c(layer));
    wire lane3_valid = ((oc + 3) < cfg_out_c(layer));

    // ------------------------------------------------------------------------
    // Address generation.
    //
    // oc advances by four channels.  Therefore group_idx = oc/4.
    // A packed ROM address selects one tap for the whole 4-channel group.
    // ------------------------------------------------------------------------
    integer conv_y;
    integer conv_x;
    integer in_y;
    integer in_x;
    integer tap_index;
    integer input_index;
    integer group_idx;
    integer packed_widx;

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
            input_index =
                (ci << 9) + (ci << 6)
                + (conv_y << 4) + (conv_y << 3)
                + conv_x;

            internal_raddr_comb = input_index[13:0];

            // Packed Head stride per group = 14.
            packed_widx =
                (group_idx << 3) + (group_idx << 2)
                + (group_idx << 1) + ci;
        end
        else begin
            in_y = conv_y + ky - 1;
            in_x = conv_x + kx - 1;

            case (layer)
                3'd0: begin
                    if ((in_y < 0) || (in_y >= 96) ||
                        (in_x < 0) || (in_x >= 96)) begin
                        pad_zero_comb = 1'b1;
                    end
                    else begin
                        input_index =
                            (in_y << 6) + (in_y << 5) + in_x;
                        internal_raddr_comb = input_index[13:0];
                    end

                    tap_index = (ky << 1) + ky + kx;

                    // Packed Conv1 stride per group = 9.
                    packed_widx =
                        (group_idx << 3) + group_idx + tap_index;
                end

                3'd1: begin
                    if ((in_y < 0) || (in_y >= 48) ||
                        (in_x < 0) || (in_x >= 48)) begin
                        pad_zero_comb = 1'b1;
                    end
                    else begin
                        input_index =
                            (ci << 11) + (ci << 8)
                            + (in_y << 5) + (in_y << 4)
                            + in_x;
                        internal_raddr_comb = input_index[13:0];
                    end

                    tap_index = (ky << 1) + ky + kx;

                    // Packed Conv2 stride per group = 54.
                    packed_widx =
                        (group_idx << 5) + (group_idx << 4)
                        + (group_idx << 2) + (group_idx << 1)
                        + (ci << 3) + ci + tap_index;
                end

                3'd2: begin
                    if ((in_y < 0) || (in_y >= 24) ||
                        (in_x < 0) || (in_x >= 24)) begin
                        pad_zero_comb = 1'b1;
                    end
                    else begin
                        input_index =
                            (ci << 9) + (ci << 6)
                            + (in_y << 4) + (in_y << 3)
                            + in_x;
                        internal_raddr_comb = input_index[13:0];
                    end

                    tap_index = (ky << 1) + ky + kx;

                    // Packed Conv3 stride per group = 90.
                    packed_widx =
                        (group_idx << 6) + (group_idx << 4)
                        + (group_idx << 3) + (group_idx << 1)
                        + (ci << 3) + ci + tap_index;
                end

                default: begin
                    if ((in_y < 0) || (in_y >= 24) ||
                        (in_x < 0) || (in_x >= 24)) begin
                        pad_zero_comb = 1'b1;
                    end
                    else begin
                        input_index =
                            (ci << 9) + (ci << 6)
                            + (in_y << 4) + (in_y << 3)
                            + in_x;
                        internal_raddr_comb = input_index[13:0];
                    end

                    tap_index = (ky << 1) + ky + kx;

                    // Packed Conv4 stride per group = 126.
                    packed_widx =
                        (group_idx << 6) + (group_idx << 5)
                        + (group_idx << 4) + (group_idx << 3)
                        + (group_idx << 2) + (group_idx << 1)
                        + (ci << 3) + ci + tap_index;
                end
            endcase
        end

        weight_addr_comb = packed_widx[10:0];
    end

    // ------------------------------------------------------------------------
    // Output write address.
    // ------------------------------------------------------------------------
    integer write_index;
    integer effective_oc;

    always @* begin
        effective_oc = oc + group_phase;
        write_index = 0;

        if (layer == 3'd0) begin
            write_index =
                (effective_oc << 11) + (effective_oc << 8)
                + (oy << 5) + (oy << 4)
                + ox;
        end
        else begin
            write_index =
                (effective_oc << 9) + (effective_oc << 6)
                + (oy << 4) + (oy << 3)
                + ox;
        end

        write_addr_comb = write_index[13:0];
    end

    wire [8:0] selected_input_u9 =
        pad_zero_q ? 9'd0 :
        read_bank_a ? {1'b0, a_rdata} : {1'b0, b_rdata};

    wire signed [17:0] mac_product0 =
        mul_u8_s8(selected_input_u9, selected_weight0);
    wire signed [17:0] mac_product1 =
        mul_u8_s8(selected_input_u9, selected_weight1);
    wire signed [17:0] mac_product2 =
        mul_u8_s8(selected_input_u9, selected_weight2);
    wire signed [17:0] mac_product3 =
        mul_u8_s8(selected_input_u9, selected_weight3);

    wire signed [63:0] relu_acc0 = (acc0 > 0) ? acc0 : 64'sd0;
    wire signed [63:0] relu_acc1 = (acc1 > 0) ? acc1 : 64'sd0;
    wire signed [63:0] relu_acc2 = (acc2 > 0) ? acc2 : 64'sd0;
    wire signed [63:0] relu_acc3 = (acc3 > 0) ? acc3 : 64'sd0;

    wire signed [63:0] pool_candidate0 =
        (relu_acc0 > pool_max0) ? relu_acc0 : pool_max0;
    wire signed [63:0] pool_candidate1 =
        (relu_acc1 > pool_max1) ? relu_acc1 : pool_max1;
    wire signed [63:0] pool_candidate2 =
        (relu_acc2 > pool_max2) ? relu_acc2 : pool_max2;
    wire signed [63:0] pool_candidate3 =
        (relu_acc3 > pool_max3) ? relu_acc3 : pool_max3;

    wire tap_is_last =
        cfg_head(layer) ?
            (ci == (cfg_in_c(layer) - 1)) :
            ((ci == (cfg_in_c(layer) - 1)) &&
             (ky == 2) && (kx == 2));

    wire spatial_is_last =
        (oy == (cfg_out_h(layer) - 1)) &&
        (ox == (cfg_out_w(layer) - 1));

    wire group_is_last =
        ((oc + 4) >= cfg_out_c(layer));

    // ------------------------------------------------------------------------
    // Main FSM.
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

            acc0        <= 64'sd0;
            acc1        <= 64'sd0;
            acc2        <= 64'sd0;
            acc3        <= 64'sd0;

            pool_max0   <= 64'sd0;
            pool_max1   <= 64'sd0;
            pool_max2   <= 64'sd0;
            pool_max3   <= 64'sd0;

            group_phase <= 2'd0;
            write_value <= 8'd0;

            pad_zero_q       <= 1'b0;

            req_signed       <= 1'b0;
            req_negative     <= 1'b0;
            req_count        <= 6'd0;
            req_multiplier   <= 32'd0;
            req_multiplicand <= 96'd0;
            req_product      <= 96'd0;
            req_rounded      <= 96'd0;
        end
        else begin
            case (state)

                S_IDLE: begin
                    if (start) begin
                        layer <= 3'd0;
                        state <= S_LAYER_INIT;
                    end
                end

                S_LAYER_INIT: begin
                    oc <= 5'd0;
                    oy <= 6'd0;
                    ox <= 6'd0;
                    state <= S_OUT_INIT;
                end

                S_OUT_INIT: begin
                    ci         <= 5'd0;
                    ky         <= 2'd0;
                    kx         <= 2'd0;
                    pool_pos   <= 2'd0;
                    group_phase <= 2'd0;

                    pool_max0 <= 64'sd0;
                    pool_max1 <= 64'sd0;
                    pool_max2 <= 64'sd0;
                    pool_max3 <= 64'sd0;

                    acc0 <= bias_s64(layer_bias(layer, oc));

                    if (lane1_valid)
                        acc1 <= bias_s64(layer_bias(layer, oc + 1));
                    else
                        acc1 <= 64'sd0;

                    if (lane2_valid)
                        acc2 <= bias_s64(layer_bias(layer, oc + 2));
                    else
                        acc2 <= 64'sd0;

                    if (lane3_valid)
                        acc3 <= bias_s64(layer_bias(layer, oc + 3));
                    else
                        acc3 <= 64'sd0;

                    state <= S_MAC_ISSUE;
                end

                // C46: issue the synchronous RAM/ROM reads directly from
                // the combinational address of the CURRENT tap.  The data
                // arrives at the next edge, where S_MAC_ACCUM consumes it.
                S_MAC_ISSUE: begin
                    pad_zero_q <= pad_zero_comb;
                    state <= S_MAC_ACCUM;
                end

                S_MAC_ACCUM: begin
                    acc0 <= acc0 + mac_product0;
                    if (lane1_valid) acc1 <= acc1 + mac_product1;
                    if (lane2_valid) acc2 <= acc2 + mac_product2;
                    if (lane3_valid) acc3 <= acc3 + mac_product3;

                    if (tap_is_last) begin
                        state <= S_POS_DONE;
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
                        state <= S_MAC_ISSUE;
                    end
                end

                S_POS_DONE: begin
                    if (cfg_pool(layer)) begin
                        if (pool_pos < 3) begin
                            if (relu_acc0 > pool_max0) pool_max0 <= relu_acc0;
                            if (lane1_valid && (relu_acc1 > pool_max1)) pool_max1 <= relu_acc1;
                            if (lane2_valid && (relu_acc2 > pool_max2)) pool_max2 <= relu_acc2;
                            if (lane3_valid && (relu_acc3 > pool_max3)) pool_max3 <= relu_acc3;

                            pool_pos <= pool_pos + 1'b1;
                            ci <= 5'd0;
                            ky <= 2'd0;
                            kx <= 2'd0;

                            acc0 <= bias_s64(layer_bias(layer, oc));
                            if (lane1_valid) acc1 <= bias_s64(layer_bias(layer, oc + 1));
                            if (lane2_valid) acc2 <= bias_s64(layer_bias(layer, oc + 2));
                            if (lane3_valid) acc3 <= bias_s64(layer_bias(layer, oc + 3));

                            state <= S_MAC_ISSUE;
                        end
                        else begin
                            // Requant/write lane 0 first.
                            group_phase      <= 2'd0;
                            req_signed       <= 1'b0;
                            req_negative     <= 1'b0;
                            req_count        <= 6'd0;
                            req_multiplier   <= layer_mult(layer, oc);
                            req_multiplicand <= {{32{1'b0}}, pool_candidate0};
                            req_product      <= 96'd0;
                            state            <= S_REQ_MUL;
                        end
                    end
                    else if (cfg_head(layer)) begin
                        group_phase      <= 2'd0;
                        req_signed       <= 1'b1;
                        req_negative     <= acc0[63];
                        req_count        <= 6'd0;
                        req_multiplier   <= layer_mult(layer, oc);
                        req_multiplicand <= acc0[63]
                                          ? (96'd0 - {{32{acc0[63]}}, acc0})
                                          : {{32{1'b0}}, acc0};
                        req_product      <= 96'd0;
                        state            <= S_REQ_MUL;
                    end
                    else begin
                        group_phase      <= 2'd0;
                        req_signed       <= 1'b0;
                        req_negative     <= 1'b0;
                        req_count        <= 6'd0;
                        req_multiplier   <= layer_mult(layer, oc);
                        req_multiplicand <= (acc0 <= 0)
                                          ? 96'd0
                                          : {{32{1'b0}}, acc0};
                        req_product      <= 96'd0;
                        state            <= S_REQ_MUL;
                    end
                end

                S_REQ_MUL: begin
                    if (req_multiplier[0])
                        req_product <= req_product + req_multiplicand;

                    req_multiplicand <= req_multiplicand << 1;
                    req_multiplier   <= req_multiplier >> 1;

                    if (req_multiplier <= 32'd1)
                        state <= S_REQ_ROUND;
                    else
                        req_count <= req_count + 1'b1;
                end

                S_REQ_ROUND: begin
                    req_rounded <= req_product + 96'd8388608;
                    state <= S_REQ_FINISH;
                end

                S_REQ_FINISH: begin
                    if (req_signed) begin
                        if (req_qmag > 96'd127)
                            write_value <= req_negative ? 8'h81 : 8'h7F;
                        else if (req_negative)
                            write_value <= (~req_qmag[7:0]) + 1'b1;
                        else
                            write_value <= req_qmag[7:0];
                    end
                    else begin
                        if (req_qmag > 96'd255)
                            write_value <= 8'd255;
                        else
                            write_value <= req_qmag[7:0];
                    end

                    state <= S_WRITE;
                end

                S_WRITE: begin
                    state <= S_ADVANCE;
                end

                S_ADVANCE: begin
                    // Requant the next valid lane of the current group.
                    if ((group_phase == 2'd0) && lane1_valid) begin
                        group_phase <= 2'd1;

                        if (cfg_pool(layer)) begin
                            req_signed       <= 1'b0;
                            req_negative     <= 1'b0;
                            req_count        <= 6'd0;
                            req_multiplier   <= layer_mult(layer, oc + 1);
                            req_multiplicand <= {{32{1'b0}}, pool_candidate1};
                            req_product      <= 96'd0;
                        end
                        else if (cfg_head(layer)) begin
                            req_signed       <= 1'b1;
                            req_negative     <= acc1[63];
                            req_count        <= 6'd0;
                            req_multiplier   <= layer_mult(layer, oc + 1);
                            req_multiplicand <= acc1[63]
                                              ? (96'd0 - {{32{acc1[63]}}, acc1})
                                              : {{32{1'b0}}, acc1};
                            req_product      <= 96'd0;
                        end
                        else begin
                            req_signed       <= 1'b0;
                            req_negative     <= 1'b0;
                            req_count        <= 6'd0;
                            req_multiplier   <= layer_mult(layer, oc + 1);
                            req_multiplicand <= (acc1 <= 0)
                                              ? 96'd0
                                              : {{32{1'b0}}, acc1};
                            req_product      <= 96'd0;
                        end

                        state <= S_REQ_MUL;
                    end
                    else if ((group_phase <= 2'd1) && lane2_valid) begin
                        group_phase <= 2'd2;

                        if (cfg_pool(layer)) begin
                            req_signed       <= 1'b0;
                            req_negative     <= 1'b0;
                            req_count        <= 6'd0;
                            req_multiplier   <= layer_mult(layer, oc + 2);
                            req_multiplicand <= {{32{1'b0}}, pool_candidate2};
                            req_product      <= 96'd0;
                        end
                        else if (cfg_head(layer)) begin
                            req_signed       <= 1'b1;
                            req_negative     <= acc2[63];
                            req_count        <= 6'd0;
                            req_multiplier   <= layer_mult(layer, oc + 2);
                            req_multiplicand <= acc2[63]
                                              ? (96'd0 - {{32{acc2[63]}}, acc2})
                                              : {{32{1'b0}}, acc2};
                            req_product      <= 96'd0;
                        end
                        else begin
                            req_signed       <= 1'b0;
                            req_negative     <= 1'b0;
                            req_count        <= 6'd0;
                            req_multiplier   <= layer_mult(layer, oc + 2);
                            req_multiplicand <= (acc2 <= 0)
                                              ? 96'd0
                                              : {{32{1'b0}}, acc2};
                            req_product      <= 96'd0;
                        end

                        state <= S_REQ_MUL;
                    end
                    else if ((group_phase <= 2'd2) && lane3_valid) begin
                        group_phase <= 2'd3;

                        if (cfg_pool(layer)) begin
                            req_signed       <= 1'b0;
                            req_negative     <= 1'b0;
                            req_count        <= 6'd0;
                            req_multiplier   <= layer_mult(layer, oc + 3);
                            req_multiplicand <= {{32{1'b0}}, pool_candidate3};
                            req_product      <= 96'd0;
                        end
                        else if (cfg_head(layer)) begin
                            req_signed       <= 1'b1;
                            req_negative     <= acc3[63];
                            req_count        <= 6'd0;
                            req_multiplier   <= layer_mult(layer, oc + 3);
                            req_multiplicand <= acc3[63]
                                              ? (96'd0 - {{32{acc3[63]}}, acc3})
                                              : {{32{1'b0}}, acc3};
                            req_product      <= 96'd0;
                        end
                        else begin
                            req_signed       <= 1'b0;
                            req_negative     <= 1'b0;
                            req_count        <= 6'd0;
                            req_multiplier   <= layer_mult(layer, oc + 3);
                            req_multiplicand <= (acc3 <= 0)
                                              ? 96'd0
                                              : {{32{1'b0}}, acc3};
                            req_product      <= 96'd0;
                        end

                        state <= S_REQ_MUL;
                    end
                    else begin
                        group_phase <= 2'd0;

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
                                oc <= oc + 4;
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
                end

                S_DONE: begin
                    if (external_input_we)
                        state <= S_IDLE;
                end

                default: begin
                    state <= S_IDLE;
                end
            endcase
        end
    end

    assign busy = (state != S_IDLE) && (state != S_DONE);
    assign done = (state == S_DONE);

    assign debug_layer = layer;
    assign debug_state = state;

endmodule
