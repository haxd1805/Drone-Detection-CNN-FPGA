`timescale 1ns/1ps
// V5 UART diagnostic: frame-level NMS telemetry; no changes to CNN or NMS.
// Packet: F=hhhh D=d C=c T=t S=hh X1=hh Y1=hh X2=hh Y2=hh E=e L=l\r\n
// Each 'h' is uppercase hexadecimal, not decimal. C=retained NMS boxes, 0..4.
// T,S,BOX report FIRST NMS result (highest-ranked retained box).
// D=0 -> T=F, S=00, all box coords 00. E=core fault, L=UART pending overwrite.
// Only one pending frame buffer; safe when frame period > ASCII packet time.
module uart_cam85_frame_diag_tx_v5 #(
    parameter integer CLK_HZ = 50000000,
    parameter integer BAUD = 115200
)(
    input wire clk,
    input wire rst_n,
    input wire result_valid,
    input wire [1:0] result_tile,
    input wire [7:0] result_score_q8,
    input wire [7:0] result_x1,
    input wire [6:0] result_y1,
    input wire [7:0] result_x2,
    input wire [6:0] result_y2,
    input wire frame_complete,
    input wire fault,
    input wire dbg_cand_valid,
    input wire [1:0] dbg_cand_tile,
    input wire dbg_cand_detected,
    input wire [7:0] dbg_cand_score_q8,
    input wire [7:0] dbg_cand_x1,
    input wire [6:0] dbg_cand_y1,
    input wire [7:0] dbg_cand_x2,
    input wire [6:0] dbg_cand_y2,
    output wire uart_tx,
    output reg packet_done  // STEP61: 1 clk pulse after final Q stop bit
);
    localparam integer TICKS_PER_BIT = (CLK_HZ + BAUD/2) / BAUD;
    localparam integer MSG_LEN = 157;

    reg seen;
    reg [2:0] result_count;
    reg [1:0] first_tile;
    reg [7:0] first_score,first_x1,first_x2;
    reg [6:0] first_y1,first_y2;
    reg [15:0] frame_number;

    // Pending packet: snapshot immediately at frame_complete.
    reg pending;
    reg [15:0] p_frame;
    reg p_detect,p_error,p_loss;
    reg [2:0] p_count;
    reg [3:0] p_tile;
    reg [7:0] p_score,p_x1,p_y1,p_x2,p_y2;

    // Active packet: immutable until every character has been serialized.
    reg sending;
    reg [7:0] char_idx;
    reg [15:0] a_frame;
    reg a_detect,a_error,a_loss;
    reg [2:0] a_count;
    reg [3:0] a_tile;
    reg [7:0] a_score,a_x1,a_y1,a_x2,a_y2;
    reg tx_busy;
    reg [9:0] tx_shift;
    reg [15:0] ticks;
    reg [3:0] bits_left;
    // 11 nibbles per candidate/output; four slots, one debug UART packet.
    // Captured only as passive probes; no backpressure into CNN/decoder/NMS.
    reg [3:0] dbg_mask,dbg_cand_cycles,dbg_result_cycles,dbg_result_edges;
    reg dbg_result_prev;
    reg [43:0] dbg_c0,dbg_c1,dbg_c2,dbg_c3;
    reg [43:0] dbg_r0,dbg_r1,dbg_r2,dbg_r3;
    reg [3:0] p_dm,p_dc,p_dr,p_de,p_dx;
    reg [43:0] p_c0,p_c1,p_c2,p_c3,p_r0,p_r1,p_r2,p_r3;
    reg [3:0] a_dm,a_dc,a_dr,a_de,a_dx;
    reg [43:0] a_c0,a_c1,a_c2,a_c3,a_r0,a_r1,a_r2,a_r3;
    wire [43:0] dbg_cand_word = {3'b000,dbg_cand_detected,dbg_cand_score_q8,
         dbg_cand_x1,{1'b0,dbg_cand_y1},dbg_cand_x2,{1'b0,dbg_cand_y2}};
    wire [43:0] dbg_result_word = {2'b00,result_tile,result_score_q8,
         result_x1,{1'b0,result_y1},result_x2,{1'b0,result_y2}};
    assign uart_tx = tx_busy ? tx_shift[0] : 1'b1;

    function [7:0] hexchar;
        input [3:0] nibble;
        begin hexchar = (nibble < 4'd10) ? (8'h30 + {4'b0000,nibble}) :
                         (8'h41 + {4'b0000,nibble} - 8'd10); end
    endfunction

    // ASCII fixed layout. No div/mod or decimal hardware on the critical path.
    reg [7:0] char_value;
    always @* begin
        case (char_idx)
            7'd0: char_value = 8'h46;
            7'd1: char_value = 8'h3D;
            7'd2: char_value = hexchar(a_frame[15:12]);
            7'd3: char_value = hexchar(a_frame[11:8]);
            7'd4: char_value = hexchar(a_frame[7:4]);
            7'd5: char_value = hexchar(a_frame[3:0]);
            7'd6: char_value = 8'h20;
            7'd7: char_value = 8'h44;
            7'd8: char_value = 8'h3D;
            7'd9: char_value = hexchar({3'b000,a_detect});
            7'd10: char_value = 8'h20;
            7'd11: char_value = 8'h43;
            7'd12: char_value = 8'h3D;
            7'd13: char_value = hexchar({1'b0,a_count});
            7'd14: char_value = 8'h20;
            7'd15: char_value = 8'h54;
            7'd16: char_value = 8'h3D;
            7'd17: char_value = hexchar(a_tile);
            7'd18: char_value = 8'h20;
            7'd19: char_value = 8'h53;
            7'd20: char_value = 8'h3D;
            7'd21: char_value = hexchar(a_score[7:4]);
            7'd22: char_value = hexchar(a_score[3:0]);
            7'd23: char_value = 8'h20;
            7'd24: char_value = 8'h58;
            7'd25: char_value = 8'h31;
            7'd26: char_value = 8'h3D;
            7'd27: char_value = hexchar(a_x1[7:4]);
            7'd28: char_value = hexchar(a_x1[3:0]);
            7'd29: char_value = 8'h20;
            7'd30: char_value = 8'h59;
            7'd31: char_value = 8'h31;
            7'd32: char_value = 8'h3D;
            7'd33: char_value = hexchar(a_y1[7:4]);
            7'd34: char_value = hexchar(a_y1[3:0]);
            7'd35: char_value = 8'h20;
            7'd36: char_value = 8'h58;
            7'd37: char_value = 8'h32;
            7'd38: char_value = 8'h3D;
            7'd39: char_value = hexchar(a_x2[7:4]);
            7'd40: char_value = hexchar(a_x2[3:0]);
            7'd41: char_value = 8'h20;
            7'd42: char_value = 8'h59;
            7'd43: char_value = 8'h32;
            7'd44: char_value = 8'h3D;
            7'd45: char_value = hexchar(a_y2[7:4]);
            7'd46: char_value = hexchar(a_y2[3:0]);
            7'd47: char_value = 8'h20;
            7'd48: char_value = 8'h45;
            7'd49: char_value = 8'h3D;
            7'd50: char_value = hexchar({3'b000,a_error});
            7'd51: char_value = 8'h20;
            7'd52: char_value = 8'h4C;
            7'd53: char_value = 8'h3D;
            7'd54: char_value = hexchar({3'b000,a_loss});
            7'd55: char_value = 8'h0D;
            7'd56: char_value = 8'h0A;
            8'd57: char_value = 8'h51;
            8'd58: char_value = 8'h3D;
            8'd59: char_value = hexchar(a_dm);
            8'd60: char_value = hexchar(a_dc);
            8'd61: char_value = hexchar(a_dr);
            8'd62: char_value = hexchar(a_de);
            8'd63: char_value = hexchar({1'b0,a_count});
            8'd64: char_value = hexchar(a_dx);
            8'd65: char_value = 8'h3A;
            8'd66: char_value = hexchar(a_c0[43:40]);
            8'd67: char_value = hexchar(a_c0[39:36]);
            8'd68: char_value = hexchar(a_c0[35:32]);
            8'd69: char_value = hexchar(a_c0[31:28]);
            8'd70: char_value = hexchar(a_c0[27:24]);
            8'd71: char_value = hexchar(a_c0[23:20]);
            8'd72: char_value = hexchar(a_c0[19:16]);
            8'd73: char_value = hexchar(a_c0[15:12]);
            8'd74: char_value = hexchar(a_c0[11:8]);
            8'd75: char_value = hexchar(a_c0[7:4]);
            8'd76: char_value = hexchar(a_c0[3:0]);
            8'd77: char_value = hexchar(a_c1[43:40]);
            8'd78: char_value = hexchar(a_c1[39:36]);
            8'd79: char_value = hexchar(a_c1[35:32]);
            8'd80: char_value = hexchar(a_c1[31:28]);
            8'd81: char_value = hexchar(a_c1[27:24]);
            8'd82: char_value = hexchar(a_c1[23:20]);
            8'd83: char_value = hexchar(a_c1[19:16]);
            8'd84: char_value = hexchar(a_c1[15:12]);
            8'd85: char_value = hexchar(a_c1[11:8]);
            8'd86: char_value = hexchar(a_c1[7:4]);
            8'd87: char_value = hexchar(a_c1[3:0]);
            8'd88: char_value = hexchar(a_c2[43:40]);
            8'd89: char_value = hexchar(a_c2[39:36]);
            8'd90: char_value = hexchar(a_c2[35:32]);
            8'd91: char_value = hexchar(a_c2[31:28]);
            8'd92: char_value = hexchar(a_c2[27:24]);
            8'd93: char_value = hexchar(a_c2[23:20]);
            8'd94: char_value = hexchar(a_c2[19:16]);
            8'd95: char_value = hexchar(a_c2[15:12]);
            8'd96: char_value = hexchar(a_c2[11:8]);
            8'd97: char_value = hexchar(a_c2[7:4]);
            8'd98: char_value = hexchar(a_c2[3:0]);
            8'd99: char_value = hexchar(a_c3[43:40]);
            8'd100: char_value = hexchar(a_c3[39:36]);
            8'd101: char_value = hexchar(a_c3[35:32]);
            8'd102: char_value = hexchar(a_c3[31:28]);
            8'd103: char_value = hexchar(a_c3[27:24]);
            8'd104: char_value = hexchar(a_c3[23:20]);
            8'd105: char_value = hexchar(a_c3[19:16]);
            8'd106: char_value = hexchar(a_c3[15:12]);
            8'd107: char_value = hexchar(a_c3[11:8]);
            8'd108: char_value = hexchar(a_c3[7:4]);
            8'd109: char_value = hexchar(a_c3[3:0]);
            8'd110: char_value = 8'h3A;
            8'd111: char_value = hexchar(a_r0[43:40]);
            8'd112: char_value = hexchar(a_r0[39:36]);
            8'd113: char_value = hexchar(a_r0[35:32]);
            8'd114: char_value = hexchar(a_r0[31:28]);
            8'd115: char_value = hexchar(a_r0[27:24]);
            8'd116: char_value = hexchar(a_r0[23:20]);
            8'd117: char_value = hexchar(a_r0[19:16]);
            8'd118: char_value = hexchar(a_r0[15:12]);
            8'd119: char_value = hexchar(a_r0[11:8]);
            8'd120: char_value = hexchar(a_r0[7:4]);
            8'd121: char_value = hexchar(a_r0[3:0]);
            8'd122: char_value = hexchar(a_r1[43:40]);
            8'd123: char_value = hexchar(a_r1[39:36]);
            8'd124: char_value = hexchar(a_r1[35:32]);
            8'd125: char_value = hexchar(a_r1[31:28]);
            8'd126: char_value = hexchar(a_r1[27:24]);
            8'd127: char_value = hexchar(a_r1[23:20]);
            8'd128: char_value = hexchar(a_r1[19:16]);
            8'd129: char_value = hexchar(a_r1[15:12]);
            8'd130: char_value = hexchar(a_r1[11:8]);
            8'd131: char_value = hexchar(a_r1[7:4]);
            8'd132: char_value = hexchar(a_r1[3:0]);
            8'd133: char_value = hexchar(a_r2[43:40]);
            8'd134: char_value = hexchar(a_r2[39:36]);
            8'd135: char_value = hexchar(a_r2[35:32]);
            8'd136: char_value = hexchar(a_r2[31:28]);
            8'd137: char_value = hexchar(a_r2[27:24]);
            8'd138: char_value = hexchar(a_r2[23:20]);
            8'd139: char_value = hexchar(a_r2[19:16]);
            8'd140: char_value = hexchar(a_r2[15:12]);
            8'd141: char_value = hexchar(a_r2[11:8]);
            8'd142: char_value = hexchar(a_r2[7:4]);
            8'd143: char_value = hexchar(a_r2[3:0]);
            8'd144: char_value = hexchar(a_r3[43:40]);
            8'd145: char_value = hexchar(a_r3[39:36]);
            8'd146: char_value = hexchar(a_r3[35:32]);
            8'd147: char_value = hexchar(a_r3[31:28]);
            8'd148: char_value = hexchar(a_r3[27:24]);
            8'd149: char_value = hexchar(a_r3[23:20]);
            8'd150: char_value = hexchar(a_r3[19:16]);
            8'd151: char_value = hexchar(a_r3[15:12]);
            8'd152: char_value = hexchar(a_r3[11:8]);
            8'd153: char_value = hexchar(a_r3[7:4]);
            8'd154: char_value = hexchar(a_r3[3:0]);
            8'd155: char_value = 8'h0D;
            8'd156: char_value = 8'h0A;
            default: char_value = 8'h3F;
        endcase
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            packet_done <= 1'b0;
            seen <= 1'b0;
            result_count <= 3'd0;
            first_tile <= 2'd0;
            first_score <= 8'd0;
            first_x1 <= 8'd0; first_y1 <= 7'd0;
            first_x2 <= 8'd0; first_y2 <= 7'd0;
            frame_number <= 16'd0;
            pending <= 1'b0;
            p_frame <= 16'd0; p_detect <= 0; p_error <= 0; p_loss <= 0;
            p_count <= 0; p_tile <= 4'hF; p_score <= 0;
            p_x1 <= 0; p_y1 <= 0; p_x2 <= 0; p_y2 <= 0;
            sending <= 1'b0; char_idx <= 0;
            a_frame <= 0; a_detect <= 0; a_error <= 0; a_loss <= 0;
            a_count <= 0; a_tile <= 4'hF; a_score <= 0;
            a_x1 <= 0; a_y1 <= 0; a_x2 <= 0; a_y2 <= 0;
            tx_busy <= 1'b0; tx_shift <= 10'h3FF;
            ticks <= 0; bits_left <= 0;
            dbg_mask<=0; dbg_cand_cycles<=0; dbg_result_cycles<=0;
            dbg_result_edges<=0; dbg_result_prev<=0;
            dbg_c0<=0; dbg_c1<=0; dbg_c2<=0; dbg_c3<=0;
            dbg_r0<=0; dbg_r1<=0; dbg_r2<=0; dbg_r3<=0;
            p_dm<=0;p_dc<=0;p_dr<=0;p_de<=0;p_dx<=0;
            a_dm<=0;a_dc<=0;a_dr<=0;a_de<=0;a_dx<=0;
            p_c0<=0;p_c1<=0;p_c2<=0;p_c3<=0;
            p_r0<=0;p_r1<=0;p_r2<=0;p_r3<=0;
            a_c0<=0;a_c1<=0;a_c2<=0;a_c3<=0;
            a_r0<=0;a_r1<=0;a_r2<=0;a_r3<=0;
        end else begin
            packet_done <= 1'b0;
            // STEP57 track pulses and payloads before legacy UART latch.
            dbg_result_prev <= result_valid;
            if(dbg_cand_valid) begin
                dbg_mask[dbg_cand_tile] <= 1'b1;
                if (dbg_cand_cycles != 4'hF) dbg_cand_cycles <= dbg_cand_cycles + 4'd1;
                case(dbg_cand_tile)
                  2'd0: dbg_c0<=dbg_cand_word;
                  2'd1: dbg_c1<=dbg_cand_word;
                  2'd2: dbg_c2<=dbg_cand_word;
                  2'd3: dbg_c3<=dbg_cand_word;
                endcase
            end
            if(result_valid) begin
                if(dbg_result_cycles != 4'hF) dbg_result_cycles <= dbg_result_cycles+4'd1;
                if(!dbg_result_prev && dbg_result_edges != 4'hF)
                    dbg_result_edges <= dbg_result_edges+4'd1;
                case(dbg_result_cycles)
                  4'd0: dbg_r0<=dbg_result_word;
                  4'd1: dbg_r1<=dbg_result_word;
                  4'd2: dbg_r2<=dbg_result_word;
                  4'd3: dbg_r3<=dbg_result_word;
                endcase
            end
            // Collect all retained NMS outputs; FIRST one is highest-ranked.
            if (result_valid) begin
                if (!seen) begin
                    first_tile <= result_tile;
                    first_score <= result_score_q8;
                    first_x1 <= result_x1; first_y1 <= result_y1;
                    first_x2 <= result_x2; first_y2 <= result_y2;
                end
                seen <= 1'b1;
                if (result_count < 3'd4)
                    result_count <= result_count + 3'd1;
            end

            // Move pending packet into active packet only when TX is idle.
            if (!sending && !tx_busy && pending) begin
                a_frame <= p_frame;
                a_detect <= p_detect;
                a_error <= p_error;
                a_loss <= p_loss;
                a_count <= p_count;
                a_dm<=p_dm; a_dc<=p_dc; a_dr<=p_dr;
                a_de<=p_de; a_dx<=p_dx;
                a_c0<=p_c0; a_c1<=p_c1; a_c2<=p_c2; a_c3<=p_c3;
                a_r0<=p_r0; a_r1<=p_r1; a_r2<=p_r2; a_r3<=p_r3;
                a_tile <= p_tile;
                a_score <= p_score;
                a_x1 <= p_x1; a_y1 <= p_y1;
                a_x2 <= p_x2; a_y2 <= p_y2;
                sending <= 1'b1;
                char_idx <= 7'd0;
                pending <= 1'b0;
            end

            if (tx_busy) begin
                if (ticks == 16'd0) begin
                    tx_shift <= {1'b1,tx_shift[9:1]};
                    ticks <= TICKS_PER_BIT - 1;
                    if (bits_left == 4'd1) begin
                        tx_busy <= 1'b0;
                        bits_left <= 4'd0;
                        if (char_idx == MSG_LEN-1) begin
                            sending <= 1'b0;
                            packet_done <= 1'b1;
                        end else
                            char_idx <= char_idx + 7'd1;
                    end else begin
                        bits_left <= bits_left - 4'd1;
                    end
                end else ticks <= ticks - 16'd1;
            end else if (sending) begin
                tx_shift <= {1'b1,char_value,1'b0};
                ticks <= TICKS_PER_BIT - 1;
                bits_left <= 4'd10;
                tx_busy <= 1'b1;
            end

            // Highest priority: frame_complete writes one pending snapshot.
            // If preceding pending packet was unconsumed, flag data loss.
            if (frame_complete) begin
                p_frame <= frame_number;
                frame_number <= frame_number + 16'd1;
                p_detect <= seen || result_valid;
                p_error <= fault;
                p_loss <= pending && (sending || tx_busy);
                p_count <= result_count + ((result_valid && result_count < 3'd4) ? 3'd1 : 3'd0);
                p_dm<=dbg_mask | (dbg_cand_valid ? (4'b0001<<dbg_cand_tile) : 4'b0000);
                p_dc<=dbg_cand_cycles + ((dbg_cand_valid && dbg_cand_cycles<4'hF) ? 4'd1:4'd0);
                p_dr<=dbg_result_cycles + ((result_valid && dbg_result_cycles<4'hF)?4'd1:4'd0);
                p_de<=dbg_result_edges + ((result_valid && !dbg_result_prev && dbg_result_edges<4'hF)?4'd1:4'd0);
                // X=1: snapshot shares a cycle with a probe event; inspect rather than trust slots.
                p_dx<= (dbg_cand_valid || result_valid) ? 4'h1 : 4'h0;
                p_c0<=dbg_c0;p_c1<=dbg_c1;p_c2<=dbg_c2;p_c3<=dbg_c3;
                p_r0<=dbg_r0;p_r1<=dbg_r1;p_r2<=dbg_r2;p_r3<=dbg_r3;
                p_tile <= seen ? {2'b00,first_tile} :
                          (result_valid ? {2'b00,result_tile} : 4'hF);
                p_score <= seen ? first_score : (result_valid ? result_score_q8 : 8'd0);
                p_x1 <= seen ? first_x1 : (result_valid ? result_x1 : 8'd0);
                p_y1 <= seen ? {1'b0,first_y1} : (result_valid ? {1'b0,result_y1} : 8'd0);
                p_x2 <= seen ? first_x2 : (result_valid ? result_x2 : 8'd0);
                p_y2 <= seen ? {1'b0,first_y2} : (result_valid ? {1'b0,result_y2} : 8'd0);
                pending <= 1'b1;
                seen <= 1'b0;
                result_count <= 3'd0;
                dbg_mask<=0; dbg_cand_cycles<=0; dbg_result_cycles<=0;
                dbg_result_edges<=0;dbg_result_prev<=0;
                dbg_c0<=0;dbg_c1<=0;dbg_c2<=0;dbg_c3<=0;
                dbg_r0<=0;dbg_r1<=0;dbg_r2<=0;dbg_r3<=0;
            end
        end
    end
endmodule
