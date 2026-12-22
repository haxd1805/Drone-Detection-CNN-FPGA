`timescale 1ns/1ps
// OV5640 V8.3 EXPERIMENT: Lower AEC target, preserve the proven V8.2 baseline.
//
// Entries 0..88: EXACT V8.2 89-entry sequence (88 SCCB writes + 10 ms delay).
// Entries 89..95: Seven additional writes for automatic exposure target.
// Total: 96 entries; 95 SCCB writes, UART expected W=5F.
//
// AEC target ~48, inspired by ov5640_set_ae_target in Linux camera drivers:
//   HIGH=48*27/25=51 (0x33), LOW=48*23/25=44 (0x2C),
//   FAST_HIGH=2*51=102 (0x66), FAST_LOW=44/2=22 (0x16).
// 0x3503=0x00 keeps AEC+AGC automatic per OV5640 datasheet.
//
// This is a TEST configuration; exposure quality is not hardware-verified.
// KEEP the original ov5640_init_table_v1.v safe and separate.
// Use only ONE Verilog file that defines module ov5640_init_table_v1
module ov5640_init_table_v1 (
    input  wire [7:0]  index,
    output reg         valid,
    output reg         is_delay,
    output reg         last,
    output reg [15:0]  reg_addr,
    output reg [7:0]   reg_data,
    output reg [15:0]  delay_ms
);
    always @* begin
        valid    = 1'b1;
        is_delay = 1'b0;
        last     = 1'b0;
        reg_addr = 16'h0000;
        reg_data = 8'h00;
        delay_ms = 16'd0;
        case (index)
            // --- Reset and system clock ---
            8'd0: begin reg_addr = 16'h3103; reg_data = 8'h11; end
            8'd1: begin reg_addr = 16'h3008; reg_data = 8'h82; end
            8'd2: begin is_delay = 1'b1; delay_ms = 16'd10; end
            8'd3: begin reg_addr = 16'h3008; reg_data = 8'h42; end
            8'd4: begin reg_addr = 16'h3103; reg_data = 8'h03; end
            // --- DVP pad and parallel interface ---
            8'd5: begin reg_addr = 16'h3017; reg_data = 8'hFF; end
            8'd6: begin reg_addr = 16'h3018; reg_data = 8'hFF; end
            8'd7: begin reg_addr = 16'h302C; reg_data = 8'hC2; end
            8'd8: begin reg_addr = 16'h300E; reg_data = 8'h18; end
            // --- PLL and clocks ---
            8'd9: begin reg_addr = 16'h3034; reg_data = 8'h1A; end
            8'd10: begin reg_addr = 16'h3035; reg_data = 8'h21; end
            8'd11: begin reg_addr = 16'h3036; reg_data = 8'h46; end
            8'd12: begin reg_addr = 16'h3037; reg_data = 8'h13; end
            8'd13: begin reg_addr = 16'h3108; reg_data = 8'h01; end
            8'd14: begin reg_addr = 16'h3824; reg_data = 8'h02; end
            8'd15: begin reg_addr = 16'h460C; reg_data = 8'h22; end
            8'd16: begin reg_addr = 16'h4837; reg_data = 8'h22; end
            // --- System clocks and resets ---
            8'd17: begin reg_addr = 16'h3000; reg_data = 8'h00; end
            8'd18: begin reg_addr = 16'h3001; reg_data = 8'h00; end
            8'd19: begin reg_addr = 16'h3002; reg_data = 8'h00; end
            8'd20: begin reg_addr = 16'h3003; reg_data = 8'h00; end
            8'd21: begin reg_addr = 16'h3004; reg_data = 8'hFF; end
            8'd22: begin reg_addr = 16'h3005; reg_data = 8'hFF; end
            8'd23: begin reg_addr = 16'h3006; reg_data = 8'hFF; end
            8'd24: begin reg_addr = 16'h3007; reg_data = 8'hFF; end
            // --- Sensor line readout and analog core ---
            8'd25: begin reg_addr = 16'h3618; reg_data = 8'h00; end
            8'd26: begin reg_addr = 16'h3612; reg_data = 8'h29; end
            8'd27: begin reg_addr = 16'h3708; reg_data = 8'h64; end
            8'd28: begin reg_addr = 16'h3709; reg_data = 8'h52; end
            8'd29: begin reg_addr = 16'h370C; reg_data = 8'h03; end
            8'd30: begin reg_addr = 16'h3630; reg_data = 8'h36; end
            8'd31: begin reg_addr = 16'h3632; reg_data = 8'hE2; end
            8'd32: begin reg_addr = 16'h3633; reg_data = 8'h23; end
            8'd33: begin reg_addr = 16'h3621; reg_data = 8'hE0; end
            8'd34: begin reg_addr = 16'h3704; reg_data = 8'hA0; end
            8'd35: begin reg_addr = 16'h3703; reg_data = 8'h5A; end
            8'd36: begin reg_addr = 16'h3715; reg_data = 8'h78; end
            8'd37: begin reg_addr = 16'h3717; reg_data = 8'h01; end
            8'd38: begin reg_addr = 16'h370B; reg_data = 8'h60; end
            8'd39: begin reg_addr = 16'h3705; reg_data = 8'h1A; end
            8'd40: begin reg_addr = 16'h3905; reg_data = 8'h02; end
            8'd41: begin reg_addr = 16'h3906; reg_data = 8'h10; end
            8'd42: begin reg_addr = 16'h3901; reg_data = 8'h0A; end
            8'd43: begin reg_addr = 16'h3731; reg_data = 8'h12; end
            8'd44: begin reg_addr = 16'h3600; reg_data = 8'h08; end
            8'd45: begin reg_addr = 16'h3601; reg_data = 8'h33; end
            8'd46: begin reg_addr = 16'h302D; reg_data = 8'h60; end
            8'd47: begin reg_addr = 16'h3620; reg_data = 8'h52; end
            8'd48: begin reg_addr = 16'h371B; reg_data = 8'h20; end
            8'd49: begin reg_addr = 16'h471C; reg_data = 8'h50; end
            // --- VGA sensor window ---
            8'd50: begin reg_addr = 16'h3800; reg_data = 8'h00; end
            8'd51: begin reg_addr = 16'h3801; reg_data = 8'h00; end
            8'd52: begin reg_addr = 16'h3802; reg_data = 8'h00; end
            8'd53: begin reg_addr = 16'h3803; reg_data = 8'h04; end
            8'd54: begin reg_addr = 16'h3804; reg_data = 8'h0A; end
            8'd55: begin reg_addr = 16'h3805; reg_data = 8'h3F; end
            8'd56: begin reg_addr = 16'h3806; reg_data = 8'h07; end
            8'd57: begin reg_addr = 16'h3807; reg_data = 8'h9B; end
            8'd58: begin reg_addr = 16'h3808; reg_data = 8'h02; end
            8'd59: begin reg_addr = 16'h3809; reg_data = 8'h80; end
            8'd60: begin reg_addr = 16'h380A; reg_data = 8'h01; end
            8'd61: begin reg_addr = 16'h380B; reg_data = 8'hE0; end
            8'd62: begin reg_addr = 16'h380C; reg_data = 8'h07; end
            8'd63: begin reg_addr = 16'h380D; reg_data = 8'h68; end
            8'd64: begin reg_addr = 16'h380E; reg_data = 8'h03; end
            8'd65: begin reg_addr = 16'h380F; reg_data = 8'hD8; end
            8'd66: begin reg_addr = 16'h3810; reg_data = 8'h00; end
            8'd67: begin reg_addr = 16'h3811; reg_data = 8'h10; end
            8'd68: begin reg_addr = 16'h3812; reg_data = 8'h00; end
            8'd69: begin reg_addr = 16'h3813; reg_data = 8'h06; end
            8'd70: begin reg_addr = 16'h3814; reg_data = 8'h31; end
            8'd71: begin reg_addr = 16'h3815; reg_data = 8'h31; end
            8'd72: begin reg_addr = 16'h3820; reg_data = 8'h47; end
            8'd73: begin reg_addr = 16'h3821; reg_data = 8'h01; end
            // --- ISP, DVP, streaming and VSYNC ---
            8'd74: begin reg_addr = 16'h5000; reg_data = 8'hA7; end
            8'd75: begin reg_addr = 16'h5001; reg_data = 8'hA3; end
            8'd76: begin reg_addr = 16'h5002; reg_data = 8'h40; end
            8'd77: begin reg_addr = 16'h5003; reg_data = 8'h08; end
            8'd78: begin reg_addr = 16'h501F; reg_data = 8'h00; end // YUV422: preserve V8.2
            8'd79: begin reg_addr = 16'h4300; reg_data = 8'h30; end // YUV byte order: preserve V8.2
            8'd80: begin reg_addr = 16'h4713; reg_data = 8'h03; end
            8'd81: begin reg_addr = 16'h4740; reg_data = 8'h20; end
            8'd82: begin reg_addr = 16'h4001; reg_data = 8'h02; end
            8'd83: begin reg_addr = 16'h4004; reg_data = 8'h02; end
            8'd84: begin reg_addr = 16'h4202; reg_data = 8'h00; end
            8'd85: begin reg_addr = 16'h3008; reg_data = 8'h02; end
            8'd86: begin reg_addr = 16'h471D; reg_data = 8'h00; end
            8'd87: begin reg_addr = 16'h301D; reg_data = 8'h00; end
            8'd88: begin reg_addr = 16'h471D; reg_data = 8'h00; end // V8.2 formerly last; now continue
            // --- V8.3 experiment: lower auto-exposure target only ---
            8'd89: begin reg_addr = 16'h3A0F; reg_data = 8'h56; end
            8'd90: begin reg_addr = 16'h3A10; reg_data = 8'h49; end
            8'd91: begin reg_addr = 16'h3A1B; reg_data = 8'h56; end
            8'd92: begin reg_addr = 16'h3A1E; reg_data = 8'h49; end
            8'd93: begin reg_addr = 16'h3A11; reg_data = 8'hAC; end
            8'd94: begin reg_addr = 16'h3A1F; reg_data = 8'h24; end
            8'd95: begin reg_addr = 16'h3503; reg_data = 8'h00; last = 1'b1; end // AEC + AGC automatic; last table entry
            default: begin
                valid = 1'b0;
                last  = 1'b1;
            end
        endcase
    end
endmodule
