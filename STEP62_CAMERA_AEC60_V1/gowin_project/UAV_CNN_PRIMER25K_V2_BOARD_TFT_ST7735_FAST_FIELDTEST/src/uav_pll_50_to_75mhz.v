`timescale 1ns/1ps
// ============================================================================
// Gowin GW5A-25 PLLA: 50.0 MHz input -> 65.0 MHz core_clk output
//   FCLKIN = 50.0 MHz, IDIV = 1 -> F_PFD = 50.0 MHz
//   MDIV = 26, FBDIV = 1        -> F_VCO = 1300.0 MHz (range 700..1400 MHz)
//   ODIV0 = 20                  -> CLKOUT0 = 65.0 MHz (15.385 ns period)
// ============================================================================
module uav_pll_50_to_75mhz (
    input  wire clkin,
    input  wire reset,
    output wire clkout0,
    output wire lock
);
    wire clkout1_unused, clkout2_unused, clkout3_unused;
    wire clkout4_unused, clkout5_unused, clkout6_unused;
    wire clkfbout_unused;
    wire [7:0] mdrdo_unused;

    PLLA #(
        .FCLKIN("50.0"),
        .IDIV_SEL(1),
        .FBDIV_SEL(1),
        .MDIV_SEL(26),
        .MDIV_FRAC_SEL(0),
        .ODIV0_SEL(20),
        .ODIV0_FRAC_SEL(0),
        .ODIV1_SEL(8),
        .ODIV2_SEL(8),
        .ODIV3_SEL(8),
        .ODIV4_SEL(8),
        .ODIV5_SEL(8),
        .ODIV6_SEL(8),
        .CLKOUT0_EN("TRUE"),
        .CLKOUT1_EN("FALSE"),
        .CLKOUT2_EN("FALSE"),
        .CLKOUT3_EN("FALSE"),
        .CLKOUT4_EN("FALSE"),
        .CLKOUT5_EN("FALSE"),
        .CLKOUT6_EN("FALSE"),
        .CLKFB_SEL("INTERNAL"),
        .CLK0_IN_SEL(1'b0),
        .CLK0_OUT_SEL(1'b0),
        .DYN_DPA_EN("FALSE"),
        .DYN_PE0_SEL("FALSE"),
        .DE0_EN("FALSE"),
        .RESET_I_EN("FALSE"),
        .RESET_O_EN("FALSE"),
        .ICP_SEL(6'bXXXXXX),
        .LPF_RES(3'bXXX),
        .LPF_CAP(2'b00),
        .SSC_EN("FALSE")
    ) u_plla (
        .CLKOUT0(clkout0),
        .CLKOUT1(clkout1_unused),
        .CLKOUT2(clkout2_unused),
        .CLKOUT3(clkout3_unused),
        .CLKOUT4(clkout4_unused),
        .CLKOUT5(clkout5_unused),
        .CLKOUT6(clkout6_unused),
        .CLKFBOUT(clkfbout_unused),
        .MDRDO(mdrdo_unused),
        .LOCK(lock),
        .CLKIN(clkin),
        .CLKFB(1'b0),
        .PSSEL(3'b000),
        .PSDIR(1'b0),
        .PSPULSE(1'b0),
        .SSCPOL(1'b0),
        .SSCON(1'b0),
        .SSCMDSEL(7'b0000000),
        .SSCMDSEL_FRAC(3'b000),
        .MDCLK(1'b0),
        .MDOPC(2'b00),
        .MDAINC(1'b0),
        .MDWDI(8'b00000000),
        .RESET(reset),
        .PLLPWD(1'b0),
        .RESET_I(1'b0),
        .RESET_O(1'b0)
    );
endmodule
