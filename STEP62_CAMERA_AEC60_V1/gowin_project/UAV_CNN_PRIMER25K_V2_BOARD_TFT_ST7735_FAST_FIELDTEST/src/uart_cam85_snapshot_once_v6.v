`timescale 1ns/1ps
// Experimental V6 one-shot, full-frame grayscale snapshot from the SAME frozen
// camera BRAM which the C47 CNN consumes afterward.  Snapshot is sent FIRST;
// core arbiter stays gated until a full, checked packet is serialized.
//
// 8-byte MAGIC "OV6SNAP!", width LE16, height LE16, byte count LE32,
// followed by WIDTH*HEIGHT grayscale bytes (row-major), then SUM32 LE.
// Only ONE snapshot per reset; no UART RX or extra I/O pins required.
// Do not share UART line with V5 status transmitter until snap_done is true.
module uart_cam85_snapshot_once_v6 #(
    parameter integer CLK_HZ = 50000000,
    parameter integer BAUD = 115200,
    parameter integer WIDTH = 160,
    parameter integer HEIGHT = 120,
    parameter integer START_DELAY_CYCLES = 600000000  // 12 s to open receiver
)(
    input  wire clk,
    input  wire rst_n,
    input  wire frame_ready,
    input  wire rearm,  // STEP61 pulse, only after F+Q complete and frame released
    output reg  [14:0] read_addr,
    input  wire [7:0] read_data,
    output wire snap_hold,
    output reg  snap_done,
    output wire uart_tx
);
    localparam integer PIXELS = WIDTH * HEIGHT;
    localparam integer BIT_TICKS = (CLK_HZ + BAUD/2) / BAUD;
    // Critical invariants: image size cannot exceed 15-bit Camera read port,
    // frame packet uses 32-bit length; UART ticks must be >=4 for simulation.
    localparam [3:0] S_WAIT_FRAME=0, S_PREWAIT=1, S_HEADER=2,
                     S_ADDR=3, S_RD1=4, S_RD2=5, S_PIXEL=6,
                     S_FOOT=7, S_LAUNCH=8, S_WAIT_BUSY=9,
                     S_WAIT_DONE=10, S_COMPLETE=11;
    localparam [1:0] PH_HEADER=0, PH_PIXEL=1, PH_FOOT=2;

    reg [3:0] state;
    reg [1:0] phase;
    reg [29:0] delay_counter;
    reg first_snapshot;  // preserve the original first-frame 12-second delay
    reg [4:0] hdr_idx;
    reg [14:0] pix_idx;
    reg [2:0] foot_idx;
    reg [31:0] sum32;
    reg [7:0] launch_byte;
    reg tx_start;
    wire tx_busy;
    assign snap_hold = !snap_done;

    reg [7:0] header_byte;
    always @* begin
        case (hdr_idx)
            0:header_byte = 8'h4F;  1:header_byte = 8'h56;
            2:header_byte = 8'h36;  3:header_byte = 8'h53;
            4:header_byte = 8'h4E;  5:header_byte = 8'h41;
            6:header_byte = 8'h50;  7:header_byte = 8'h21;
            8:header_byte = WIDTH[7:0]; 9:header_byte = (WIDTH >> 8);
            10:header_byte = HEIGHT[7:0]; 11:header_byte = (HEIGHT >> 8);
            12:header_byte = PIXELS[7:0]; 13:header_byte = (PIXELS >> 8);
            14:header_byte = (PIXELS >> 16); 15:header_byte = (PIXELS >> 24);
            default:header_byte = 8'h3F;
        endcase
    end

    reg [7:0] foot_byte;
    always @* begin
        case (foot_idx)
            0:foot_byte = sum32[7:0];
            1:foot_byte = sum32[15:8];
            2:foot_byte = sum32[23:16];
            default:foot_byte = sum32[31:24];
        endcase
    end

    uart_cam85_snapshot_byte_tx_v6 #(.CLK_HZ(CLK_HZ),.BAUD(BAUD)) tx (
        .clk(clk),.rst_n(rst_n),.send(tx_start),.data(launch_byte),
        .busy(tx_busy),.uart_tx(uart_tx)
    );
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_WAIT_FRAME;
            phase <= PH_HEADER;
            delay_counter <= 30'd0;
            first_snapshot <= 1'b1;
            hdr_idx <= 0;
            pix_idx <= 0;
            foot_idx <= 0;
            read_addr <= 15'd0;
            sum32 <= 32'd0;
            launch_byte <= 0;
            tx_start <= 0;
            snap_done <= 0;
        end else begin
            tx_start <= 0;
            case (state)
                S_WAIT_FRAME: if (frame_ready) begin
                    delay_counter <= 30'd0;
                    state <= S_PREWAIT;
                end
                S_PREWAIT: begin
                    // Camera remains in C_HOLD; no other reader is active.
                    if (!first_snapshot || START_DELAY_CYCLES == 0 ||
                        delay_counter >= START_DELAY_CYCLES-1) begin
                        hdr_idx <= 0;
                        phase <= PH_HEADER;
                        state <= S_HEADER;
                    end else delay_counter <= delay_counter + 30'd1;
                end
                S_HEADER: begin
                    launch_byte <= header_byte;
                    phase <= PH_HEADER;
                    state <= S_LAUNCH;
                end
                S_ADDR: begin
                    read_addr <= pix_idx;
                    state <= S_RD1;
                end
                S_RD1: state <= S_RD2;
                S_RD2: begin
                    // read_data is synchronous to sys_clk: wait for registered
                    // BRAM read after address changes, then capture pixel.
                    launch_byte <= read_data;
                    sum32 <= sum32 + {24'd0,read_data};
                    phase <= PH_PIXEL;
                    state <= S_LAUNCH;
                end
                S_FOOT: begin
                    launch_byte <= foot_byte;
                    phase <= PH_FOOT;
                    state <= S_LAUNCH;
                end
                S_LAUNCH: if (!tx_busy) begin
                    tx_start <= 1'b1;
                    state <= S_WAIT_BUSY;
                end
                S_WAIT_BUSY: if (tx_busy) state <= S_WAIT_DONE;
                S_WAIT_DONE: if (!tx_busy) begin
                    case(phase)
                        PH_HEADER: if (hdr_idx == 15) begin
                            pix_idx <= 0;
                            read_addr <= 0;
                            sum32 <= 0;
                            state <= S_ADDR;
                        end else begin
                            hdr_idx <= hdr_idx + 1'b1;
                            state <= S_HEADER;
                        end
                        PH_PIXEL: if (pix_idx == PIXELS-1) begin
                            foot_idx <= 0;
                            state <= S_FOOT;
                        end else begin
                            pix_idx <= pix_idx + 1'b1;
                            state <= S_ADDR;
                        end
                        PH_FOOT: if (foot_idx == 3) begin
                            state <= S_COMPLETE;
                        end else begin
                            foot_idx <= foot_idx + 1'b1;
                            state <= S_FOOT;
                        end
                        default: state <= S_COMPLETE;
                    endcase
                end
                S_COMPLETE: begin
                    snap_done <= 1'b1;
                    // Do not rearm while camera still owns a previous frozen frame.
                    // STEP61 guard waits for F/Q packet completion and frame_ready low.
                    if (rearm && !frame_ready) begin
                        snap_done <= 1'b0;
                        first_snapshot <= 1'b0;
                        delay_counter <= 30'd0;
                        hdr_idx <= 0;
                        pix_idx <= 0;
                        foot_idx <= 0;
                        sum32 <= 32'd0;
                        read_addr <= 15'd0;
                        state <= S_WAIT_FRAME;
                    end
                end
                default: state <= S_WAIT_FRAME;
            endcase
        end
    end
endmodule

// Minimal 8N1 byte serializer; sends a complete character per send pulse.
module uart_cam85_snapshot_byte_tx_v6 #(
    parameter integer CLK_HZ=50000000,
    parameter integer BAUD=115200
)(
    input wire clk,
    input wire rst_n,
    input wire send,
    input wire [7:0] data,
    output reg busy,
    output wire uart_tx
);
    localparam integer TICKS = (CLK_HZ + BAUD/2) / BAUD;
    reg [9:0] shift;
    reg [15:0] tick;
    reg [3:0] left;
    assign uart_tx = busy ? shift[0] : 1'b1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 0; shift <= 10'h3FF; tick <= 0; left <= 0;
        end else if (!busy) begin
            if (send) begin
                shift <= {1'b1,data,1'b0};
                tick <= TICKS-1;
                left <= 4'd10;
                busy <= 1'b1;
            end
        end else if (tick == 0) begin
            tick <= TICKS-1;
            shift <= {1'b1,shift[9:1]};
            if (left == 1) begin
                busy <= 0;
                left <= 0;
            end else left <= left - 1'b1;
        end else tick <= tick - 1'b1;
    end
endmodule
