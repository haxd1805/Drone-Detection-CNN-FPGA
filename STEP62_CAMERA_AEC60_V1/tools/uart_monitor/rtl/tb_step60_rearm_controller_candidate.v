`timescale 1ns/1ps
module tb_step60_rearm_controller_candidate;
    reg clk=0; always #5 clk=~clk;
    reg rst_n=0,run_en=0,capture_done=0,inference_done=0,uart_packet_done=0;
    wire capture_start,inference_start,uart_packet_start,busy;
    wire [31:0] frame_seq;
    step60_rearm_controller_candidate dut (
        .clk(clk),.rst_n(rst_n),.run_en(run_en),
        .capture_done(capture_done),.inference_done(inference_done),
        .uart_packet_done(uart_packet_done),.capture_start(capture_start),
        .inference_start(inference_start),.uart_packet_start(uart_packet_start),
        .busy(busy),.frame_seq(frame_seq)
    );
    task pulse_capture_done;
        begin @(negedge clk);capture_done=1;@(negedge clk);capture_done=0;end
    endtask
    task pulse_inference_done;
        begin @(negedge clk);inference_done=1;@(negedge clk);inference_done=0;end
    endtask
    task pulse_uart_done;
        begin @(negedge clk);uart_packet_done=1;@(negedge clk);uart_packet_done=0;end
    endtask
    initial begin
        repeat(3) @(negedge clk);rst_n=1;run_en=1;
        @(negedge clk);if(!capture_start) $fatal(1,"Missing capture start");
        pulse_capture_done();if(!inference_start) $fatal(1,"Missing inference start");
        pulse_inference_done();if(!uart_packet_start) $fatal(1,"Missing packet start");
        // UART packet not done yet: no new capture
        repeat(8) begin @(negedge clk);if(capture_start) $fatal(1,"Premature capture");end
        pulse_uart_done();if(frame_seq!==1 || !capture_start) $fatal(1,"Missing next capture after last UART byte");
        run_en=0;
        pulse_capture_done();pulse_inference_done();pulse_uart_done();
        repeat(2) @(negedge clk);
        if(frame_seq!==2 || busy) $fatal(1,"Did not stop after completed frame");
        $display("[STEP60_CONTROLLER_SIM_PASS] cycles=2 no premature rearm");
        $finish;
    end
    initial begin #100000; $fatal(1,"timeout");end
endmodule
