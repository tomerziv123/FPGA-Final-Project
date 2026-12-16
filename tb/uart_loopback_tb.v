// -----------------------------------------------------------------------------
// uart_loopback_tb.v
// Project 3783 - Ultrasonic sensor RADAR stimulus hardware emulator
// Ver   : 0.1   Date: 16.12.2026
//
// UART1 loopback test (Yigal's idea). emulator_top runs with DEBUG_UART = 1:
//   SW[7:0] + flip SW[8] -> uart_test_tx -> UART2 TX -> UART1 RX
//   status_tx -> UART1 TX -> UART2 RX
// Both ends work with whole bytes, the serial lines stay inside the FPGA.
//
// The received bytes are read inside emulator_top (hierarchical names),
// because no block uses them yet (ctrl_regs is still empty):
//   direction 1 (PC -> FPGA): dut.uart1_app_rx_valid / dut.uart1_app_rx_data
//   direction 2 (FPGA -> PC): dut.uart2_app_rx_valid / dut.uart2_app_rx_data
// Every received byte is compared with a queue of expected bytes.
//
// The PC pin iRx_serial is held LOW (line "broken") for the whole test.
// If UART1 RX were still connected to the pin, it would receive 0x00 bytes
// and the test would fail with "unexpected byte".
//
// Tests:
//   1. 0x55 (01010101)                         -> UART1 RX gets 0x55
//   2. 0x00 (all zeros)                        -> UART1 RX gets 0x00
//   3. 0xFF (all ones)                         -> UART1 RX gets 0xFF
//   4. 0xA5 then 0x3C, the 2nd flip while the
//      1st byte is still on the line           -> both, in order
//   5. SW[8] bounces 5 times                   -> exactly one byte (0x81)
//   6. scanner PWM 90 deg                      -> UART2 RX gets FF 5A
//   7. both directions at the same time:
//      PWM 45 deg + switch byte 0xC3           -> UART2 RX: FF 2D, UART1 RX: C3
// Prints "Test passed" or "Test failed" at the end.
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

module uart_loopback_tb;

    // ---------------- parameters ----------------
    localparam integer CLK_PER_US  = 50;
    localparam integer DEBOUNCE    = 100;              // SW[8] debounce in sim (2 us)
    localparam integer FRAME_CLK   = 10 * 434;          // one UART byte = 86.8 us
    localparam integer PWM_MIN_CLK = 1000 * CLK_PER_US;
    localparam integer PWM_MAX_CLK = 2000 * CLK_PER_US;

    // ---------------- DUT signals ----------------
    reg        clk = 1'b0;
    reg  [1:0] KEY = 2'b11;              // not pressed
    reg  [9:0] SW  = 10'b10_0000_0000;   // SW[9] up = reset
    reg        scan_pwm   = 1'b0;
    reg        iRx_serial = 1'b0;        // PC pin held LOW: must be ignored
    wire       o_Tx_Serial;
    wire [9:0] LEDR;
    wire [7:0] HEX0, HEX1, HEX2, HEX3, HEX4, HEX5;

    always #10 clk = ~clk;               // 50 MHz

    emulator_top #(
        .LED_HOLD(1000), .DEBUG_UART(1), .SW_DEBOUNCE(DEBOUNCE)
    ) dut (
        .MAX10_CLK1_50(clk), .KEY(KEY), .SW(SW), .LEDR(LEDR),
        .HEX0(HEX0), .HEX1(HEX1), .HEX2(HEX2), .HEX3(HEX3), .HEX4(HEX4), .HEX5(HEX5),
        .iRx_serial(iRx_serial), .o_Tx_Serial(o_Tx_Serial), .scan_pwm(scan_pwm)
    );

    // ---------------- expected-byte queues ----------------
    // q1 : bytes UART1 RX must receive (direction 1, PC -> FPGA)
    // q2 : bytes UART2 RX must receive (direction 2, FPGA -> PC)
    reg [7:0] q1 [0:63];
    reg [7:0] q2 [0:63];
    integer   wr1 = 0, rd1 = 0, wr2 = 0, rd2 = 0;
    integer   errors = 0;

    task expect1(input [7:0] b);
        begin q1[wr1] = b; wr1 = wr1 + 1; end
    endtask

    task expect2(input [7:0] b);
        begin q2[wr2] = b; wr2 = wr2 + 1; end
    endtask

    // direction 1 monitor: UART1 RX
    always @(posedge clk) begin
        if (dut.uart1_app_rx_valid) begin
            if (rd1 >= wr1) begin
                $display("%t  ERROR: UART1 RX unexpected byte %h", $time, dut.uart1_app_rx_data);
                errors = errors + 1;
            end else begin
                if (dut.uart1_app_rx_data !== q1[rd1]) begin
                    $display("%t  ERROR: UART1 RX got %h, expected %h",
                             $time, dut.uart1_app_rx_data, q1[rd1]);
                    errors = errors + 1;
                end else
                    $display("%t  OK   : UART1 RX byte %h", $time, dut.uart1_app_rx_data);
                rd1 = rd1 + 1;
            end
        end
    end

    // direction 2 monitor: UART2 RX
    always @(posedge clk) begin
        if (dut.uart2_app_rx_valid) begin
            if (rd2 >= wr2) begin
                $display("%t  ERROR: UART2 RX unexpected byte %h", $time, dut.uart2_app_rx_data);
                errors = errors + 1;
            end else begin
                if (dut.uart2_app_rx_data !== q2[rd2]) begin
                    $display("%t  ERROR: UART2 RX got %h, expected %h",
                             $time, dut.uart2_app_rx_data, q2[rd2]);
                    errors = errors + 1;
                end else
                    $display("%t  OK   : UART2 RX byte %h", $time, dut.uart2_app_rx_data);
                rd2 = rd2 + 1;
            end
        end
    end

    // ---------------- helpers ----------------
    task wait_clk(input integer n);
        begin repeat (n) @(negedge clk); end
    endtask

    // set the byte on SW[7:0], then flip SW[8] once
    task send_sw(input [7:0] b);
        begin
            expect1(b);
            @(negedge clk) SW[7:0] = b;
            wait_clk(10);
            SW[8] = ~SW[8];
        end
    endtask

    // pulse width for a given angle (same as emulator_top_tb)
    function integer width_for(input integer angle_deg);
        width_for = PWM_MIN_CLK + (angle_deg * (PWM_MAX_CLK - PWM_MIN_CLK) + 90) / 180;
    endfunction

    // one scanner PWM pulse (the low time is not important for pwm2angle)
    task pwm_pulse(input integer high_clk);
        begin
            @(negedge clk) scan_pwm = 1'b1;
            wait_clk(high_clk);
            scan_pwm = 1'b0;
        end
    endtask

    // all expected bytes arrived so far?
    task check_done(input integer test);
        begin
            if (rd1 != wr1 || rd2 != wr2) begin
                $display("Test %0d: FAIL (UART1 RX %0d of %0d bytes, UART2 RX %0d of %0d bytes)",
                         test, rd1, wr1, rd2, wr2);
                errors = errors + 1;
                rd1 = wr1;  rd2 = wr2;          // continue with the next test
            end else
                $display("Test %0d: done", test);
        end
    endtask

    // ---------------- tests ----------------
    initial begin
        $display("---- uart_loopback_tb: UART1 <-> UART2 loopback ----");

        wait_clk(10);
        SW[9] = 1'b0;                        // release reset
        wait_clk(10);

        // 1-3: single bytes
        send_sw(8'h55);  wait_clk(DEBOUNCE + FRAME_CLK + 1000);  check_done(1);
        send_sw(8'h00);  wait_clk(DEBOUNCE + FRAME_CLK + 1000);  check_done(2);
        send_sw(8'hFF);  wait_clk(DEBOUNCE + FRAME_CLK + 1000);  check_done(3);

        // 4: second flip while the first byte is still on the line
        send_sw(8'hA5);
        wait_clk(DEBOUNCE + 1000);           // 0xA5 is being sent now
        send_sw(8'h3C);                      // waits in uart_test_tx
        wait_clk(2 * FRAME_CLK + 2000);
        check_done(4);

        // 5: bouncing switch -> one byte
        expect1(8'h81);
        @(negedge clk) SW[7:0] = 8'h81;
        wait_clk(10);
        repeat (5) begin                     // 5 flips, 10 clocks apart
            SW[8] = ~SW[8];
            wait_clk(10);
        end
        wait_clk(DEBOUNCE + FRAME_CLK + 1000);
        check_done(5);

        // 6: direction 2 - scanner 90 deg -> status_tx sends FF 5A
        expect2(8'hFF);
        expect2(8'h5A);                      // 90
        pwm_pulse(width_for(90));
        wait_clk(2 * FRAME_CLK + 2000);
        check_done(6);

        // 7: both directions at the same time
        expect2(8'hFF);
        expect2(8'h2D);                      // 45
        @(negedge clk) SW[7:0] = 8'hC3;
        pwm_pulse(width_for(45));
        expect1(8'hC3);
        SW[8] = ~SW[8];                      // flip right when the PWM pulse ends
        wait_clk(2 * FRAME_CLK + 2000);
        check_done(7);

        // ---------------- result ----------------
        $display("---- UART1 RX: %0d bytes, UART2 RX: %0d bytes ----", rd1, rd2);
        if (errors == 0) $display("Test passed");
        else             $display("Test failed (%0d errors)", errors);
        $stop;
    end

endmodule
