// -----------------------------------------------------------------------------
// status_tx_tb.v - self-checking testbench for status_tx
// Project 3783
// Ver   : 0.1   Date: 03.12.2026
//
// The real UART soft IP is used: status_tx -> UART_top (TX) -> serial line ->
// uart_rx ("host PC"). Every byte that the host receives is compared with a
// queue of expected bytes. A small CLKS_PER_BIT (16) keeps the simulation short.
//
// Tests:
//   1. After reset, no measurement -> nothing is sent.
//   2. First scanner angle -> [FF][angle].
//   3. The same angle again (3 times, like one servo step) -> nothing is sent.
//   4. A new scanner angle -> [FF][angle].
//   5. First tracker angle -> [FE][angle].
//   6. Scanner and tracker in the same clock -> both sent, scanner first.
//   7. New angles while a message is being sent -> only the newest scanner
//      angle is sent after it, then the tracker angle.
//   8. Angle changes and returns to the last sent value before it was sent
//      -> nothing is sent (the host already has this value).
//   9. Range ends 0 and 180 are sent correctly.
//  10. Reset -> the same angle as before reset is sent again.
//  11. Group 1 scan: 10..170 deg in 10 deg steps, 3 PWM pulses per step
//      -> exactly one message per step.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module status_tx_tb;

    localparam integer CPB     = 16;              // clocks per UART bit (sim)
    localparam integer MSG_CLK = 2 * 10 * CPB;    // one message = 2 frames

    reg        clk   = 1'b0;
    reg        rst_n = 1'b0;
    reg  [7:0] scan_angle  = 8'd0;
    reg        scan_valid  = 1'b0;
    reg  [7:0] track_angle = 8'd0;
    reg        track_valid = 1'b0;

    wire       tx_dv, tx_busy, tx_done, serial;
    wire [7:0] tx_byte;
    wire       rx_valid_unused;
    wire [7:0] rx_data_unused;

    integer errors = 0;
    integer k;

    always #10 clk = ~clk;   // 50 MHz

    status_tx dut (
        .clk(clk), .rst_n(rst_n),
        .scan_angle(scan_angle),   .scan_angle_valid(scan_valid),
        .track_angle(track_angle), .track_angle_valid(track_valid),
        .tx_dv(tx_dv), .tx_byte(tx_byte), .tx_busy(tx_busy), .tx_done(tx_done)
    );

    UART_top #(.CLKS_PER_BIT(CPB)) u_uart (
        .clk(clk), .iRx_serial(1'b1), .o_Tx_Serial(serial),
        .app_rx_valid(rx_valid_unused), .app_rx_data(rx_data_unused),
        .app_tx_dv(tx_dv), .app_tx_byte(tx_byte),
        .app_tx_busy(tx_busy), .app_tx_done(tx_done)
    );

    // ---------------- "host PC" ----------------
    wire       pc_dv;
    wire [7:0] pc_byte;

    uart_rx #(.CLKS_PER_BIT_param(CPB)) u_pc (
        .i_Clock(clk), .i_Rx_Serial(serial),
        .o_Rx_DV(pc_dv), .o_Rx_Byte(pc_byte)
    );

    // ---------------- expected byte queue ----------------
    reg [7:0] exp_q [0:255];
    integer   wr_ptr = 0, rd_ptr = 0;

    task expect_msg(input [7:0] id, input [7:0] data);
        begin
            exp_q[wr_ptr]     = id;
            exp_q[wr_ptr + 1] = data;
            wr_ptr = wr_ptr + 2;
        end
    endtask

    always @(posedge clk) begin
        if (pc_dv) begin
            if (rd_ptr >= wr_ptr) begin
                $display("%t  ERROR: unexpected byte %h", $time, pc_byte);
                errors = errors + 1;
            end else begin
                if (pc_byte !== exp_q[rd_ptr]) begin
                    $display("%t  ERROR: got %h, expected %h", $time, pc_byte, exp_q[rd_ptr]);
                    errors = errors + 1;
                end else
                    $display("%t  OK   : %h", $time, pc_byte);
                rd_ptr = rd_ptr + 1;
            end
        end
    end

    // ---------------- helpers ----------------
    // one measurement (one-clock valid pulse), driven on the falling edge
    task scan_meas(input [7:0] a);
        begin
            @(negedge clk) begin scan_angle = a; scan_valid = 1'b1; end
            @(negedge clk) scan_valid = 1'b0;
        end
    endtask

    task track_meas(input [7:0] a);
        begin
            @(negedge clk) begin track_angle = a; track_valid = 1'b1; end
            @(negedge clk) track_valid = 1'b0;
        end
    endtask

    // wait long enough for n messages, then check the queue is empty
    task wait_msgs(input integer n);
        begin
            repeat (n * MSG_CLK + 4 * CPB) @(negedge clk);
            if (rd_ptr != wr_ptr) begin
                $display("%t  ERROR: %0d bytes still missing", $time, wr_ptr - rd_ptr);
                errors = errors + 1;
                rd_ptr = wr_ptr;          // resync for the next test
            end
        end
    endtask

    // ---------------- watchdog ----------------
    initial begin : watchdog
        #5_000_000;
        $display("Test failed: timeout");
        $finish;
    end

    // ---------------- tests ----------------
    initial begin
        repeat (3) @(negedge clk);
        rst_n = 1'b1;

        // 1. nothing sent without a measurement
        wait_msgs(2);

        // 2. first scanner angle
        expect_msg(8'hFF, 8'd90);
        scan_meas(8'd90);
        wait_msgs(1);

        // 3. the same angle 3 times -> nothing
        for (k = 0; k < 3; k = k + 1) begin
            scan_meas(8'd90);
            repeat (100) @(negedge clk);
        end
        wait_msgs(1);

        // 4. new scanner angle
        expect_msg(8'hFF, 8'd100);
        scan_meas(8'd100);
        wait_msgs(1);

        // 5. first tracker angle
        expect_msg(8'hFE, 8'd45);
        track_meas(8'd45);
        wait_msgs(1);

        // 6. both in the same clock -> scanner first
        expect_msg(8'hFF, 8'd110);
        expect_msg(8'hFE, 8'd50);
        @(negedge clk) begin
            scan_angle  = 8'd110; scan_valid  = 1'b1;
            track_angle = 8'd50;  track_valid = 1'b1;
        end
        @(negedge clk) begin scan_valid = 1'b0; track_valid = 1'b0; end
        wait_msgs(2);

        // 7. new values while a message is being sent
        expect_msg(8'hFF, 8'd120);
        expect_msg(8'hFF, 8'd140);
        expect_msg(8'hFE, 8'd60);
        scan_meas(8'd120);
        repeat (5 * CPB) @(negedge clk);       // in the middle of the ID byte
        scan_meas(8'd130);
        repeat (5 * CPB) @(negedge clk);
        scan_meas(8'd140);                     // only this one must be sent
        track_meas(8'd60);
        wait_msgs(3);

        // 8. change and return to the last sent value -> nothing more
        expect_msg(8'hFF, 8'd10);
        scan_meas(8'd10);
        repeat (5 * CPB) @(negedge clk);       // message 10 is being sent
        scan_meas(8'd20);
        scan_meas(8'd10);
        wait_msgs(2);

        // 9. range ends
        expect_msg(8'hFF, 8'd180);
        scan_meas(8'd180);
        wait_msgs(1);
        expect_msg(8'hFF, 8'd0);
        scan_meas(8'd0);
        wait_msgs(1);

        // 10. reset -> the same angle (0) is sent again
        @(negedge clk) rst_n = 1'b0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        expect_msg(8'hFF, 8'd0);
        scan_meas(8'd0);
        wait_msgs(1);

        // 11. group 1 scan: 10..170 step 10, 3 pulses per step
        for (k = 10; k <= 170; k = k + 10) begin
            expect_msg(8'hFF, k);
            scan_meas(k);
            repeat (MSG_CLK) @(negedge clk);
            scan_meas(k);
            repeat (MSG_CLK) @(negedge clk);
            scan_meas(k);
            repeat (MSG_CLK) @(negedge clk);
        end
        wait_msgs(1);

        if (errors == 0) $display("Test passed");
        else             $display("Test failed: %0d errors", errors);
        disable watchdog;
        $finish;
    end

endmodule
