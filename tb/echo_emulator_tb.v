// -----------------------------------------------------------------------------
// echo_emulator_tb.v
// Project 3783 - Ultrasonic sensor RADAR stimulus hardware emulator
// Ver   : 0.1   Date: 10.12.2026
//
// Self-checking testbench for echo_emulator.v (real 50 MHz parameters).
// Two instances share the same inputs:
//   dut    : NO_TARGET_US = 0   (no echo when there is no target)
//   dut_nt : NO_TARGET_US = 200 (short timeout echo, to check the parameter)
//
// A monitor counts how many echoes were seen and the width of the last one
// (in clocks). Inputs are driven on negedge clk to avoid races.
//
// Tests:
//   1-3  hit, 10 / 50 / 100 cm         -> one echo, width = dist * 2900 clocks
//   4    no hit                        -> dut: no echo, dut_nt: 200 us echo
//   5    trigger too short (5 us)      -> no echo
//   6    distance 0                    -> no echo
//   7    second trigger during echo    -> ignored, still one echo
//   8    hit / distance change in echo -> echo width not changed
//   9    reset in the middle of echo   -> echo low, next trigger works
// Prints "Test passed" or "Test failed" at the end.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module echo_emulator_tb;

    localparam integer CLK_PER_US = 50;
    localparam integer CLK_PER_CM = 58 * CLK_PER_US;     // 2900

    reg        clk   = 1'b0;
    reg        rst_n = 1'b0;
    reg        trig  = 1'b0;
    reg        hit   = 1'b0;
    reg  [7:0] dist  = 8'd0;
    wire       echo, echo_nt;

    always #10 clk = ~clk;                               // 50 MHz

    echo_emulator #(.DIST_W(8)) dut (
        .clk(clk), .rst_n(rst_n), .trig_in(trig), .hit(hit),
        .tgt_dist(dist), .echo_out(echo)
    );

    echo_emulator #(.DIST_W(8), .NO_TARGET_US(200)) dut_nt (
        .clk(clk), .rst_n(rst_n), .trig_in(trig), .hit(hit),
        .tgt_dist(dist), .echo_out(echo_nt)
    );

    // ---------------- echo monitors -------------------------
    integer run = 0,    last_w = 0,    n_echo = 0;      // dut
    integer run_nt = 0, last_w_nt = 0, n_echo_nt = 0;   // dut_nt
    reg echo_prev = 1'b0, echo_nt_prev = 1'b0;

    always @(posedge clk) begin
        if (echo) run = run + 1;
        if (echo_prev && !echo) begin
            last_w = run;  n_echo = n_echo + 1;  run = 0;
        end
        echo_prev = echo;

        if (echo_nt) run_nt = run_nt + 1;
        if (echo_nt_prev && !echo_nt) begin
            last_w_nt = run_nt;  n_echo_nt = n_echo_nt + 1;  run_nt = 0;
        end
        echo_nt_prev = echo_nt;
    end

    // ---------------- helpers --------------------------------
    integer errors = 0;

    task wait_us(input integer us);
        begin repeat (us * CLK_PER_US) @(negedge clk); end
    endtask

    task send_trig(input integer us);
        begin
            @(negedge clk) trig = 1'b1;
            repeat (us * CLK_PER_US) @(negedge clk);
            trig = 1'b0;
        end
    endtask

    task clear_counts;
        begin
            @(negedge clk);
            n_echo = 0;  last_w = 0;  run = 0;
            n_echo_nt = 0;  last_w_nt = 0;  run_nt = 0;
        end
    endtask

    // check number of echoes and the width of the last one
    task check(input integer test, input integer exp_n, input integer exp_w,
               input integer got_n, input integer got_w);
        begin
            if (got_n == exp_n && (exp_n == 0 || got_w == exp_w))
                $display("Test %0d: OK   (echoes %0d, width %0d clocks)", test, got_n, got_w);
            else begin
                $display("Test %0d: FAIL (echoes %0d exp %0d, width %0d exp %0d)",
                         test, got_n, exp_n, got_w, exp_w);
                errors = errors + 1;
            end
        end
    endtask

    // one trigger with given hit / distance, wait until the echo is over
    task one_shot(input integer test, input integer h, input integer d);
        begin
            clear_counts;
            @(negedge clk) begin hit = h; dist = d; end
            send_trig(10);
            wait_us(d * 58 + 500);
            check(test, (h && d != 0) ? 1 : 0, d * CLK_PER_CM, n_echo, last_w);
        end
    endtask

    // ---------------- tests ----------------------------------
    initial begin
        repeat (5) @(negedge clk);
        rst_n = 1'b1;
        repeat (5) @(negedge clk);

        // 1-3: normal echoes
        one_shot(1, 1, 10);
        one_shot(2, 1, 50);
        one_shot(3, 1, 100);

        // 4: no target
        clear_counts;
        @(negedge clk) begin hit = 1'b0; dist = 8'd50; end
        send_trig(10);
        wait_us(3500);
        check(4, 0, 0, n_echo, last_w);
        check(4, 1, 200 * CLK_PER_US, n_echo_nt, last_w_nt);

        // 5: trigger too short
        clear_counts;
        @(negedge clk) begin hit = 1'b1; dist = 8'd50; end
        send_trig(5);
        wait_us(3500);
        check(5, 0, 0, n_echo, last_w);

        // 6: distance 0
        one_shot(6, 1, 0);

        // 7: second trigger during the echo is ignored
        clear_counts;
        @(negedge clk) begin hit = 1'b1; dist = 8'd50; end
        send_trig(10);
        wait_us(1000);
        send_trig(10);                                   // echo is high now
        wait_us(6000);
        check(7, 1, 50 * CLK_PER_CM, n_echo, last_w);

        // 8: hit / distance change during the echo
        clear_counts;
        @(negedge clk) begin hit = 1'b1; dist = 8'd50; end
        send_trig(10);
        wait_us(1000);
        @(negedge clk) begin hit = 1'b0; dist = 8'd10; end
        wait_us(3000);
        check(8, 1, 50 * CLK_PER_CM, n_echo, last_w);

        // 9: reset in the middle of the echo, then a normal trigger
        @(negedge clk) begin hit = 1'b1; dist = 8'd100; end
        send_trig(10);
        wait_us(1000);
        @(negedge clk) rst_n = 1'b0;
        repeat (3) @(negedge clk);
        if (echo !== 1'b0) begin
            $display("Test 9: FAIL (echo still high in reset)");
            errors = errors + 1;
        end
        rst_n = 1'b1;
        repeat (5) @(negedge clk);
        one_shot(9, 1, 10);

        // ---------------- result ----------------
        if (errors == 0) $display("Test passed");
        else             $display("Test failed (%0d errors)", errors);
        $stop;
    end

endmodule
