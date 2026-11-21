// -----------------------------------------------------------------------------
// leds_ctrl_tb.v - self-checking testbench for leds_ctrl
// Small parameter (HALF = 10) so the test runs in a short simulation.
// Buttons are modeled as on the board: a press holds the button for a few
// clocks and then releases it.
//
// Tests:
//   1. After reset: LED1 and LED2 are OFF, LED2 does not blink.
//   2. LED1 is ON while btn1 is pressed and OFF after release.
//   3. 1st press + release of btn2 -> LED2 blinks, toggling every HALF clocks.
//   4. 2nd press + release of btn2 -> LED2 stops and stays OFF.
//   5. 3rd press + release of btn2 -> LED2 blinks again.
// Corner cases:
//   6. btn1 pressed while LED2 blinks -> LED1 ON, blinking not disturbed.
//   7. btn1 and btn2 pressed together -> LED1 ON and blinking stops.
//   8. Long press of btn2 -> counted as ONE press (no repeat toggles).
//   9. Very short press of btn2 (one clock) -> still counted as a press.
//  10. Two fast presses of btn2 -> two toggles (start + stop).
//  11. Reset while LED2 blinks -> LED2 OFF and blinking does not resume.
//  12. btn2 held while reset is released -> counted as one press after reset.
//  (all tests drive the inputs on the falling clock edge, to avoid races)
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module leds_ctrl_tb;

    localparam integer HALF = 10;   // blink half period [clocks]

    reg  clk   = 1'b0;
    reg  rst_n = 1'b0;
    reg  btn1  = 1'b0;
    reg  btn2  = 1'b0;
    wire led1, led2;
    integer errors = 0;

    always #10 clk = ~clk;   // 50 MHz

    leds_ctrl #(.HALF_PERIOD_CYCLES(HALF)) dut (
        .clk(clk), .rst_n(rst_n), .btn1(btn1), .btn2(btn2),
        .led1(led1), .led2(led2)
    );

    // ---- helper: report an error ----
    task check(input cond, input [8*40-1:0] msg);
        if (!cond) begin
            errors = errors + 1;
            $display("ERROR at %0t: %0s", $time, msg);
        end
    endtask

    // ---- helper: LED2 must not change for n clocks ----
	 // we use this when we want to check led2 is OFF
    task expect_led2_steady(input integer n, input expected);
        integer k;
        for (k = 0; k < n; k = k + 1) begin
            @(negedge clk);
            check(led2 === expected, "led2 changed while it should be steady");
        end
    endtask

    // ---- helper: LED2 must toggle exactly every HALF clocks ----
    task expect_led2_blinking(input integer toggles);
        integer t, k;
        reg prev;
        begin
            @(posedge led2 or negedge led2);   // align to a toggle
            @(negedge clk);
            for (t = 0; t < toggles; t = t + 1) begin
                prev = led2;
                for (k = 0; k < HALF - 1; k = k + 1) begin
                    @(negedge clk);
                    check(led2 === prev, "led2 toggled too early");
                end
                @(negedge clk);
                check(led2 !== prev, "led2 did not toggle on time");
            end
        end
    endtask

    // ---- helper: press btn2 for a few clocks, then release ----
    task press_release_btn2;
        begin
            @(negedge clk) btn2 = 1'b1;
            repeat (4) @(negedge clk);
            btn2 = 1'b0;
            repeat (4) @(negedge clk);
        end
    endtask

    // ---- helper: press btn2 for n clocks (driven on negedge), then release ----
    task press_btn2_clocks(input integer n);
        begin
            @(negedge clk) btn2 = 1'b1;
            repeat (n) @(negedge clk);
            btn2 = 1'b0;
            repeat (4) @(negedge clk);
        end
    endtask

    // ---- watchdog: stop the simulation if a wait never ends ----
    initial begin : watchdog
        #100_000;
        $display("Test failed: timeout (LED2 never toggled?)");
        $finish;
    end

    initial begin
        repeat (3) @(negedge clk);
        rst_n = 1'b1;

        // 1. after reset: both LEDs OFF, no blinking
        expect_led2_steady(4 * HALF, 1'b0);
        check(led1 === 1'b0, "led1 not OFF after reset");

        // 2. LED1 is ON only while btn1 is pressed (2-clock sync latency)
        @(negedge clk) btn1 = 1'b1;
        repeat (3) @(negedge clk); // waiting 3 cycles because the 2 ff sync
        check(led1 === 1'b1, "led1 not ON while btn1 pressed");
        repeat (5) @(negedge clk);
        check(led1 === 1'b1, "led1 not ON while btn1 held");
        btn1 = 1'b0;
        repeat (3) @(negedge clk);
        check(led1 === 1'b0, "led1 not OFF after btn1 release");

        // 3. 1st press + release of btn2: LED2 starts blinking
        press_release_btn2;
        expect_led2_blinking(4);

        // 4. 2nd press + release of btn2: LED2 stops and stays OFF
        press_release_btn2;
        expect_led2_steady(4 * HALF, 1'b0); // we need at least HALF cycles to check it. 4*HALF is a safe distance

        // 5. 3rd press + release of btn2: LED2 blinks again
        press_release_btn2;
        expect_led2_blinking(4);

        // 6. btn1 pressed while LED2 blinks: LED1 ON, blinking keeps its timing
        fork
            begin
                @(negedge clk) btn1 = 1'b1;
                repeat (4) @(negedge clk);
                check(led1 === 1'b1, "led1 not ON (btn1 during blinking)");
                repeat (3 * HALF) @(negedge clk);
                btn1 = 1'b0;
            end
            expect_led2_blinking(3);
        join
        repeat (4) @(negedge clk);
        check(led1 === 1'b0, "led1 not OFF after btn1 release");

        // 7. both buttons pressed together: LED1 ON and blinking stops
		  // led2 is blinking at the start
        @(negedge clk) begin btn1 = 1'b1; btn2 = 1'b1; end
        repeat (4) @(negedge clk);
        check(led1 === 1'b1, "led1 not ON (both buttons pressed)");
        btn1 = 1'b0; btn2 = 1'b0;
        repeat (4) @(negedge clk);
        check(led1 === 1'b0, "led1 not OFF (both buttons released)");
        expect_led2_steady(4 * HALF, 1'b0);

        // 8. long press of btn2: one start only, blinking during and after hold
        fork
            begin
                @(negedge clk) btn2 = 1'b1;
                repeat (6 * HALF) @(negedge clk);
                btn2 = 1'b0;
            end
            expect_led2_blinking(4);
        join
        expect_led2_blinking(2);

        // 9. one-clock press of btn2: blinking stops
        press_btn2_clocks(1);
        expect_led2_steady(4 * HALF, 1'b0);

        // 10. two fast presses: start + stop -> LED2 stays OFF
        press_btn2_clocks(2);
        press_btn2_clocks(2);
        expect_led2_steady(4 * HALF, 1'b0);

        // 11. reset while blinking: LED2 OFF, blinking does not resume
        press_btn2_clocks(2);
        expect_led2_blinking(2);
        @(negedge clk) rst_n = 1'b0;
        repeat (3) @(negedge clk);
        check(led2 === 1'b0, "led2 not OFF during reset");
        rst_n = 1'b1;
        expect_led2_steady(4 * HALF, 1'b0);

        // 12. btn2 held while reset is released: counted as one press
        @(negedge clk) begin btn2 = 1'b1; rst_n = 1'b0; end
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        repeat (4) @(negedge clk);
        btn2 = 1'b0;
        expect_led2_blinking(2);

        if (errors == 0) $display("Test passed");
        else             $display("Test failed: %0d errors", errors);
        disable watchdog;    // tests done: no timeout message after PASS
        $finish;
    end

endmodule