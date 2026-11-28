// -----------------------------------------------------------------------------
// tb_emulator_top.v
// Project 3783 - testbench for the path  PWM -> pwm2angle -> UART1 TX
// Ver   : 0.1   Date: 26.11.2026
//
// The testbench plays the radar board (drives scan_pwm) and the host PC
// (decodes o_Tx_Serial with a uart_rx from the soft IP). For every PWM pulse
// it computes the expected angle and checks the byte that arrives on the serial.
//
// Tests:
//   1. sweep 0..180 deg in 5 deg steps (the scan steps from the work plan)
//   2. single degrees near both ends (1, 179) and the exact midpoint (90)
//   3. pulses slightly out of range -> clamped to 0 / 180
//   4. a glitch (300 us) -> must be ignored, no byte sent
//
// PWM period: a real servo uses 20 ms. pwm2angle measures only the high time,
// so the low time is shortened here (PWM_PERIOD_US) to make the simulation fast.
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

module emulator_top_tb;

    // ---------------- parameters ----------------
    localparam integer CLK_PERIOD_NS = 20;            // 50 MHz
    localparam integer CLK_PER_US    = 50;
    localparam integer PWM_MIN_US    = 1000;          // must match emulator_top
    localparam integer PWM_MAX_US    = 2000;
    localparam integer PWM_PERIOD_US = 2500;          // real servo: 20000
    localparam integer MIN_CLK       = PWM_MIN_US * CLK_PER_US;
    localparam integer MAX_CLK       = PWM_MAX_US * CLK_PER_US;
    localparam integer PERIOD_CLK    = PWM_PERIOD_US * CLK_PER_US;

    // ---------------- DUT signals ----------------
    reg        clk = 1'b0;
    reg  [1:0] KEY = 2'b11;          // not pressed
    reg  [9:0] SW  = 10'b10_0000_0000; // SW[9] up = reset
    reg        scan_pwm = 1'b0;
    reg        iRx_serial = 1'b1;    // UART idle
    wire       o_Tx_Serial;
    wire [9:0] LEDR;
    wire [7:0] HEX0, HEX1, HEX2, HEX3, HEX4, HEX5;

    always #(CLK_PERIOD_NS/2) clk = ~clk;

    emulator_top #(.LED_HOLD(1000)) dut (
        .MAX10_CLK1_50(clk), .KEY(KEY), .SW(SW), .LEDR(LEDR),
        .HEX0(HEX0), .HEX1(HEX1), .HEX2(HEX2), .HEX3(HEX3), .HEX4(HEX4), .HEX5(HEX5),
        .iRx_serial(iRx_serial), .o_Tx_Serial(o_Tx_Serial), .scan_pwm(scan_pwm)
    );

    // ---------------- "host PC": serial decoder ----------------
    wire       pc_rx_dv;
    wire [7:0] pc_rx_byte;

    uart_rx #(.CLKS_PER_BIT_param(434)) u_pc_rx (
        .i_Clock(clk), .i_Rx_Serial(o_Tx_Serial),
        .o_Rx_DV(pc_rx_dv), .o_Rx_Byte(pc_rx_byte)
    );

    // ---------------- expected-angle queue ----------------
    reg [7:0] exp_q [0:255];
    integer   wr_ptr = 0, rd_ptr = 0;
    integer   errors = 0, sent = 0;

    always @(posedge clk) begin
        if (pc_rx_dv) begin
            if (rd_ptr >= wr_ptr) begin
                $display("%t  ERROR: unexpected byte %0d", $time, pc_rx_byte);
                errors = errors + 1;
            end else begin
                if (pc_rx_byte !== exp_q[rd_ptr]) begin
                    $display("%t  ERROR: got %0d, expected %0d", $time, pc_rx_byte, exp_q[rd_ptr]);
                    errors = errors + 1;
                end else
                    $display("%t  OK   : angle %0d", $time, pc_rx_byte);
                rd_ptr = rd_ptr + 1;
            end
        end
    end

    // ---------------- PWM pulse task ----------------
    // high_clk : pulse width in clocks
    // expect_byte : 1 = a byte must arrive, 0 = pulse must be ignored
    task pwm_pulse(input integer high_clk, input integer expect_byte);
        real    exact;
        integer exp_angle;
        begin
            if (expect_byte) begin
                exact = (high_clk - MIN_CLK) * 180.0 / (MAX_CLK - MIN_CLK);
                if (exact < 0.0)   exact = 0.0;
                if (exact > 180.0) exact = 180.0;
                exp_angle = $rtoi(exact + 0.5);
                exp_q[wr_ptr] = exp_angle;
                wr_ptr = wr_ptr + 1;
            end
            sent = sent + 1;
            @(negedge clk) scan_pwm = 1'b1;
            repeat (high_clk) @(negedge clk);
            scan_pwm = 1'b0;
            repeat (PERIOD_CLK - high_clk) @(negedge clk);
        end
    endtask

    // pulse width for a given angle (rounded to whole clocks)
    function integer width_for(input integer angle_deg);
        width_for = MIN_CLK + (angle_deg * (MAX_CLK - MIN_CLK) + 90) / 180;
    endfunction

    // ---------------- stimulus ----------------
    integer a;
    initial begin
        $display("---- tb_emulator_top: PWM -> angle -> UART1 TX ----");

        repeat (10) @(negedge clk);
        SW[9] = 1'b0;                       // release reset
        repeat (10) @(negedge clk);

        // 1. sweep 0..180 in 5 deg steps
        for (a = 0; a <= 180; a = a + 5)
            pwm_pulse(width_for(a), 1);

        // 2. single degrees and midpoint
        pwm_pulse(width_for(1),   1);
        pwm_pulse(width_for(179), 1);
        pwm_pulse(75_000,         1);       // exactly 1500 us -> 90

        // 3. out of range -> clamp
        pwm_pulse(900  * CLK_PER_US, 1);    //  900 us -> 0
        pwm_pulse(2100 * CLK_PER_US, 1);    // 2100 us -> 180

        // 4. glitch -> ignored
        pwm_pulse(300  * CLK_PER_US, 0);    //  300 us -> no byte

        // wait for the last frame (10 bits * 434 clocks) and a margin
        repeat (434 * 12) @(negedge clk);

        if (rd_ptr != wr_ptr) begin
            $display("ERROR: %0d bytes expected, %0d received", wr_ptr, rd_ptr);
            errors = errors + 1;
        end

        $display("---- %0d pulses, %0d bytes expected, %0d received ----", sent, wr_ptr, rd_ptr);
        if (errors == 0) $display("---- TEST PASSED ----");
        else             $display("---- TEST FAILED: %0d errors ----", errors);
        $stop;
    end

    // TX activity LED should have lit at least once
    reg tx_led_seen = 1'b0;
    always @(posedge clk) if (LEDR[2]) tx_led_seen <= 1'b1;
    initial begin
        wait (rd_ptr > 0);
        repeat (2000) @(negedge clk);
        if (!tx_led_seen) $display("WARNING: LEDR[2] (TX activity) never lit");
    end

endmodule