// -----------------------------------------------------------------------------
// pwm2angle.v
// Project 3783 - Ultrasonic sensor RADAR stimulus hardware emulator
// Board : DE10-Lite (MAX 10), clock 50 MHz
// Ver   : 0.1   Date: 26.11.2026
//
// Measures the high time of the servo PWM signal and converts it to an angle.
//   pulse = PULSE_MIN_US  ->  angle = 0
//   pulse = PULSE_MAX_US  ->  angle = ANGLE_MAX
//   in between            ->  linear, rounded to the nearest degree
//
// angle_valid is a one-clock pulse after every measured pulse (one per PWM
// period, 50 Hz for a standard servo). angle keeps its value until the next one.
//
// Pulses slightly outside the range are clamped (to 0 or ANGLE_MAX).
// Pulses that are clearly wrong are ignored (no angle_valid):
//   shorter than PULSE_MIN_US / 2  (noise / glitch)
//   longer  than 2 * PULSE_MAX_US  (line stuck high)
//
// OPEN QUESTION for group 1: PULSE_MIN_US / PULSE_MAX_US of their servo
// (1000/2000 us is the common default, some servos use 500/2500 us).
// -----------------------------------------------------------------------------
module pwm2angle #(
    parameter integer ANGLE_W      = 8,
    parameter integer CLK_FREQ_HZ  = 50_000_000,
    parameter integer PULSE_MIN_US = 1000,     // pulse width for 0 deg
    parameter integer PULSE_MAX_US = 2000,     // pulse width for ANGLE_MAX
    parameter integer ANGLE_MAX    = 180
)(
    input  wire               clk,
    input  wire               rst_n,         // synchronous, active low
    input  wire               pwm_in,        // asynchronous PWM input
    output reg  [ANGLE_W-1:0] angle,
    output reg                angle_valid
);

    // ---------------- constants (in clocks) ----------------
    localparam integer CLK_PER_US = CLK_FREQ_HZ / 1_000_000;
    localparam integer MIN_CLK    = PULSE_MIN_US * CLK_PER_US;    //  50,000
    localparam integer MAX_CLK    = PULSE_MAX_US * CLK_PER_US;    // 100,000
    localparam integer RANGE_CLK  = MAX_CLK - MIN_CLK;            //  50,000
    localparam integer REJECT_LO  = MIN_CLK / 2;                  //  25,000
    localparam integer CNT_MAX    = 2 * MAX_CLK;                  // 200,000
    localparam integer CNT_W      = $clog2(CNT_MAX + 1);          // 18 bits

    // angle = (width - MIN_CLK) * ANGLE_MAX / RANGE_CLK
    // Division by a constant is done as multiply + shift:
    //   SCALE = ANGLE_MAX * 2^SHIFT / RANGE_CLK  (rounded)
    localparam integer SHIFT   = 20;
    localparam integer SCALE   = (ANGLE_MAX * (1 << SHIFT) + RANGE_CLK / 2) / RANGE_CLK;  // 3775
    localparam integer SCALE_W = $clog2(SCALE + 1);
    localparam integer PROD_W  = CNT_W + SCALE_W + 1;

    // ---------------- 2-FF synchronizer + edge detect ------
    // Reset values are 1 so that a pulse already in progress when reset is
    // released is not seen as a rising edge (it would be measured too short).
    reg [1:0] pwm_sync;
    reg       pwm_prev;

    always @(posedge clk) begin
        if (!rst_n) begin
            pwm_sync <= 2'b11;
            pwm_prev <= 1'b1;
        end else begin
            pwm_sync <= {pwm_sync[0], pwm_in};
            pwm_prev <= pwm_sync[1];
        end
    end

    wire pwm  = pwm_sync[1];
    wire rise = pwm & ~pwm_prev;
    wire fall = ~pwm & pwm_prev;

    // ---------------- high-time counter --------------------
    // high_cnt = number of clocks the pulse has been high.
    // 0 means "not measuring" (no rising edge seen yet).
    reg [CNT_W-1:0] high_cnt;

    always @(posedge clk) begin
        if (!rst_n)
            high_cnt <= {CNT_W{1'b0}};
        else if (rise)
            high_cnt <= 1;                                   // first high clock
        else if (pwm && high_cnt != 0 && high_cnt != CNT_MAX)
            high_cnt <= high_cnt + 1'b1;                     // saturates at CNT_MAX
        else if (!pwm)
            high_cnt <= {CNT_W{1'b0}};
    end

    // ---------------- conversion to angle ------------------
    // Clock 1 (falling edge): latch the width.
    // Clock 2: check / clamp / scale, output angle with angle_valid.
    reg [CNT_W-1:0] width;
    reg             calc;

    wire [CNT_W-1:0]   offset  = width - MIN_CLK;
    wire [PROD_W-1:0]  product = offset * SCALE + (1 << (SHIFT - 1));   // +0.5 for rounding
    wire [ANGLE_W-1:0] scaled  = product >> SHIFT;

    always @(posedge clk) begin
        if (!rst_n) begin
            width       <= {CNT_W{1'b0}};
            calc        <= 1'b0;
            angle       <= {ANGLE_W{1'b0}};
            angle_valid <= 1'b0;
        end else begin
            angle_valid <= 1'b0;
            calc        <= fall;

            if (fall)
                width <= high_cnt;

            if (calc) begin
                if (width < REJECT_LO || width >= CNT_MAX) begin
                    // glitch, stuck line, or partial pulse after reset: ignore
                end else if (width <= MIN_CLK) begin
                    angle       <= {ANGLE_W{1'b0}};
                    angle_valid <= 1'b1;
                end else if (width >= MAX_CLK) begin
                    angle       <= ANGLE_MAX;
                    angle_valid <= 1'b1;
                end else begin
                    angle       <= scaled;
                    angle_valid <= 1'b1;
                end
            end
        end
    end

endmodule