// -----------------------------------------------------------------------------
// echo_emulator.v
// Project 3783 - Ultrasonic sensor RADAR stimulus hardware emulator
// Board : DE10-Lite (MAX 10), clock 50 MHz
// Ver   : 0.1   Date: 10.12.2026
//
// Emulates the Trig / Echo interface of the US-025 ultrasonic sensor
// (HC-SR04 compatible) used by group 1.
//
//   1. Wait for a trigger pulse on trig_in (rising edge).
//   2. Measure how long it is high. A pulse shorter than TRIG_MIN_US
//      (minus 10% margin) is ignored.
//   3. On the falling edge of the trigger: latch hit and tgt_dist.
//        hit = 1 -> echo width = tgt_dist * US_PER_CM microseconds
//        hit = 0 -> echo width = NO_TARGET_US (0 = no echo at all)
//   4. Drive echo_out high for that time, then go back to step 1.
//
// hit and tgt_dist are latched at the trigger, so a servo move or a new
// target distance during the echo does not change the running echo.
// A trigger that arrives while the echo is high is ignored.
// tgt_dist = 0 gives no echo.
//
// Distance formula (sensor datasheet): distance [cm] = echo [us] / 58
//
// OPEN QUESTION for group 1: what do they expect when there is no target
// (no echo, or a long timeout echo)? Set NO_TARGET_US accordingly.
// -----------------------------------------------------------------------------
module echo_emulator #(
    parameter integer DIST_W       = 8,
    parameter integer CLK_FREQ_HZ  = 50_000_000,
    parameter integer TRIG_MIN_US  = 10,      // minimum trigger width (datasheet)
    parameter integer US_PER_CM    = 58,      // echo time per 1 cm of distance
    parameter integer NO_TARGET_US = 0        // echo width when hit = 0 (0 = none)
)(
    input  wire              clk,
    input  wire              rst_n,          // synchronous, active low
    input  wire              trig_in,        // asynchronous, from radar board
    input  wire              hit,            // sensor points at the target
    input  wire [DIST_W-1:0] tgt_dist,       // target distance in cm
    output reg               echo_out        // to radar board
);

    // ---------------- constants (in clocks) ----------------
    localparam integer CLK_PER_US    = CLK_FREQ_HZ / 1_000_000;          // 50
    localparam integer CLK_PER_CM    = US_PER_CM * CLK_PER_US;           // 2,900
    localparam integer TRIG_MIN_CLK  = TRIG_MIN_US * CLK_PER_US;         // 500
    localparam integer TRIG_OK_CLK   = TRIG_MIN_CLK - TRIG_MIN_CLK / 10; // 450 (10% margin)
    localparam integer NO_TARGET_CLK = NO_TARGET_US * CLK_PER_US;
    localparam integer DIST_MAX      = (1 << DIST_W) - 1;                // 255
    localparam integer ECHO_MAX_CLK  = (DIST_MAX * CLK_PER_CM > NO_TARGET_CLK) ?
                                        DIST_MAX * CLK_PER_CM : NO_TARGET_CLK;
    localparam integer CNT_W         = $clog2(ECHO_MAX_CLK + 1);         // 20 bits

    // ---------------- 2-FF synchronizer + edge detect ------
    // Reset values are 1 so that a trigger already high when reset is
    // released is not seen as a rising edge (it would be measured too short).
    reg [1:0] trig_sync;
    reg       trig_prev;

    always @(posedge clk) begin
        if (!rst_n) begin
            trig_sync <= 2'b11;
            trig_prev <= 1'b1;
        end else begin
            trig_sync <= {trig_sync[0], trig_in};
            trig_prev <= trig_sync[1];
        end
    end

    wire trig = trig_sync[1];
    wire rise = trig & ~trig_prev;
    wire fall = ~trig & trig_prev;

    // ---------------- state machine ------------------------
    localparam [1:0] S_IDLE = 2'd0,   // wait for a trigger
                     S_TRIG = 2'd1,   // trigger is high, measure its width
                     S_ECHO = 2'd2;   // echo_out is high

    reg [1:0]       state;
    reg [CNT_W-1:0] cnt;        // S_TRIG: trigger width, S_ECHO: echo time
    reg [CNT_W-1:0] echo_len;   // echo width in clocks, latched at the trigger

    // echo width for the current inputs (multiply by a constant)
    wire [CNT_W-1:0] hit_len  = tgt_dist * CLK_PER_CM;
    wire [CNT_W-1:0] next_len = hit ? hit_len : NO_TARGET_CLK;

    always @(posedge clk) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            cnt      <= {CNT_W{1'b0}};
            echo_len <= {CNT_W{1'b0}};
            echo_out <= 1'b0;
        end else begin
            case (state)

                S_IDLE: begin
                    echo_out <= 1'b0;
                    if (rise) begin
                        cnt   <= 1;                     // first high clock
                        state <= S_TRIG;
                    end
                end

                S_TRIG: begin
                    if (fall) begin
                        // trigger ended: long enough and something to send?
                        if (cnt >= TRIG_OK_CLK && next_len != 0) begin
                            echo_len <= next_len;       // latch hit + distance
                            echo_out <= 1'b1;
                            cnt      <= 1;
                            state    <= S_ECHO;
                        end else begin
                            state    <= S_IDLE;         // too short or no echo
                        end
                    end else if (cnt != TRIG_MIN_CLK) begin
                        cnt <= cnt + 1'b1;              // saturates at TRIG_MIN_CLK
                    end
                end

                S_ECHO: begin
                    // echo_out stays high for exactly echo_len clocks.
                    // Triggers are ignored here.
                    if (cnt == echo_len) begin
                        echo_out <= 1'b0;
                        state    <= S_IDLE;
                    end else begin
                        cnt <= cnt + 1'b1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
