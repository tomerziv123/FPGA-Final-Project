// -----------------------------------------------------------------------------
// leds_ctrl.v
// Project 3783 - Ultrasonic sensor RADAR stimulus hardware emulator
// Board : DE10-Lite (MAX 10), clock 50 MHz
// Ver   : 0.4   Date: 20.11.2026
//
// Function (board check, per advisor's request):
//   led1 : ON while btn1 is pressed, OFF when it is released.
//   led2 : each press of btn2 toggles the blinking:
//          1st press -> led2 starts blinking
//          2nd press -> led2 stops (stays OFF), and so on.
//          Releasing btn2 does nothing.
//   Blink rate: led2 toggles every HALF_PERIOD_CYCLES clocks.
//
// Inputs are active high (1 = pressed). The DE10-Lite push buttons (KEY)
// are active low, so they are inverted in the top level.
//
// OPEN QUESTIONS:
//   - Is a debounce needed? (not implemented in this version)
// -----------------------------------------------------------------------------
module leds_ctrl #(
    parameter integer HALF_PERIOD_CYCLES = 50_000_000   // 1 s @ 50 MHz
)(
    input  wire clk,
    input  wire rst_n,      // synchronous, active low
    input  wire btn1,       // asynchronous button input, 1 = pressed
    input  wire btn2,       // asynchronous button input, 1 = pressed
    output wire led1,
    output reg  led2
);

    // counter width derived from the parameter (26 bits for 50,000,000)
    localparam integer CNT_W = (HALF_PERIOD_CYCLES > 1) ? $clog2(HALF_PERIOD_CYCLES) : 1;

    // ---------------- 2-FF synchronizers ----------------
    // The buttons are asynchronous to clk, so each one passes through
    // two flip-flops before it is used by the logic.
    reg [1:0] btn1_sync;
    reg [1:0] btn2_sync;

    always @(posedge clk) begin
        if (!rst_n) begin
            btn1_sync <= 2'b00;
            btn2_sync <= 2'b00;
        end else begin
            btn1_sync <= {btn1_sync[0], btn1};
            btn2_sync <= {btn2_sync[0], btn2};
        end
    end

    // ---------------- LED1: ON while btn1 is pressed ----
    assign led1 = btn1_sync[1];

    // ---------------- btn2 press detection --------------
    // btn2_prev holds the value of btn2 from the previous clock.
    // btn2_press is a one-clock pulse at the moment btn2 is pressed (0 -> 1).
    reg btn2_prev;

    always @(posedge clk) begin
        if (!rst_n)
            btn2_prev <= 1'b0;
        else
            btn2_prev <= btn2_sync[1];
    end

    wire btn2_press = btn2_sync[1] & ~btn2_prev;

    // ---------------- LED2: blink on / off --------------
    reg             blink_en;   // 1 = blinking is active
    reg [CNT_W-1:0] blink_cnt;

    always @(posedge clk) begin
        if (!rst_n) begin
            blink_en  <= 1'b0;
            blink_cnt <= {CNT_W{1'b0}};
            led2      <= 1'b0;
        end else begin
            // every press of btn2 starts or stops the blinking
            if (btn2_press)
                blink_en <= ~blink_en;

            if (!blink_en) begin
                // blinking stopped: LED OFF, counter ready for next start
                blink_cnt <= {CNT_W{1'b0}};
                led2      <= 1'b0;
            end else if (blink_cnt == HALF_PERIOD_CYCLES - 1) begin
                blink_cnt <= {CNT_W{1'b0}};
                led2      <= ~led2;         // toggle every half period
            end else begin
                blink_cnt <= blink_cnt + 1'b1;
            end
        end
    end

endmodule