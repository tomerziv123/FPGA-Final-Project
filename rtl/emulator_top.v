// -----------------------------------------------------------------------------
// emulator_top.v  -  TOP LEVEL
// Project 3783 - Ultrasonic sensor RADAR stimulus hardware emulator
// Board : DE10-Lite (MAX 10, 10M50DAF484C7G)
// Ver   : 0.9   Date: 16.12.2026
//
// Implemented : leds_ctrl, UART1 + UART2 (UART_top soft IP, rtl/uart/),
//               pwm2angle (rtl/pwm2angle.v, inside sensor_channel),
//               UART1 activity LEDs (pulse_stretch),
//               status_tx (rtl/status_tx.v): status messages to the host
//               echo_emulator (rtl/echo_emulator.v, inside sensor_channel)
//               UART1 loopback test (temporary, DEBUG_UART = 1):
//               uart_test_tx (rtl/uart_test_tx.v) -> UART2 TX -> UART1 RX,
//               UART1 TX -> UART2 RX
// Empty blocks: ctrl_regs, main_fsm, compare
//
// Current test path:
//   scan_pwm / track_pwm -> pwm2angle -> status_tx -> UART1 TX -> host PC
//   status_tx sends a 2-byte message [ID][angle] when an angle changes:
//   0xFF = scanner angle, 0xFE = tracker angle.
//
// Changes from 0.8:
//   - UART1 loopback test (Yigal's idea, TEMPORARY - remove when the host PC
//     talks to the board directly). UART2 is used as a "fake PC":
//       DEBUG_UART = 1 : UART1 RX <- UART2 TX (iRx_serial pin is ignored)
//       DEBUG_UART = 0 : UART1 RX <- iRx_serial pin (as before, default)
//     UART2 RX always listens to UART1 TX (o_Tx_Serial).
//   - uart_test_tx: SW[7:0] = byte, every flip of SW[8] sends it on UART2 TX.
//   - New parameters: DEBUG_UART (default 0), SW_DEBOUNCE (small in simulation).
//   - Tested by tb/uart_loopback_tb.v. tb/emulator_top_tb.v is not changed
//     (it uses the default DEBUG_UART = 0).
//
// Changes from 0.7:
//   - echo_emulator stub removed: the block is now rtl/echo_emulator.v (v0.1).
//     Ports unchanged, so sensor_channel is not changed.
//
// Changes from 0.6:
//   - status_tx added between the sensor channels and UART1 TX
//     (replaces the direct scan_angle -> UART1 connection).
//
// Changes from 0.5:
//   - uart_if stub removed; UART1 / UART2 are UART_top instances.
//     Wire names follow the soft IP ports (app_rx_data, app_tx_dv, ...).
//   - New ports: iRx_serial / o_Tx_Serial (UART1), scan_pwm (scanner PWM).
//   - New parameter: LED_HOLD (activity LED hold, small value in simulation).
//   - sensor_channel has a new output: angle_valid.
//   - LEDR[2] = UART1 TX activity, LEDR[3] = UART1 RX activity.
//
// Pins:
//   iRx_serial  PIN_V10  JP1 pin 1        o_Tx_Serial  PIN_W10  JP1 pin 2
//   scan_pwm    TBD (assign before programming the board)
//   Other radar board signals (track_pwm, Trigger, Echo): tied off,
//   pins TBD until the interface with group 1 is defined.
//   UART2: internal only for now (loopback test), no pins.
// -----------------------------------------------------------------------------
module emulator_top #(
	 parameter integer LED_HOLD    = 5_000_000,
    parameter integer DEBUG_UART  = 0,           // 1 = UART1 loopback test (temporary)
    parameter integer SW_DEBOUNCE = 500_000      // SW[8] debounce, 10 ms
)(
    input  wire       MAX10_CLK1_50,   // 50 MHz board clock
    input  wire [1:0] KEY,             // push buttons, active low (pressed = 0)
    input  wire [9:0] SW,              // slide switches (up = 1), SW[9] = reset
    output wire [9:0] LEDR,            // red LEDs, active high
    output wire [7:0] HEX0,            // 7-segment displays, active low
    output wire [7:0] HEX1,
    output wire [7:0] HEX2,
    output wire [7:0] HEX3,
    output wire [7:0] HEX4,
    output wire [7:0] HEX5,
	 input  wire       iRx_serial,      // UART1 RX, from host PC
    output wire       o_Tx_Serial,     // UART1 TX, to host PC
    input  wire       scan_pwm         // scanner servo PWM, from radar board
);

    // ---------------- design parameters -----------------
    localparam integer CLK_FREQ_HZ = 50_000_000;
    localparam integer BAUD        = 115_200;
    localparam integer ANGLE_W     = 8;    // angle  from 0 to 180 deg
    localparam integer DIST_W      = 8;    // distance of target from 10 to 100 cm
    localparam integer TWIDTH_W    = 8;    // target width in deg
    localparam integer RATE_W      = 8;    // target motion rate, how fast it's moving
	 localparam integer CLKS_PER_BIT = CLK_FREQ_HZ / BAUD;   // 434
    localparam integer PWM_MIN_US   = 1000;
    localparam integer PWM_MAX_US   = 2000;
    // UART data is always 1 byte (protocol)

    wire clk = MAX10_CLK1_50;

    // ---------------- reset synchronizer ----------------
    // Reset = slide switch SW[9] UP (both push buttons are used by leds_ctrl).
    // At power-up the design starts in reset for two clocks.
    reg [1:0] rst_sync = 2'b00;
    always @(posedge clk)
        rst_sync <= {rst_sync[0], ~SW[9]};
    wire rst_n = rst_sync[1];

    // ---------------- external signals (TBD pins) -------
    wire uart2_iRx_serial   = o_Tx_Serial;   // loopback test: UART2 listens to UART1 TX
    wire scan_trig  			 = 1'b0;   // TODO: from radar board
    wire track_pwm  			 = 1'b0;   // TODO: from radar board
    wire track_trig 			 = 1'b0;   // TODO: from radar board
    wire uart2_o_Tx_Serial, scan_echo, track_echo;

    // ---------------- UART1 (host PC) -------------------
    wire [7:0] uart1_app_rx_data;
    wire       uart1_app_rx_valid;
    wire       uart1_app_tx_dv;
    wire [7:0] uart1_app_tx_byte;
    wire       uart1_app_tx_busy, uart1_app_tx_done;

    // loopback test: UART1 RX comes from UART2 TX instead of the PC pin
    wire uart1_rx_in = (DEBUG_UART != 0) ? uart2_o_Tx_Serial : iRx_serial;

    UART_top #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_uart1 (
        .clk(clk), .iRx_serial(uart1_rx_in), .o_Tx_Serial(o_Tx_Serial),
        .app_rx_valid(uart1_app_rx_valid), .app_rx_data(uart1_app_rx_data),
        .app_tx_dv(uart1_app_tx_dv),       .app_tx_byte(uart1_app_tx_byte),
        .app_tx_busy(uart1_app_tx_busy),   .app_tx_done(uart1_app_tx_done)
    );

    // ---------------- UART2 ------------------------------
    // Now: "fake PC" for the UART1 loopback test (TEMPORARY).
    // Later (TBD with Yigal): debug link to group 1, or removed.
    wire [7:0] uart2_app_rx_data;
    wire       uart2_app_rx_valid, uart2_app_tx_busy, uart2_app_tx_done;
    wire       uart2_app_tx_dv;
    wire [7:0] uart2_app_tx_byte;

    // SW[7:0] = byte to send, every flip of SW[8] sends it on UART2 TX
    uart_test_tx #(.DEBOUNCE_CLK(SW_DEBOUNCE)) u_uart_test_tx (
        .clk(clk), .rst_n(rst_n),
        .sw_byte(SW[7:0]), .sw_send(SW[8]),
        .tx_dv(uart2_app_tx_dv),     .tx_byte(uart2_app_tx_byte),
        .tx_busy(uart2_app_tx_busy), .tx_done(uart2_app_tx_done)
    );

    UART_top #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_uart2 (
        .clk(clk), .iRx_serial(uart2_iRx_serial), .o_Tx_Serial(uart2_o_Tx_Serial),
        .app_rx_valid(uart2_app_rx_valid), .app_rx_data(uart2_app_rx_data),
        .app_tx_dv(uart2_app_tx_dv), .app_tx_byte(uart2_app_tx_byte),
        .app_tx_busy(uart2_app_tx_busy),   .app_tx_done(uart2_app_tx_done)
    );

    // ---------------- Control registers -----------------
    wire [ANGLE_W-1:0]  tgt_angle;
    wire [DIST_W-1:0]   tgt_dist;
    wire [TWIDTH_W-1:0] tgt_width;
    wire [RATE_W-1:0]   tgt_rate;
    wire                scen_start;

    ctrl_regs #(
        .ANGLE_W(ANGLE_W), .DIST_W(DIST_W),
        .TWIDTH_W(TWIDTH_W), .RATE_W(RATE_W)
    ) u_ctrl_regs (
        .clk(clk), .rst_n(rst_n), .rx_data(uart1_app_rx_data), .rx_valid(uart1_app_rx_valid),
        .tgt_angle(tgt_angle), .tgt_dist(tgt_dist), .tgt_width(tgt_width),
        .tgt_rate(tgt_rate), .scen_start(scen_start)
    );

    // ---------------- Main FSM --------------------------
    wire [ANGLE_W-1:0]  cur_angle;
    wire [DIST_W-1:0]   cur_dist;
    wire [TWIDTH_W-1:0] cur_width;
    wire                running;

    main_fsm #(
        .ANGLE_W(ANGLE_W), .DIST_W(DIST_W),
        .TWIDTH_W(TWIDTH_W), .RATE_W(RATE_W)
    ) u_main_fsm (
        .clk(clk), .rst_n(rst_n), .scen_start(scen_start),
        .tgt_angle(tgt_angle), .tgt_dist(tgt_dist),
        .tgt_width(tgt_width), .tgt_rate(tgt_rate),
        .cur_angle(cur_angle), .cur_dist(cur_dist),
        .cur_width(cur_width), .running(running)
    );

    // ---------------- Sensor channels -------------------
    wire [ANGLE_W-1:0] scan_angle, track_angle;
    wire               scan_hit, track_hit;
	 wire scan_angle_valid, track_angle_valid;

    sensor_channel #(
        .ANGLE_W(ANGLE_W), .DIST_W(DIST_W), .TWIDTH_W(TWIDTH_W), .CLK_FREQ_HZ(CLK_FREQ_HZ), .PWM_MIN_US(PWM_MIN_US), .PWM_MAX_US(PWM_MAX_US)
    ) u_scanner_ch (
        .clk(clk), .rst_n(rst_n),
        .pwm_in(scan_pwm), .trig_in(scan_trig), .echo_out(scan_echo),
        .tgt_angle(cur_angle), .tgt_dist(cur_dist), .tgt_width(cur_width),
        .sensor_angle(scan_angle), .angle_valid(scan_angle_valid), .hit(scan_hit)
    );

    sensor_channel #(
        .ANGLE_W(ANGLE_W), .DIST_W(DIST_W), .TWIDTH_W(TWIDTH_W), .CLK_FREQ_HZ(CLK_FREQ_HZ), .PWM_MIN_US(PWM_MIN_US), .PWM_MAX_US(PWM_MAX_US)
    ) u_tracker_ch (
        .clk(clk), .rst_n(rst_n),
        .pwm_in(track_pwm), .trig_in(track_trig), .echo_out(track_echo),
        .tgt_angle(cur_angle), .tgt_dist(cur_dist), .tgt_width(cur_width),
        .sensor_angle(track_angle), .angle_valid(track_angle_valid), .hit(track_hit)
    );

    // ---------------- Status messages to the host (UART1 TX) ---------
    status_tx #(.ANGLE_W(ANGLE_W)) u_status_tx (
        .clk(clk), .rst_n(rst_n),
        .scan_angle(scan_angle),   .scan_angle_valid(scan_angle_valid),
        .track_angle(track_angle), .track_angle_valid(track_angle_valid),
        .tx_dv(uart1_app_tx_dv),   .tx_byte(uart1_app_tx_byte),
        .tx_busy(uart1_app_tx_busy), .tx_done(uart1_app_tx_done)
    );
	 
    // ---------------- LEDs control ----------------------
    // LED1 (LEDR[0]) is ON while button KEY[0] is pressed.
    // LED2 (LEDR[1]) starts / stops blinking on each press of button KEY[1].
    // KEY is active low, so it is inverted here: btn = 1 means pressed.
    
	 wire led1, led2;
	 wire uart1_tx_led, uart1_rx_led;
    pulse_stretch #(.HOLD(LED_HOLD)) u_tx_act (.clk(clk), .in(uart1_app_tx_busy),  .out(uart1_tx_led));
    pulse_stretch #(.HOLD(LED_HOLD)) u_rx_act (.clk(clk), .in(uart1_app_rx_valid), .out(uart1_rx_led));
	 
	 assign LEDR[2]   = uart1_tx_led;
    assign LEDR[3]   = uart1_rx_led;
    assign LEDR[9:4] = 6'b0;
	 
    leds_ctrl #(
        .HALF_PERIOD_CYCLES(CLK_FREQ_HZ)   // 1 s (open question: 1 s or 0.5 s)
    ) u_leds_ctrl (
        .clk(clk), .rst_n(rst_n),
        .btn1(~KEY[0]), .btn2(~KEY[1]),
        .led1(led1), .led2(led2)
    );

    assign LEDR[0]   = led1;
    assign LEDR[1]   = led2;

    // ---------------- 7-segment: off (reserved for status)
    assign HEX0 = 8'hFF;
    assign HEX1 = 8'hFF;
    assign HEX2 = 8'hFF;
    assign HEX3 = 8'hFF;
    assign HEX4 = 8'hFF;
    assign HEX5 = 8'hFF;

endmodule


// =============================================================================
// EMPTY BLOCKS (stubs) - move each to its own file in rtl/ when implemented
// =============================================================================



module ctrl_regs #(
    parameter integer ANGLE_W = 8, DIST_W = 8, TWIDTH_W = 8, RATE_W = 8
)(
    input  wire                clk, rst_n,
    input  wire [7:0]          rx_data,
    input  wire                rx_valid,
    output wire [ANGLE_W-1:0]  tgt_angle,
    output wire [DIST_W-1:0]   tgt_dist,
    output wire [TWIDTH_W-1:0] tgt_width,
    output wire [RATE_W-1:0]   tgt_rate,
    output wire                scen_start
);
    assign tgt_angle = 0;  assign tgt_dist = 0;
    assign tgt_width = 0;  assign tgt_rate = 0;
    assign scen_start = 1'b0;
endmodule

module main_fsm #(
    parameter integer ANGLE_W = 8, DIST_W = 8, TWIDTH_W = 8, RATE_W = 8
)(
    input  wire                clk, rst_n, scen_start,
    input  wire [ANGLE_W-1:0]  tgt_angle,
    input  wire [DIST_W-1:0]   tgt_dist,
    input  wire [TWIDTH_W-1:0] tgt_width,
    input  wire [RATE_W-1:0]   tgt_rate,
    output wire [ANGLE_W-1:0]  cur_angle,
    output wire [DIST_W-1:0]   cur_dist,
    output wire [TWIDTH_W-1:0] cur_width,
    output wire                running
);
    assign cur_angle = 0;  assign cur_dist = 0;
    assign cur_width = 0;  assign running = 1'b0;
endmodule

module sensor_channel #(
    parameter integer ANGLE_W = 8, DIST_W = 8, TWIDTH_W = 8,
	 parameter integer CLK_FREQ_HZ = 50_000_000,
    parameter integer PWM_MIN_US  = 1000,
    parameter integer PWM_MAX_US  = 2000
)(
    input  wire                clk, rst_n,
    input  wire                pwm_in, trig_in,
    output wire                echo_out,
    input  wire [ANGLE_W-1:0]  tgt_angle,
    input  wire [DIST_W-1:0]   tgt_dist,
    input  wire [TWIDTH_W-1:0] tgt_width,
    output wire [ANGLE_W-1:0]  sensor_angle,
	 output wire                angle_valid,
    output wire                hit
);

    pwm2angle #(.ANGLE_W(ANGLE_W), .CLK_FREQ_HZ(CLK_FREQ_HZ),
        .PULSE_MIN_US(PWM_MIN_US), .PULSE_MAX_US(PWM_MAX_US)) u_pwm2angle (
        .clk(clk), .rst_n(rst_n), .pwm_in(pwm_in),
        .angle(sensor_angle), .angle_valid(angle_valid)
    );

    compare #(.ANGLE_W(ANGLE_W), .TWIDTH_W(TWIDTH_W)) u_compare (
        .clk(clk), .rst_n(rst_n), .sensor_angle(sensor_angle),
        .tgt_angle(tgt_angle), .tgt_width(tgt_width), .hit(hit)
    );

    echo_emulator #(.DIST_W(DIST_W)) u_echo_emulator (
        .clk(clk), .rst_n(rst_n), .trig_in(trig_in), .hit(hit),
        .tgt_dist(tgt_dist), .echo_out(echo_out)
    );
endmodule


module compare #(
    parameter integer ANGLE_W = 8, TWIDTH_W = 8
)(
    input  wire                clk, rst_n,
    input  wire [ANGLE_W-1:0]  sensor_angle, tgt_angle,
    input  wire [TWIDTH_W-1:0] tgt_width,
    output wire                hit
);
    assign hit = 1'b0;
endmodule
