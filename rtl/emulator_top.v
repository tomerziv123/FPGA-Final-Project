// -----------------------------------------------------------------------------
// emulator_top.v  -  TOP LEVEL
// Project 3783 - Ultrasonic sensor RADAR stimulus hardware emulator
// Board : DE10-Lite (MAX 10, 10M50DAF484C7G)
// Ver   : 0.5   Date: 20.11.2026
//
// Implemented : leds_ctrl
// Empty blocks: uart_if (UART1, UART2), ctrl_regs, main_fsm,
//               sensor_channel x2 (scanner, tracker) =
//               pwm2angle + compare + echo_emulator
// NOTE: interface pins to the radar board (PWM / Trigger / Echo) and UART
//       pins are not assigned yet - tied off until the interface is defined.
// -----------------------------------------------------------------------------
module emulator_top (
    input  wire       MAX10_CLK1_50,   // 50 MHz board clock
    input  wire [1:0] KEY,             // push buttons, active low (pressed = 0)
    input  wire [9:0] SW,              // slide switches (up = 1), SW[9] = reset
    output wire [9:0] LEDR,            // red LEDs, active high
    output wire [7:0] HEX0,            // 7-segment displays, active low
    output wire [7:0] HEX1,
    output wire [7:0] HEX2,
    output wire [7:0] HEX3,
    output wire [7:0] HEX4,
    output wire [7:0] HEX5
);

    // ---------------- design parameters -----------------
    localparam integer CLK_FREQ_HZ = 50_000_000;
    localparam integer BAUD        = 115_200;
    localparam integer ANGLE_W     = 8;    // angle  from 0 to 180 deg
    localparam integer DIST_W      = 8;    // distance of target from 10 to 100 cm
    localparam integer TWIDTH_W    = 8;    // target width in deg
    localparam integer RATE_W      = 8;    // target motion rate, how fast it's moving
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
    wire uart1_rx   = 1'b1;   // TODO: host PC UART pin
    wire uart2_rx   = 1'b1;   // TODO
    wire scan_pwm   = 1'b0;   // TODO: from radar board
    wire scan_trig  = 1'b0;   // TODO: from radar board
    wire track_pwm  = 1'b0;   // TODO: from radar board
    wire track_trig = 1'b0;   // TODO: from radar board
    wire uart1_tx, uart2_tx, scan_echo, track_echo;

    // ---------------- UART1 (host PC) -------------------
    wire [7:0] rx_data;
    wire       rx_valid, tx_busy1;

    uart_if #(
        .CLK_FREQ_HZ(CLK_FREQ_HZ), .BAUD(BAUD)
    ) u_uart1 (
        .clk(clk), .rst_n(rst_n), .rx(uart1_rx), .tx(uart1_tx),
        .rx_data(rx_data), .rx_valid(rx_valid),
        .tx_data(8'd0), .tx_start(1'b0), .tx_busy(tx_busy1)
    );

    // ---------------- UART2 (external) ------------------
    wire [7:0] rx2_data;
    wire       rx2_valid, tx_busy2;

    uart_if #(
        .CLK_FREQ_HZ(CLK_FREQ_HZ), .BAUD(BAUD)
    ) u_uart2 (
        .clk(clk), .rst_n(rst_n), .rx(uart2_rx), .tx(uart2_tx),
        .rx_data(rx2_data), .rx_valid(rx2_valid),
        .tx_data(8'd0), .tx_start(1'b0), .tx_busy(tx_busy2)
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
        .clk(clk), .rst_n(rst_n), .rx_data(rx_data), .rx_valid(rx_valid),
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

    sensor_channel #(
        .ANGLE_W(ANGLE_W), .DIST_W(DIST_W), .TWIDTH_W(TWIDTH_W)
    ) u_scanner_ch (
        .clk(clk), .rst_n(rst_n),
        .pwm_in(scan_pwm), .trig_in(scan_trig), .echo_out(scan_echo),
        .tgt_angle(cur_angle), .tgt_dist(cur_dist), .tgt_width(cur_width),
        .sensor_angle(scan_angle), .hit(scan_hit)
    );

    sensor_channel #(
        .ANGLE_W(ANGLE_W), .DIST_W(DIST_W), .TWIDTH_W(TWIDTH_W)
    ) u_tracker_ch (
        .clk(clk), .rst_n(rst_n),
        .pwm_in(track_pwm), .trig_in(track_trig), .echo_out(track_echo),
        .tgt_angle(cur_angle), .tgt_dist(cur_dist), .tgt_width(cur_width),
        .sensor_angle(track_angle), .hit(track_hit)
    );

    // ---------------- LEDs control ----------------------
    // LED1 (LEDR[0]) is ON while button KEY[0] is pressed.
    // LED2 (LEDR[1]) starts / stops blinking on each press of button KEY[1].
    // KEY is active low, so it is inverted here: btn = 1 means pressed.
    wire led1, led2;

    leds_ctrl #(
        .HALF_PERIOD_CYCLES(CLK_FREQ_HZ)   // 1 s 
    ) u_leds_ctrl (
        .clk(clk), .rst_n(rst_n),
        .btn1(~KEY[0]), .btn2(~KEY[1]),
        .led1(led1), .led2(led2)
    );

    assign LEDR[0]   = led1;
    assign LEDR[1]   = led2;
    assign LEDR[9:2] = 8'b0;        // reserved for status (target / lock)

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

module uart_if #(
    parameter integer CLK_FREQ_HZ = 50_000_000,
    parameter integer BAUD        = 115_200
)(
    input  wire       clk, rst_n,
    input  wire       rx,
    output wire       tx,
    output wire [7:0] rx_data,
    output wire       rx_valid,
    input  wire [7:0] tx_data,
    input  wire       tx_start,
    output wire       tx_busy
);
    assign tx = 1'b1;  assign rx_data = 8'd0;
    assign rx_valid = 1'b0;  assign tx_busy = 1'b0;
endmodule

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
    parameter integer ANGLE_W = 8, DIST_W = 8, TWIDTH_W = 8
)(
    input  wire                clk, rst_n,
    input  wire                pwm_in, trig_in,
    output wire                echo_out,
    input  wire [ANGLE_W-1:0]  tgt_angle,
    input  wire [DIST_W-1:0]   tgt_dist,
    input  wire [TWIDTH_W-1:0] tgt_width,
    output wire [ANGLE_W-1:0]  sensor_angle,
    output wire                hit
);
    wire angle_valid;

    pwm2angle #(.ANGLE_W(ANGLE_W)) u_pwm2angle (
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

module pwm2angle #(
    parameter integer ANGLE_W = 8
)(
    input  wire               clk, rst_n, pwm_in,
    output wire [ANGLE_W-1:0] angle,
    output wire               angle_valid
);
    assign angle = 0;  assign angle_valid = 1'b0;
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

module echo_emulator #(
    parameter integer DIST_W = 8
)(
    input  wire              clk, rst_n, trig_in, hit,
    input  wire [DIST_W-1:0] tgt_dist,
    output wire              echo_out
);
    assign echo_out = 1'b0;
endmodule