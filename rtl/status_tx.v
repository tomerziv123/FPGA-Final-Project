// -----------------------------------------------------------------------------
// status_tx.v
// Project 3783 - Ultrasonic sensor RADAR stimulus hardware emulator
// Board : DE10-Lite (MAX 10), clock 50 MHz
// Ver   : 0.1   Date: 03.12.2026
//
// Sends status messages from the FPGA to the host PC over UART1 TX.
// Every message is 2 bytes:  [ID] [DATA]
//   ID_SCAN  (0xFF) -> DATA = scanner servo angle (0..180)
//   ID_TRACK (0xFE) -> DATA = tracker servo angle (0..180)
// An angle is always <= 180, so the ID values never appear as data.
// The host can always find the start of a message, even if it starts
// listening in the middle of one.
//
// A message is sent only when the angle changes (the servo holds each angle
// for several PWM periods, so most measurements repeat the last value).
// After reset, the first measured angle of each channel is always sent.
//
// If an angle changes again before it was sent, only the newest value is
// sent. If both channels have a new value, the scanner is sent first.
//
// UART handshake: a new byte is started only when app_tx_busy and
// app_tx_done are both low (the UART ignores app_tx_dv while it finishes
// a frame, even if busy is already low).
//
// Later: more sources (distance, hit, ...) are added here with new IDs.
// -----------------------------------------------------------------------------
module status_tx #(
    parameter integer ANGLE_W  = 8,
    parameter [7:0]   ID_SCAN  = 8'hFF,
    parameter [7:0]   ID_TRACK = 8'hFE
)(
    input  wire               clk,
    input  wire               rst_n,            // synchronous, active low

    // sources
    input  wire [ANGLE_W-1:0] scan_angle,
    input  wire               scan_angle_valid, // one-clock pulse per measurement
    input  wire [ANGLE_W-1:0] track_angle,
    input  wire               track_angle_valid,

    // UART1 TX (UART_top application side)
    output reg                tx_dv,            // one-clock pulse: send tx_byte
    output reg  [7:0]         tx_byte,
    input  wire               tx_busy,
    input  wire               tx_done
);

    // ---------------- latest value of each channel ----------------
    // cur  : last measured angle
    // last : last angle that was sent to the host
    // have : 1 after the first measurement (so the reset value is never sent)
    // 8'hFF is not a valid angle, so after reset last never equals cur.
    reg [ANGLE_W-1:0] scan_cur,  scan_last;
    reg [ANGLE_W-1:0] track_cur, track_last;
    reg               scan_have, track_have;

    wire scan_pend  = scan_have  && (scan_cur  != scan_last);
    wire track_pend = track_have && (track_cur != track_last);

    // ---------------- message state machine ----------------
    localparam [2:0] S_IDLE      = 3'd0,
                     S_SEND_ID   = 3'd1,
                     S_WAIT_ID   = 3'd2,
                     S_SEND_DATA = 3'd3,
                     S_WAIT_DATA = 3'd4;

    reg [2:0] state;
    reg [7:0] msg_id;
    reg [7:0] msg_data;

    wire uart_ready = !tx_busy && !tx_done;

    always @(posedge clk) begin
        if (!rst_n) begin
            scan_cur   <= {ANGLE_W{1'b0}};
            scan_last  <= {ANGLE_W{1'b1}};
            scan_have  <= 1'b0;
            track_cur  <= {ANGLE_W{1'b0}};
            track_last <= {ANGLE_W{1'b1}};
            track_have <= 1'b0;
            state      <= S_IDLE;
            msg_id     <= 8'd0;
            msg_data   <= 8'd0;
            tx_dv      <= 1'b0;
            tx_byte    <= 8'd0;
        end else begin
            tx_dv <= 1'b0;

            // store new measurements
            if (scan_angle_valid) begin
                scan_cur  <= scan_angle;
                scan_have <= 1'b1;
            end
            if (track_angle_valid) begin
                track_cur  <= track_angle;
                track_have <= 1'b1;
            end

            case (state)
                // choose a message (scanner first)
                S_IDLE: begin
                    if (scan_pend) begin
                        msg_id    <= ID_SCAN;
                        msg_data  <= scan_cur;
                        scan_last <= scan_cur;
                        state     <= S_SEND_ID;
                    end else if (track_pend) begin
                        msg_id     <= ID_TRACK;
                        msg_data   <= track_cur;
                        track_last <= track_cur;
                        state      <= S_SEND_ID;
                    end
                end

                // byte 1: ID
                S_SEND_ID: begin
                    if (uart_ready) begin
                        tx_byte <= msg_id;
                        tx_dv   <= 1'b1;
                        state   <= S_WAIT_ID;
                    end
                end

                // wait until the UART has started the frame
                S_WAIT_ID: begin
                    if (tx_busy)
                        state <= S_SEND_DATA;
                end

                // byte 2: DATA
                S_SEND_DATA: begin
                    if (uart_ready) begin
                        tx_byte <= msg_data;
                        tx_dv   <= 1'b1;
                        state   <= S_WAIT_DATA;
                    end
                end

                S_WAIT_DATA: begin
                    if (tx_busy)
                        state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
