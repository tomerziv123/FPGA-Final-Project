// -----------------------------------------------------------------------------
// uart_test_tx.v
// Project 3783 - Ultrasonic sensor RADAR stimulus hardware emulator
// Board : DE10-Lite (MAX 10), clock 50 MHz
// Ver   : 0.1   Date: 16.12.2026
//
// TEMPORARY - part of the UART1 loopback test (Yigal's idea). Remove together
// with the loopback when the host PC talks to the board directly.
//
// Sends one byte from the slide switches to a UART (UART2 in emulator_top):
//   sw_byte (SW[7:0]) = the byte to send
//   sw_send (SW[8])   = every flip (up or down) sends one byte
//
// sw_send is a mechanical switch, so it is synchronized and debounced:
// a flip counts only after the switch is stable for DEBOUNCE_CLK clocks.
// The byte is taken from sw_byte at that moment.
//
// If the UART is still sending the previous byte, the new byte waits
// (one byte only: a second flip during the wait replaces it).
//
// UART handshake (same as status_tx): a new byte is started only when
// tx_busy and tx_done are both low.
// -----------------------------------------------------------------------------
module uart_test_tx #(
    parameter integer DEBOUNCE_CLK = 500_000     // 10 ms at 50 MHz
)(
    input  wire       clk,
    input  wire       rst_n,         // synchronous, active low
    input  wire [7:0] sw_byte,       // asynchronous (switches)
    input  wire       sw_send,       // asynchronous (switch)

    // UART application side (UART_top)
    output reg        tx_dv,         // one-clock pulse: send tx_byte
    output reg  [7:0] tx_byte,
    input  wire       tx_busy,
    input  wire       tx_done
);

    localparam integer DEB_W = $clog2(DEBOUNCE_CLK + 1);

    // ---------------- 2-FF synchronizers -------------------
    // (no reset: they only follow the switches)
    reg [1:0] send_sync;
    reg [7:0] byte_s1, byte_s2;

    always @(posedge clk) begin
        send_sync <= {send_sync[0], sw_send};
        byte_s1   <= sw_byte;
        byte_s2   <= byte_s1;
    end

    wire send_raw = send_sync[1];

    // ---------------- debounce + send ----------------------
    // send_stable : debounced switch position
    // deb_cnt     : how long send_raw is different from send_stable
    // pending     : a byte is waiting for the UART (pend_byte)
    reg             send_stable;
    reg [DEB_W-1:0] deb_cnt;
    reg             pending;
    reg [7:0]       pend_byte;

    wire uart_ready = !tx_busy && !tx_done;

    always @(posedge clk) begin
        if (!rst_n) begin
            send_stable <= send_raw;    // switch position at reset is not a flip
            deb_cnt     <= {DEB_W{1'b0}};
            pending     <= 1'b0;
            pend_byte   <= 8'd0;
            tx_dv       <= 1'b0;
            tx_byte     <= 8'd0;
        end else begin
            tx_dv <= 1'b0;

            // 1. start the waiting byte when the UART is free
            //    (!tx_dv: the UART needs one clock to raise tx_busy)
            if (pending && uart_ready && !tx_dv) begin
                tx_byte <= pend_byte;
                tx_dv   <= 1'b1;
                pending <= 1'b0;
            end

            // 2. debounce the send switch; a clean flip loads a new byte
            //    (written after step 1, so a new flip in the same clock wins)
            if (send_raw == send_stable)
                deb_cnt <= {DEB_W{1'b0}};
            else if (deb_cnt == DEBOUNCE_CLK - 1) begin
                deb_cnt     <= {DEB_W{1'b0}};
                send_stable <= send_raw;
                pend_byte   <= byte_s2;
                pending     <= 1'b1;
            end else
                deb_cnt <= deb_cnt + 1'b1;
        end
    end

endmodule
