// UART soft IP: 8N1 receiver and transmitter with a simple application interface.
// No board resources, no test logic. See examples/ for a DE10-Lite demo.
//
// Serial side:  iRx_serial (in), o_Tx_Serial (out)
// App side:
//   app_rx_valid / app_rx_data[7:0] : one-clock pulse for each received byte
//   app_tx_dv / app_tx_byte[7:0]    : pulse app_tx_dv for one clock to send app_tx_byte;
//                                     only when app_tx_busy is low
//   app_tx_busy                     : high while a frame is being sent
//   app_tx_done                     : short pulse (about 2 clocks) when a frame has finished
//
// CLKS_PER_BIT = clk frequency / baud rate  (50 MHz / 115200 = 434).
// The bit counters size themselves from CLKS_PER_BIT, so any value works (5208 = 9600 baud).
// There is no reset: both blocks start in idle at power-up.

module UART_top #(
    parameter CLKS_PER_BIT = 434
)(
    input         clk,
    input         iRx_serial,
    output        o_Tx_Serial,

    output        app_rx_valid,
    output [7:0]  app_rx_data,
    input         app_tx_dv,
    input  [7:0]  app_tx_byte,
    output        app_tx_busy,
    output        app_tx_done
);

uart_rx #(.CLKS_PER_BIT_param(CLKS_PER_BIT)) rx (
    .i_Clock     (clk),
    .i_Rx_Serial (iRx_serial),
    .o_Rx_DV     (app_rx_valid),
    .o_Rx_Byte   (app_rx_data)
);

uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) tx (
    .i_Clock     (clk),
    .i_Tx_DV     (app_tx_dv),
    .i_Tx_Byte   (app_tx_byte),
    .o_Tx_Active (app_tx_busy),
    .o_Tx_Serial (o_Tx_Serial),
    .o_Tx_Done   (app_tx_done)
);

endmodule
