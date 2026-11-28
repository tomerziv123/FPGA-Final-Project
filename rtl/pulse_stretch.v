// Makes short pulses visible on an LED: output stays high for HOLD clocks after
// the last time the input was high. 5,000,000 clocks = 100 ms at 50 MHz.

module pulse_stretch #(
    parameter HOLD = 5000000
)(
    input  clk,
    input  in,
    output out
);

reg [22:0] cnt = 23'd0;

always @(posedge clk) begin
    if (in)
        cnt <= HOLD;
    else if (cnt != 0)
        cnt <= cnt - 23'd1;
end

assign out = (cnt != 0);

endmodule
