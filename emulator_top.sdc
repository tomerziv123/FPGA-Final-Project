# 50 MHz board clock
create_clock -name clk_50 -period 20.000 [get_ports MAX10_CLK1_50]
derive_clock_uncertainty
# Switches, buttons, LEDs and 7-seg are asynchronous / slow: no timing paths
set_false_path -from [get_ports {SW[*] KEY[*]}]
set_false_path -to   [get_ports {LEDR[*] HEX0[*] HEX1[*] HEX2[*] HEX3[*] HEX4[*] HEX5[*]}]
