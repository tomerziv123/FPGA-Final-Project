# FPGA-Final-Project
Ultrasonic sensor RADAR stimulus hardware emulator (project 3783), DE10-Lite (MAX 10).

## Folders
- `rtl/` - Verilog design files (top level: `emulator_top.v`)
- `tb/` - testbenches (`*_tb.v`, each one prints "Test passed")
- `diagram/` - block diagram (draw.io + PNG)
- `emulator_top.qpf / .qsf / .sdc` - Quartus project

## RTL blocks
| File | Description |
|---|---|
| `emulator_top.v` | Top level |
| `leds_ctrl.v` | LEDs display (board check, KEY0/KEY1) |
| `pwm2angle.v` | Servo PWM (1000-2000 us) to angle (0-180) |
| `status_tx.v` | Status messages to host: [FF][scan angle], [FE][track angle] |
| `pulse_stretch.v` | UART activity LEDs |
| `UART_top.v`, `uart_rx.v`, `uart_tx.v` | UART soft IP (supplied), 115200 8N1 |
