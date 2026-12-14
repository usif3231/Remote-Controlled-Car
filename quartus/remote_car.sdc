# Timing Constraints for Terasic DE10-Lite (50 MHz Onboard Clock)
create_clock -name MAX10_CLK1_50 -period 20.000 [get_ports {MAX10_CLK1_50}]

derive_pll_clocks
derive_clock_uncertainty

# Asynchronous external inputs (switches, pushbuttons, IR sensors, ESP32 GPIO)
set_false_path -from [get_ports {KEY[*] SW[*] IR_SENSORS_N[*] ESP32_CMD[*]}]

# Asynchronous external outputs (LEDs, 7-segment displays, L298N motor driver, buzzer)
set_false_path -to [get_ports {LEDR[*] HEX0[*] HEX1[*] HEX2[*] HEX3[*] HEX4[*] HEX5[*] MOTOR_IN[*] LED_RED_OUT LED_BLUE_OUT LED_YEL_OUT BUZZER_OUT}]
