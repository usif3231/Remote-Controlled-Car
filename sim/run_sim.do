# ModelSim TCL script for CSEN 605 Controlled Remote Car
# Usage in ModelSim GUI:
#   cd C:/Users/dell/OneDrive/Desktop/DSD/sim
#   do run_sim.do

vlib work
vmap work work

# Compile VHDL design files in dependency order
vcom -2008 ../vhdl/car_pkg.vhd
vcom -2008 ../vhdl/input_synchronizer.vhd
vcom -2008 ../vhdl/command_decoder.vhd
vcom -2008 ../vhdl/car_controller_fsm.vhd
vcom -2008 ../vhdl/motor_driver.vhd
vcom -2008 ../vhdl/warning_generator.vhd
vcom -2008 ../vhdl/seven_seg_driver.vhd
vcom -2008 ../vhdl/remote_car_top.vhd
vcom -2008 tb_remote_car.vhd

# Load simulation
vsim -voptargs="+acc" work.tb_remote_car

# Add nicely grouped waveforms (for GUI mode)
if {[batch_mode] == 0} {
    add wave -divider "Clock & Controls"
    add wave /tb_remote_car/clk
    add wave /tb_remote_car/key
    add wave -radix binary /tb_remote_car/sw
    add wave -radix binary /tb_remote_car/esp32_cmd

    add wave -divider "IR Obstacle Sensors (Active-LOW)"
    add wave -radix binary /tb_remote_car/ir_sensors_n

    add wave -divider "Internal FSM & Decoded Signals"
    add wave /tb_remote_car/dut/current_state
    add wave /tb_remote_car/dut/req_cmd
    add wave /tb_remote_car/dut/safe_cmd
    add wave /tb_remote_car/dut/obs_blocked
    add wave /tb_remote_car/dut/police_active
    add wave /tb_remote_car/dut/conflict_flag

    add wave -divider "Motor Outputs (IN4..IN1)"
    add wave -radix binary /tb_remote_car/motor_in

    add wave -divider "Warning Lights & Buzzer"
    add wave /tb_remote_car/led_red
    add wave /tb_remote_car/led_blue
    add wave /tb_remote_car/led_yel
    add wave /tb_remote_car/buzzer

    add wave -divider "DE10-Lite HEX5..HEX0 & LEDR"
    add wave -radix hex /tb_remote_car/hex5
    add wave -radix hex /tb_remote_car/hex4
    add wave -radix hex /tb_remote_car/hex3
    add wave -radix hex /tb_remote_car/hex2
    add wave -radix hex /tb_remote_car/hex1
    add wave -radix hex /tb_remote_car/hex0
    add wave -radix binary /tb_remote_car/ledr
}

# Run until testbench completes
run -all

if {[batch_mode] == 0} {
    wave zoom full
}
