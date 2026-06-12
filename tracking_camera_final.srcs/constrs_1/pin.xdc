# ------------------------------------------------------------------------------
# File: pin.xdc
# Description: Pin constraints for ALINX AX7010 Development Board
# ------------------------------------------------------------------------------

#-----AX7010 (FPGA)-----
#On-Board Oscillator
set_property PACKAGE_PIN U18 [get_ports clk50]
set_property IOSTANDARD LVCMOS33 [get_ports clk50]
#PL KEY1 Button
set_property PACKAGE_PIN N15 [get_ports reset]
set_property IOSTANDARD LVCMOS33 [get_ports reset]
set_property PULLTYPE PULLUP [get_ports reset]
#PL KEY2 Button
set_property PACKAGE_PIN R17 [get_ports switch_mode]
set_property IOSTANDARD LVCMOS33 [get_ports switch_mode]
set_property PULLTYPE PULLUP [get_ports switch_mode]

# Gyro Calibration Complete LED (PL LED1)
set_property PACKAGE_PIN M14 [get_ports pl_led1]
set_property IOSTANDARD LVCMOS33 [get_ports pl_led1]

# Tracking Or Manual Status led
set_property PACKAGE_PIN J16 [get_ports pl_led2]
set_property IOSTANDARD LVCMOS33 [get_ports pl_led2]

#-----icm20948-----
#pin35, J11
set_property PACKAGE_PIN J14 [get_ports icm_sda]
set_property IOSTANDARD LVCMOS33 [get_ports icm_sda]
#pin33, J11
set_property PACKAGE_PIN G15 [get_ports icm_scl]
set_property IOSTANDARD LVCMOS33 [get_ports icm_scl]

#-----ads1115-----
#pin36, J11
set_property PACKAGE_PIN A20 [get_ports ads_sda]
set_property IOSTANDARD LVCMOS33 [get_ports ads_sda]
#pin34, J11
set_property PACKAGE_PIN B20 [get_ports ads_scl]
set_property IOSTANDARD LVCMOS33 [get_ports ads_scl]

# uart pin36, j10 (gnd at pin37)
set_property PACKAGE_PIN B19 [get_ports uart_rx_pin]
set_property IOSTANDARD LVCMOS33 [get_ports uart_rx_pin]
set_property PACKAGE_PIN C20 [get_ports uart_tx_pin]
set_property IOSTANDARD LVCMOS33 [get_ports uart_tx_pin]

#-----Servos-----
#pin31, J11
set_property PACKAGE_PIN G18 [get_ports pwm_servo_pitch]
set_property IOSTANDARD LVCMOS33 [get_ports pwm_servo_pitch]
#pin29, J11
set_property PACKAGE_PIN H17 [get_ports pwm_servo_yaw]
set_property IOSTANDARD LVCMOS33 [get_ports pwm_servo_yaw]

# ------------------------------------------------------------------------------
# Timing Constraints
# ------------------------------------------------------------------------------
# Define the system clock frequency (50MHz = 20ns period)
create_clock -period 20.000 -name sys_clk_pin -waveform {0.000 10.000} [get_ports clk50]