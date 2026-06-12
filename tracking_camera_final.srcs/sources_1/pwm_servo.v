`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 12.05.2026 18:20:00
// Design Name: 
// Module Name: pwm_servo
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////


module pwm_servo #(
    parameter integer CLK_FREQ_HZ = 50_000_000
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        enable,
    input  wire [31:0] target_pulse_width,
    output reg         pwm_out
);
    localparam integer PWM_PERIOD_CYCLES = CLK_FREQ_HZ / 50; // 1,000,000 cycles (20ms)
    
    reg [19:0] pwm_counter = 0;

    always @(posedge clk) begin
        if (rst) begin
            pwm_counter <= 0;
            pwm_out <= 0;
        end else begin
            if (pwm_counter < PWM_PERIOD_CYCLES - 1) begin
                pwm_counter <= pwm_counter + 20'd1;
            end else begin
                pwm_counter <= 20'd0;
            end

            if (enable && (pwm_counter < target_pulse_width[19:0])) begin
                pwm_out <= 1'b1;
            end else begin
                pwm_out <= 1'b0;
            end
        end
    end
endmodule