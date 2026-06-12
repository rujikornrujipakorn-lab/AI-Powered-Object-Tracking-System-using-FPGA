`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 20.05.2026 18:20:09
// Design Name: 
// Module Name: data_uart_sender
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

module data_uart_sender #(
    parameter CLK_FREQ_HZ = 50_000_000,
    parameter BAUD_RATE   = 115200
)(
    input wire clk50,
    input wire rst,
    
    // Trigger signal to capture and transmit data packet
    input wire tx_trigger,
    
    // Telemetry Data Inputs (Expanded 49-Byte Protocol)
    input wire                valid_pkt_pulse,
    input wire [31:0]         timestamp_ms,
    input wire [15:0]         bb_center_x,
    input wire [15:0]         bb_center_y,
    input wire [15:0]         bb_width,
    input wire [15:0]         bb_height,
    input wire signed [15:0]  current_pan_deg,   
    input wire signed [15:0]  current_tilt_deg,  
    input wire signed [15:0]  velocity_pan,
    input wire signed [15:0]  velocity_tilt,
    input wire [31:0]         target_pulse_pan,
    input wire [31:0]         target_pulse_tilt,
    input wire [7:0]          measured_fps,
    
    // Internal Automated Tracking Signals for Debugging
    input wire signed [15:0]  target_pan_deg,    // Commanded angle from PID
    input wire signed [15:0]  target_tilt_deg,   // Commanded angle from PID
    input wire signed [15:0]  err_x,             // Raw pixel error X
    input wire signed [15:0]  err_y,             // Raw pixel error Y
    input wire signed [31:0]  integral_err_x,    // Dynamic PID Integral accumulator X
    input wire signed [31:0]  integral_err_y,    // Dynamic PID Integral accumulator Y
    
    // Hardware Output Pin
    output reg uart_tx_pin
);

    // =========================================================================
    // Packet Structure Configuration
    // =========================================================================
    // Header (2) + Valid (1) + Time (4) + BB (8) + Deg (4) + Vel (4) + PWM (8) + FPS (1) 
    // + PID_Deg(4) + PID_Err(4) + PID_Int(8) + CS (1) = 49 Bytes
    localparam integer TOTAL_BYTES = 49;

    // =========================================================================
    // Local Registers for Latching Inputs
    // =========================================================================
    reg               latched_valid_pulse;
    reg [31:0]        latched_timestamp;
    reg [15:0]        latched_bb_x;
    reg [15:0]        latched_bb_y;
    reg [15:0]        latched_bb_w;
    reg [15:0]        latched_bb_h;
    reg signed [15:0] latched_curr_pan;
    reg signed [15:0] latched_curr_tilt;
    reg signed [15:0] latched_vel_pan;
    reg signed [15:0] latched_vel_tilt;
    reg [31:0]        latched_tgt_pan;
    reg [31:0]        latched_tgt_tilt;
    reg [7:0]         latched_fps;
    
    // Registers for latching the internal automated loop states
    reg signed [15:0] latched_pid_target_pan;
    reg signed [15:0] latched_pid_target_tilt;
    reg signed [15:0] latched_pid_err_x;
    reg signed [15:0] latched_pid_err_y;
    reg signed [31:0] latched_pid_integral_x;
    reg signed [31:0] latched_pid_integral_y;

    // =========================================================================
    // Low-Level Byte Serializer (Layer 1)
    // =========================================================================
    localparam integer BIT_TICK = CLK_FREQ_HZ / BAUD_RATE;
    
    localparam [1:0] BYTE_IDLE  = 2'd0,
                     BYTE_START = 2'd1,
                     BYTE_DATA  = 2'd2,
                     BYTE_STOP  = 2'd3;

    reg [1:0]  byte_state = BYTE_IDLE;
    reg [31:0] tx_timer = 0;
    reg [2:0]  bit_index = 0;
    reg [7:0]  tx_shift_reg = 0;
    
    reg [7:0]  byte_to_send = 8'h0;
    reg        byte_tx_start = 1'b0;
    reg        byte_tx_done = 1'b0;

    always @(posedge clk50) begin
        if (rst) begin
            byte_state    <= BYTE_IDLE;
            tx_timer      <= 0;
            bit_index     <= 0;
            tx_shift_reg  <= 0;
            uart_tx_pin   <= 1'b1;
            byte_tx_done  <= 1'b0;
        end else begin
            byte_tx_done <= 1'b0;
            
            case (byte_state)
                BYTE_IDLE: begin
                    uart_tx_pin <= 1'b1;
                    tx_timer    <= 0;
                    if (byte_tx_start) begin
                        tx_shift_reg <= byte_to_send;
                        byte_state   <= BYTE_START;
                    end
                end
                
                BYTE_START: begin
                    uart_tx_pin <= 1'b0; // Start bit
                    if (tx_timer == BIT_TICK - 1) begin
                        tx_timer   <= 0;
                        bit_index  <= 0;
                        byte_state <= BYTE_DATA;
                    end else tx_timer <= tx_timer + 1;
                end
                
                BYTE_DATA: begin
                    uart_tx_pin <= tx_shift_reg[0];
                    if (tx_timer == BIT_TICK - 1) begin
                        tx_timer <= 0;
                        if (bit_index == 7) begin
                            byte_state <= BYTE_STOP;
                        end else begin
                            tx_shift_reg <= tx_shift_reg >> 1;
                            bit_index    <= bit_index + 1;
                        end
                    end else tx_timer <= tx_timer + 1;
                end
                
                BYTE_STOP: begin
                    uart_tx_pin <= 1'b1; // Stop bit
                    if (tx_timer == BIT_TICK - 1) begin
                        tx_timer     <= 0;
                        byte_tx_done <= 1'b1;
                        byte_state   <= BYTE_IDLE;
                    end else tx_timer <= tx_timer + 1;
                end
            endcase
        end
    end

    // =========================================================================
    // High-Level Packet Assembler State Machine (Layer 2)
    // =========================================================================
    localparam [1:0] PKT_IDLE      = 2'd0,
                     PKT_LATCH     = 2'd1,
                     PKT_SEND_BYTE = 2'd2,
                     PKT_WAIT_BYTE = 2'd3;

    reg [1:0]  pkt_state = PKT_IDLE;
    reg [7:0]  byte_counter = 0;
    reg [7:0]  checksum = 0;

    always @(posedge clk50) begin
        if (rst) begin
            pkt_state           <= PKT_IDLE;
            byte_counter        <= 0;
            checksum            <= 0;
            byte_to_send        <= 8'h0;
            byte_tx_start       <= 1'b0;
            
            latched_valid_pulse <= 1'b0;
            latched_timestamp   <= 0;
            latched_bb_x        <= 0; latched_bb_y <= 0;
            latched_bb_w        <= 0; latched_bb_h <= 0;
            latched_curr_pan    <= 0; latched_curr_tilt <= 0;
            latched_vel_pan     <= 0; latched_vel_tilt  <= 0;
            latched_tgt_pan     <= 0; latched_tgt_tilt  <= 0;
            latched_fps         <= 0;
        end else begin
            byte_tx_start <= 1'b0;
            
            case (pkt_state)
                PKT_IDLE: begin
                    if (tx_trigger) begin
                        pkt_state <= PKT_LATCH;
                    end
                end
                
                PKT_LATCH: begin
                    latched_valid_pulse <= valid_pkt_pulse;
                    latched_timestamp   <= timestamp_ms;
                    latched_bb_x        <= bb_center_x;
                    latched_bb_y        <= bb_center_y;
                    latched_bb_w        <= bb_width;
                    latched_bb_h        <= bb_height;
                    latched_curr_pan    <= current_pan_deg;
                    latched_curr_tilt   <= current_tilt_deg;
                    latched_vel_pan     <= velocity_pan;
                    latched_vel_tilt    <= velocity_tilt;
                    latched_tgt_pan     <= target_pulse_pan;
                    latched_tgt_tilt    <= target_pulse_tilt;
                    latched_fps         <= measured_fps;
                    
                    latched_pid_target_pan  <= target_pan_deg;
                    latched_pid_target_tilt <= target_tilt_deg;
                    latched_pid_err_x       <= err_x;
                    latched_pid_err_y       <= err_y;
                    latched_pid_integral_x  <= integral_err_x;
                    latched_pid_integral_y  <= integral_err_y;
                    
                    byte_counter        <= 0;
                    checksum            <= 0;
                    pkt_state           <= PKT_SEND_BYTE;
                end
                
                PKT_SEND_BYTE: begin
                        case (byte_counter)
                            8'd0:  byte_to_send = 8'hBB; 
                            8'd1:  byte_to_send = 8'hCC; 
                            8'd2:  byte_to_send = {7'b0, latched_valid_pulse};
                            
                            // Standard Telemetry Stream
                            8'd3:  byte_to_send = latched_timestamp[31:24];
                            8'd4:  byte_to_send = latched_timestamp[23:16];
                            8'd5:  byte_to_send = latched_timestamp[15:8];
                            8'd6:  byte_to_send = latched_timestamp[7:0];
                            8'd7:  byte_to_send = latched_bb_x[15:8];
                            8'd8:  byte_to_send = latched_bb_x[7:0];
                            8'd9:  byte_to_send = latched_bb_y[15:8];
                            8'd10: byte_to_send = latched_bb_y[7:0];
                            8'd11: byte_to_send = latched_bb_w[15:8];
                            8'd12: byte_to_send = latched_bb_w[7:0];
                            8'd13: byte_to_send = latched_bb_h[15:8];
                            8'd14: byte_to_send = latched_bb_h[7:0];
                            8'd15: byte_to_send = latched_curr_pan[15:8];
                            8'd16: byte_to_send = latched_curr_pan[7:0];
                            8'd17: byte_to_send = latched_curr_tilt[15:8];
                            8'd18: byte_to_send = latched_curr_tilt[7:0];
                            8'd19: byte_to_send = latched_vel_pan[15:8];
                            8'd20: byte_to_send = latched_vel_pan[7:0];
                            8'd21: byte_to_send = latched_vel_tilt[15:8];
                            8'd22: byte_to_send = latched_vel_tilt[7:0];
                            8'd23: byte_to_send = latched_tgt_pan[31:24];
                            8'd24: byte_to_send = latched_tgt_pan[23:16];
                            8'd25: byte_to_send = latched_tgt_pan[15:8];
                            8'd26: byte_to_send = latched_tgt_pan[7:0];
                            8'd27: byte_to_send = latched_tgt_tilt[31:24];
                            8'd28: byte_to_send = latched_tgt_tilt[23:16];
                            8'd29: byte_to_send = latched_tgt_tilt[15:8];
                            8'd30: byte_to_send = latched_tgt_tilt[7:0];
                            8'd31: byte_to_send = latched_fps;
                            
                            // Automated Control Loop Deep Diagnostics Block
                            8'd32: byte_to_send = latched_pid_target_pan[15:8];
                            8'd33: byte_to_send = latched_pid_target_pan[7:0];
                            8'd34: byte_to_send = latched_pid_target_tilt[15:8];
                            8'd35: byte_to_send = latched_pid_target_tilt[7:0];
                            
                            8'd36: byte_to_send = latched_pid_err_x[15:8];
                            8'd37: byte_to_send = latched_pid_err_x[7:0];
                            8'd38: byte_to_send = latched_pid_err_y[15:8];
                            8'd39: byte_to_send = latched_pid_err_y[7:0];
                            
                            8'd40: byte_to_send = latched_pid_integral_x[31:24];
                            8'd41: byte_to_send = latched_pid_integral_x[23:16];
                            8'd42: byte_to_send = latched_pid_integral_x[15:8];
                            8'd43: byte_to_send = latched_pid_integral_x[7:0];
                            
                            8'd44: byte_to_send = latched_pid_integral_y[31:24];
                            8'd45: byte_to_send = latched_pid_integral_y[23:16];
                            8'd46: byte_to_send = latched_pid_integral_y[15:8];
                            8'd47: byte_to_send = latched_pid_integral_y[7:0];
                            
                            8'd48: byte_to_send = checksum;
                            default: byte_to_send = 8'h00;
                        endcase
                        byte_tx_start <= 1'b1;
                        pkt_state     <= PKT_WAIT_BYTE;
                    end 
                
                PKT_WAIT_BYTE: begin
                    if (byte_tx_done) begin
                        if (byte_counter >= 2 && byte_counter < TOTAL_BYTES - 1) begin
                            checksum <= checksum + byte_to_send;
                        end
                        
                        if (byte_counter == TOTAL_BYTES - 1) begin
                            pkt_state <= PKT_IDLE; 
                        end else begin
                            byte_counter <= byte_counter + 1;
                            pkt_state    <= PKT_SEND_BYTE;
                        end
                    end
                end
            endcase
        end
    end

endmodule