`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 19.05.2026 14:20:35
// Design Name: 
// Module Name: bb_uart_receiver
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

module bb_uart_receiver #(
    parameter CLK_FREQ_HZ = 50_000_000, 
    parameter BAUD_RATE   = 115200      
)(
    input wire clk50,
    input wire rst,
    input wire uart_rx_pin,
    
    // ==========================================
    // ==========================================
    output reg valid_pkt_pulse,
    output reg [15:0] bb_center_x,
    output reg [15:0] bb_center_y,
    output reg [15:0] bb_width,
    output reg [15:0] bb_height
);

    wire internal_rst = rst;

    // =========================================================================
    // 2. UART Byte Receiver (Layer 1: Bit to Byte)
    // =========================================================================
    localparam integer BIT_TICK      = CLK_FREQ_HZ / BAUD_RATE;
    localparam integer HALF_BIT_TICK = BIT_TICK / 2;

    localparam [1:0] ST_IDLE = 2'd0, ST_START = 2'd1, ST_DATA = 2'd2, ST_STOP = 2'd3;

    reg [1:0]  rx_state = ST_IDLE;
    reg [31:0] tick_timer = 0;
    reg [2:0]  bit_index = 0;
    reg [7:0]  rx_shift_reg = 0;

    reg rx_sync_1 = 1'b1;
    reg rx_sync_2 = 1'b1;
    always @(posedge clk50) begin
        rx_sync_1 <= uart_rx_pin;
        rx_sync_2 <= rx_sync_1;
    end
    wire rx_in = rx_sync_2;

    reg        rx_done_pulse = 1'b0;
    reg [7:0] rx_byte_data = 8'd0;

    always @(posedge clk50) begin
        if (internal_rst) begin
            rx_state      <= ST_IDLE;
            tick_timer    <= 0;
            bit_index     <= 0;
            rx_shift_reg  <= 0;
            rx_done_pulse <= 1'b0;
            rx_byte_data  <= 8'd0;
        end else begin
            rx_done_pulse <= 1'b0; 
            case (rx_state)
                ST_IDLE: begin
                    tick_timer <= 0;
                    if (rx_in == 1'b0) rx_state <= ST_START;
                end
                ST_START: begin
                    if (tick_timer == HALF_BIT_TICK) begin
                        if (rx_in == 1'b0) begin
                            tick_timer <= 0; bit_index <= 0; rx_state <= ST_DATA;
                        end else rx_state <= ST_IDLE;
                    end else tick_timer <= tick_timer + 1;
                end
                ST_DATA: begin
                    if (tick_timer == BIT_TICK) begin
                        tick_timer <= 0;
                        rx_shift_reg <= {rx_in, rx_shift_reg[7:1]}; 
                        if (bit_index == 7) rx_state <= ST_STOP;
                        else bit_index <= bit_index + 1;
                    end else tick_timer <= tick_timer + 1;
                end
                ST_STOP: begin
                    if (tick_timer == BIT_TICK) begin
                        rx_state      <= ST_IDLE;
                        rx_byte_data  <= rx_shift_reg;
                        rx_done_pulse <= 1'b1; 
                    end else tick_timer <= tick_timer + 1;
                end
                default: rx_state <= ST_IDLE;
            endcase
        end
    end

    // =========================================================================
    // 3. UART Packet Parser (Layer 2: Assemble 11-Byte BB Center Frame)
    // =========================================================================
    localparam [3:0] PKT_WAIT_FF = 4'd0,
                     PKT_WAIT_AA = 4'd1,
                     PKT_PAYLOAD = 4'd2,
                     PKT_CHECKSUM= 4'd3;

    reg [3:0] pkt_state = PKT_WAIT_FF;
    reg [2:0] payload_idx = 0;
    
    reg [7:0] payload_buffer [0:7];
    reg [7:0] calculated_checksum = 0;

    reg [15:0] error_checksum_count = 16'd0; 

    always @(posedge clk50) begin
        if (internal_rst) begin
            pkt_state            <= PKT_WAIT_FF;
            payload_idx          <= 0;
            calculated_checksum  <= 0;
            bb_center_x          <= 16'd0;
            bb_center_y          <= 16'd0;
            bb_width             <= 16'd0;
            bb_height            <= 16'd0;
            valid_pkt_pulse      <= 1'b0;
            error_checksum_count <= 16'd0;
        end else begin
            valid_pkt_pulse <= 1'b0; 
            
            if (rx_done_pulse) begin
                case (pkt_state)
                    PKT_WAIT_FF: begin
                        if (rx_byte_data == 8'hFF) pkt_state <= PKT_WAIT_AA;
                    end

                    PKT_WAIT_AA: begin
                        if (rx_byte_data == 8'hAA) begin
                            pkt_state <= PKT_PAYLOAD;
                            payload_idx <= 0;
                            calculated_checksum <= 0;
                        end else if (rx_byte_data == 8'hFF) begin
                            pkt_state <= PKT_WAIT_AA;
                        end else begin
                            pkt_state <= PKT_WAIT_FF;
                        end
                    end

                    PKT_PAYLOAD: begin
                        payload_buffer[payload_idx] <= rx_byte_data;
                        calculated_checksum <= calculated_checksum + rx_byte_data;
                        
                        if (payload_idx == 7) pkt_state <= PKT_CHECKSUM;
                        else payload_idx <= payload_idx + 1;
                    end

                    PKT_CHECKSUM: begin
                        if (rx_byte_data == calculated_checksum) begin
                            bb_center_x <= {payload_buffer[0], payload_buffer[1]};
                            bb_center_y <= {payload_buffer[2], payload_buffer[3]};
                            bb_width    <= {payload_buffer[4], payload_buffer[5]};
                            bb_height   <= {payload_buffer[6], payload_buffer[7]};
                            valid_pkt_pulse <= 1'b1;
                        end else begin
                            error_checksum_count <= error_checksum_count + 1;
                        end
                        pkt_state <= PKT_WAIT_FF; 
                    end

                    default: pkt_state <= PKT_WAIT_FF;
                endcase
            end
        end
    end

endmodule