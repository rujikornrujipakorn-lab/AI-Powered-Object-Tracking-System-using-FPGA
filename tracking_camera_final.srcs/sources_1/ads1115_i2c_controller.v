`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 12.05.2026 18:20:00
// Design Name: 
// Module Name: ads1115_i2c_controller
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

module ads1115_i2c_controller
#(
    parameter CLK_FREQ_HZ = 50_000_000 
)
(
    input  wire        clk,
    input  wire        rst,
    
    // I2C Interface
    output reg         s_axis_cmd_valid,
    input  wire        s_axis_cmd_ready,
    output reg [6:0]   s_axis_cmd_address,
    output reg         s_axis_cmd_start,
    output reg         s_axis_cmd_read,
    output reg         s_axis_cmd_write,
    output reg         s_axis_cmd_write_multiple,
    output reg         s_axis_cmd_stop,
    output reg         s_axis_data_tvalid,
    input  wire        s_axis_data_tready,
    output reg [7:0]   s_axis_data_tdata,
    output reg         s_axis_data_tlast,
    input  wire        m_axis_data_tvalid,
    input  wire [7:0]  m_axis_data_tdata,
    input  wire        m_axis_data_tlast,
    input  wire        i2c_busy,
    input  wire        i2c_missed_ack,

    // ADC Data Output
    output reg [15:0]  pot_yaw_val,    
    output reg [15:0]  pot_pitch_val,  
    output reg [15:0]  fb_yaw_val,     
    output reg [15:0]  fb_pitch_val,   
    output reg         data_ready      
);

    localparam [31:0] RESET_DELAY_TICKS = (CLK_FREQ_HZ / 1000) * 100;
    localparam [31:0] CONV_DELAY_TICKS  = (CLK_FREQ_HZ / 1000) * 2;
    localparam [31:0] LOOP_DELAY_TICKS  = (CLK_FREQ_HZ / 1000) * 5;
    localparam [31:0] PTR_WAIT_TICKS    = 2500; // 50us delay before read

    localparam ADS1115_ADDR = 7'h48; 
    localparam REG_CONV     = 8'h00;
    localparam REG_CONFIG   = 8'h01;

    // --- Config Values for 4 Channels ---
    localparam CH0_CFG_MSB = 8'hC3; // AIN0
    localparam CH1_CFG_MSB = 8'hD3; // AIN1
    localparam CH2_CFG_MSB = 8'hE3; // AIN2
    localparam CH3_CFG_MSB = 8'hF3; // AIN3
    localparam CFG_LSB     = 8'hE3; 

    // --- FSM States (Added ST_PTR_DELAY) ---
    localparam [4:0] ST_POWER_ON_DELAY = 5'd0, ST_SET_CFG_CMD = 5'd1, ST_SET_CFG_REG = 5'd2,
                     ST_SET_CFG_MSB = 5'd3, ST_SET_CFG_LSB = 5'd4, ST_SET_CFG_WAIT = 5'd5,
                     ST_CONV_DELAY = 5'd6, ST_PTR_CMD = 5'd7, ST_PTR_REG = 5'd8,
                     ST_PTR_WAIT = 5'd9, ST_PTR_DELAY = 5'd10, ST_READ_CMD = 5'd11, ST_READ_WAIT = 5'd12,
                     ST_PROCESS = 5'd13, ST_DATA_READY = 5'd14, ST_LOOP_DELAY = 5'd15;

    reg [4:0]  state_reg;
    reg [4:0]  state_next;
    reg [31:0] delay_cnt_reg, delay_cnt_next;
    reg [1:0]  ch_sel_reg, ch_sel_next; 
    reg        read_idx_reg, read_idx_next;
    reg        i2c_error_latch;
    
    reg [7:0]  rx_buf [0:1]; 
    reg [15:0] pot_yaw_next, pot_pitch_next, fb_yaw_next, fb_pitch_next;
    reg        data_ready_next;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state_reg       <= ST_POWER_ON_DELAY;
            delay_cnt_reg   <= RESET_DELAY_TICKS;
            ch_sel_reg      <= 2'b00; 
            read_idx_reg    <= 1'b0;
            i2c_error_latch <= 1'b0;
            pot_yaw_val     <= 16'd0;
            pot_pitch_val   <= 16'd0;
            fb_yaw_val      <= 16'd0;
            fb_pitch_val    <= 16'd0;
            data_ready      <= 1'b0;
        end else begin
            if (i2c_missed_ack) i2c_error_latch <= 1'b1;
            else if (state_reg == ST_POWER_ON_DELAY) i2c_error_latch <= 1'b0;

            if (state_reg == ST_READ_WAIT && m_axis_data_tvalid) begin
                rx_buf[read_idx_reg] <= m_axis_data_tdata;
            end
            
            state_reg       <= state_next;
            delay_cnt_reg   <= delay_cnt_next;
            ch_sel_reg      <= ch_sel_next;
            read_idx_reg    <= read_idx_next;
            pot_yaw_val     <= pot_yaw_next;
            pot_pitch_val   <= pot_pitch_next;
            fb_yaw_val      <= fb_yaw_next;
            fb_pitch_val    <= fb_pitch_next;
            data_ready      <= data_ready_next;
        end
    end

    always @* begin
        state_next      = state_reg;
        delay_cnt_next  = delay_cnt_reg;
        ch_sel_next     = ch_sel_reg;
        read_idx_next   = read_idx_reg;
        pot_yaw_next    = pot_yaw_val;
        pot_pitch_next  = pot_pitch_val;
        fb_yaw_next     = fb_yaw_val;
        fb_pitch_next   = fb_pitch_val;
        data_ready_next = 1'b0;

        s_axis_cmd_valid = 1'b0; s_axis_cmd_address = 7'd0; s_axis_cmd_start = 1'b0;
        s_axis_cmd_read = 1'b0; s_axis_cmd_write = 1'b0; s_axis_cmd_write_multiple = 1'b0;
        s_axis_cmd_stop = 1'b0; s_axis_data_tvalid = 1'b0; s_axis_data_tdata = 8'd0;
        s_axis_data_tlast = 1'b0;

        case (state_reg)
            ST_POWER_ON_DELAY: begin
                if (delay_cnt_reg > 0) delay_cnt_next = delay_cnt_reg - 1;
                else state_next = ST_SET_CFG_CMD;
            end
            ST_SET_CFG_CMD: begin
                s_axis_cmd_valid = 1'b1; s_axis_cmd_address = ADS1115_ADDR;
                s_axis_cmd_write_multiple = 1'b1; s_axis_cmd_start = 1'b1; s_axis_cmd_stop = 1'b1;
                if (s_axis_cmd_ready) state_next = ST_SET_CFG_REG;
            end
            ST_SET_CFG_REG: begin
                s_axis_data_tvalid = 1'b1; s_axis_data_tdata = REG_CONFIG; s_axis_data_tlast = 1'b0;
                if (s_axis_data_tready) state_next = ST_SET_CFG_MSB;
            end
            ST_SET_CFG_MSB: begin
                s_axis_data_tvalid = 1'b1;
                case(ch_sel_reg)
                    2'd0: s_axis_data_tdata = CH0_CFG_MSB;
                    2'd1: s_axis_data_tdata = CH1_CFG_MSB;
                    2'd2: s_axis_data_tdata = CH2_CFG_MSB;
                    2'd3: s_axis_data_tdata = CH3_CFG_MSB;
                endcase
                s_axis_data_tlast = 1'b0;
                if (s_axis_data_tready) state_next = ST_SET_CFG_LSB;
            end
            ST_SET_CFG_LSB: begin
                s_axis_data_tvalid = 1'b1; s_axis_data_tdata = CFG_LSB; s_axis_data_tlast = 1'b1;
                if (s_axis_data_tready) state_next = ST_SET_CFG_WAIT;
            end
            ST_SET_CFG_WAIT: begin
                if (i2c_error_latch) begin delay_cnt_next = RESET_DELAY_TICKS; state_next = ST_POWER_ON_DELAY; end
                else if (!i2c_busy) begin delay_cnt_next = CONV_DELAY_TICKS; state_next = ST_CONV_DELAY; end
            end
            ST_CONV_DELAY: begin
                if (delay_cnt_reg > 0) delay_cnt_next = delay_cnt_reg - 1;
                else state_next = ST_PTR_CMD;
            end
            ST_PTR_CMD: begin
                s_axis_cmd_valid = 1'b1; s_axis_cmd_address = ADS1115_ADDR; s_axis_cmd_write = 1'b1;
                s_axis_cmd_start = 1'b1; s_axis_cmd_stop = 1'b0; 
                if (s_axis_cmd_ready) state_next = ST_PTR_REG;
            end
            ST_PTR_REG: begin
                s_axis_data_tvalid = 1'b1; s_axis_data_tdata = REG_CONV; s_axis_data_tlast = 1'b1;
                if (s_axis_data_tready) state_next = ST_PTR_WAIT;
            end
            
            // --- NEW: Added Delay between Write Pointer and Read Command ---
            ST_PTR_WAIT: begin
                if (i2c_error_latch) begin delay_cnt_next = RESET_DELAY_TICKS; state_next = ST_POWER_ON_DELAY; end
                else if (!i2c_busy) begin delay_cnt_next = PTR_WAIT_TICKS; state_next = ST_PTR_DELAY; end
            end
            ST_PTR_DELAY: begin
                if (delay_cnt_reg > 0) delay_cnt_next = delay_cnt_reg - 1;
                else begin read_idx_next = 1'b0; state_next = ST_READ_CMD; end
            end
            // ----------------------------------------------------------------
            
            ST_READ_CMD: begin
                s_axis_cmd_valid = 1'b1; s_axis_cmd_address = ADS1115_ADDR; s_axis_cmd_read = 1'b1;
                s_axis_cmd_start = (read_idx_reg == 1'b0); s_axis_cmd_stop = (read_idx_reg == 1'b1);
                if (s_axis_cmd_ready) state_next = ST_READ_WAIT;
            end
            ST_READ_WAIT: begin
                if (i2c_error_latch) begin delay_cnt_next = RESET_DELAY_TICKS; state_next = ST_POWER_ON_DELAY; end
                else if (m_axis_data_tvalid) begin
                    if (read_idx_reg == 1'b1) state_next = ST_PROCESS;
                    else begin read_idx_next = ~read_idx_reg; state_next = ST_READ_CMD; end
                end
            end
            
            ST_PROCESS: begin
                case(ch_sel_reg)
                    2'd0: pot_yaw_next   = {rx_buf[0], rx_buf[1]};
                    2'd1: pot_pitch_next = {rx_buf[0], rx_buf[1]};
                    2'd2: fb_yaw_next    = {rx_buf[0], rx_buf[1]};
                    2'd3: fb_pitch_next  = {rx_buf[0], rx_buf[1]};
                endcase

                if (ch_sel_reg == 2'd3) begin
                    ch_sel_next = 2'd0; 
                    state_next  = ST_DATA_READY; 
                end else begin
                    ch_sel_next = ch_sel_reg + 1'b1; 
                    state_next  = ST_SET_CFG_CMD;
                end
            end
            ST_DATA_READY: begin
                data_ready_next = 1'b1; delay_cnt_next = LOOP_DELAY_TICKS; state_next = ST_LOOP_DELAY;
            end
            ST_LOOP_DELAY: begin
                if (delay_cnt_reg > 0) delay_cnt_next = delay_cnt_reg - 1;
                else state_next = ST_SET_CFG_CMD;
            end
            default: state_next = ST_POWER_ON_DELAY;
        endcase
    end
endmodule