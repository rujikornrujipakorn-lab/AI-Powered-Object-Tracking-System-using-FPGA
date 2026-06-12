`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 18.03.2026 15:28:32
// Design Name: 
// Module Name: icm20948_i2c_controller
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: -9-DOF FSM Controller for ICM20948 (I2C Bypass Mode)
//              - Merges the working 6-DOF FSM (Gyro/Accel) with the working AK09916 FSM (Bypass Mode).
//              - This FSM drives an external I2C master core.
//              - Added NACK (missed_ack) handling for robustness.
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////

module icm20948_i2c_controller
#(
    //use on-board clock frequency of xc7010
    parameter CLK_FREQ_HZ = 50_000_000 
)
(
    input  wire        clk,
    input  wire        reset, 
    
    // I2C Interface (to external i2c_master)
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

    // 9-DOF Data Output
    output reg [15:0]  accel_x,
    output reg [15:0]  accel_y,
    output reg [15:0]  accel_z,
    output reg [15:0]  gyro_x,
    output reg [15:0]  gyro_y,
    output reg [15:0]  gyro_z,
    output reg [15:0]  mag_x,
    output reg [15:0]  mag_y,
    output reg [15:0]  mag_z,
    output reg         imu_data_ready 
);

    // --- Parameters and Constants ---
    localparam [31:0] RESET_DELAY_TICKS = (CLK_FREQ_HZ / 1000) * 100; // 100ms
    localparam [31:0] LOOP_DELAY_TICKS  = (CLK_FREQ_HZ / 1000) * 5;   // 5ms (200Hz)
    localparam [31:0] SHORT_DELAY_TICKS = (CLK_FREQ_HZ / 1000) * 1;   // 1ms

    // --- I2C Addresses ---
    localparam ICM20948_ADDR = 7'h69; // Main IMU
    localparam AK09916_ADDR  = 7'h0C; // Magnetometer (Bypass)

    // --- ICM20948 Registers ---
    localparam REG_BANK_SEL      = 8'h7F;
    localparam REG_PWR_MGMT_1    = 8'h06;
    localparam REG_USER_CTRL     = 8'h03; // For disabling I2C Master
    localparam REG_INT_PIN_CFG   = 8'h0F; // For enabling Bypass
    localparam REG_ACCEL_XOUT_H  = 8'h2D; // Start of 6-DOF data
    localparam REG_GYRO_CONFIG_1 = 8'h01;
    localparam REG_ACCEL_CONFIG  = 8'h14;

    // --- ICM20948 Values ---
    localparam VAL_DEVICE_RESET  = 8'h80;
    localparam VAL_WAKE_UP       = 8'h01; // Wake + Auto Clock Select
    localparam VAL_USER_BANK_0   = 8'h00;
    localparam VAL_USER_BANK_2   = 8'h20;
    localparam VAL_GYRO_FS_2000  = 8'h06;
    localparam VAL_ACCEL_FS_2G   = 8'h01;
    localparam VAL_I2C_MST_DIS   = 8'h00; // Disable Master
    localparam VAL_BYPASS_EN     = 8'h02; // Enable Bypass

    // --- AK09916 Registers ---
    localparam AK_REG_CNTL2 = 8'h31; // Control 2
    localparam AK_REG_ST1   = 8'h10; // Status 1 (DRDY)
    localparam AK_REG_HXL   = 8'h11; // Start of Mag data
    localparam AK_REG_ST2   = 8'h18; // Status 2 (End read)
    localparam AK_MODE_CONT = 8'h08; // 100Hz Continuous

    // --- FSM States ---
    localparam [6:0] // 7 bits
        // --- Init ICM (6-DOF Part) ---
        ST_IDLE              = 7'd0,
        ST_POWER_ON_DELAY    = 7'd1,
        ST_ICM_RESET_CMD     = 7'd2,
        ST_ICM_RESET_B0      = 7'd3,
        ST_ICM_RESET_B1      = 7'd4,
        ST_ICM_RESET_W       = 7'd5,
        ST_ICM_RESET_DELAY   = 7'd6,
        ST_ICM_WAKE_CMD      = 7'd7,
        ST_ICM_WAKE_B0       = 7'd8,
        ST_ICM_WAKE_B1       = 7'd9,
        ST_ICM_WAKE_W        = 7'd10,
        ST_ICM_WAKE_DELAY    = 7'd11, // Short delay
        ST_ICM_SET_BANK2_CMD = 7'd12,
        ST_ICM_SET_BANK2_B0  = 7'd13,
        ST_ICM_SET_BANK2_B1  = 7'd14,
        ST_ICM_SET_BANK2_W   = 7'd15,
        ST_ICM_GYRO_CFG_CMD  = 7'd16,
        ST_ICM_GYRO_CFG_B0   = 7'd17,
        ST_ICM_GYRO_CFG_B1   = 7'd18,
        ST_ICM_GYRO_CFG_W    = 7'd19,
        ST_ICM_ACCEL_CFG_CMD = 7'd20,
        ST_ICM_ACCEL_CFG_B0  = 7'd21,
        ST_ICM_ACCEL_CFG_B1  = 7'd22,
        ST_ICM_ACCEL_CFG_W   = 7'd23,
        ST_ICM_SET_BANK0_CMD = 7'd24,
        ST_ICM_SET_BANK0_B0  = 7'd25,
        ST_ICM_SET_BANK0_B1  = 7'd26,
        ST_ICM_SET_BANK0_W   = 7'd27,
        // --- Init ICM (Bypass Part) ---
        ST_ICM_DIS_MST_CMD   = 7'd28,
        ST_ICM_DIS_MST_B0    = 7'd29,
        ST_ICM_DIS_MST_B1    = 7'd30,
        ST_ICM_DIS_MST_W     = 7'd31,
        ST_ICM_EN_BYPASS_CMD = 7'd32,
        ST_ICM_EN_BYPASS_B0  = 7'd33,
        ST_ICM_EN_BYPASS_B1  = 7'd34,
        ST_ICM_EN_BYPASS_W   = 7'd35,
        ST_ICM_BYPASS_DELAY  = 7'd36, // 10ms delay
        // --- Init AK09916 (Directly) ---
        ST_AK_INIT_CMD       = 7'd37,
        ST_AK_INIT_B0        = 7'd38,
        ST_AK_INIT_B1        = 7'd39,
        ST_AK_INIT_W         = 7'd40,
        ST_INIT_DONE         = 7'd41,
        // --- Main Loop ---
        ST_LOOP_DELAY        = 7'd42,
        // --- Read 6-DOF Data ---
        ST_ICM_PTR_CMD       = 7'd43,
        ST_ICM_PTR_B0        = 7'd44,
        ST_ICM_PTR_W         = 7'd45,
        ST_ICM_READ_CMD      = 7'd46,
        ST_ICM_READ_WAIT     = 7'd47,
        ST_ICM_PROCESS       = 7'd48, // Process 6-DOF
        // --- Read 3-DOF Data (Mag) ---
        ST_AK_POLL_ST1_CMD   = 7'd49,
        ST_AK_POLL_ST1_B0    = 7'd50,
        ST_AK_POLL_ST1_W     = 7'd51,
        ST_AK_POLL_ST1_READ  = 7'd52,
        ST_AK_POLL_ST1_READ_W= 7'd53,
        ST_AK_CHECK_DRDY     = 7'd54,
        ST_AK_PTR_CMD        = 7'd55,
        ST_AK_PTR_B0         = 7'd56,
        ST_AK_PTR_W          = 7'd57,
        ST_AK_READ_CMD       = 7'd58,
        ST_AK_READ_WAIT      = 7'd59,
        ST_AK_PROCESS        = 7'd60,
        ST_AK_READ_ST2_CMD   = 7'd61,
        ST_AK_READ_ST2_B0    = 7'd62,
        ST_AK_READ_ST2_W     = 7'd63,
        ST_AK_READ_ST2_READ  = 7'd64,
        ST_AK_READ_ST2_READ_W= 7'd65,
        ST_DATA_READY        = 7'd66; // Done for this loop

    // --- Registers ---
    reg [6:0]  state_reg;
    reg [31:0] delay_cnt_reg;
    reg [3:0]  read_idx_reg;     // For 14-byte ICM read
    reg [2:0]  mag_read_idx_reg; // For 6-byte Mag read
    reg        i2c_error_latch;
    
    // Buffers
    reg [7:0]  rx_buf [0:13];    // 14-byte buffer for ICM
    reg [7:0]  mag_rx_buf [0:7]; // 8-byte buffer for Mag (ST1, 6xData, ST2)
    reg [7:0]  mag_st1_buf;

    reg [6:0]  state_next;
    reg [31:0] delay_cnt_next;
    reg [3:0]  read_idx_next;
    reg [2:0]  mag_read_idx_next;
    reg [15:0] accel_x_next, accel_y_next, accel_z_next;
    reg [15:0] gyro_x_next, gyro_y_next, gyro_z_next;
    reg [15:0] mag_x_next, mag_y_next, mag_z_next;
    reg        imu_data_ready_next;


    // --- Sequential Logic ---
    always @(posedge clk or posedge reset)
    begin
        if (reset)
        begin
            state_reg         <= ST_POWER_ON_DELAY;
            delay_cnt_reg     <= RESET_DELAY_TICKS;
            read_idx_reg      <= 0;
            mag_read_idx_reg  <= 0;
            i2c_error_latch   <= 1'b0;
            accel_x           <= 0;
            accel_y           <= 0;
            accel_z           <= 0;
            gyro_x            <= 0;
            gyro_y            <= 0;
            gyro_z            <= 0;
            mag_x             <= 0;
            mag_y             <= 0;
            mag_z             <= 0;
            imu_data_ready    <= 1'b0;
        end
        else
        begin
            // Latch I2C NACK error
            if (i2c_missed_ack)
            begin
                i2c_error_latch <= 1'b1;
            end
            else if (state_reg == ST_POWER_ON_DELAY) // Clear on FSM restart
            begin
                i2c_error_latch <= 1'b0;
            end

            // Buffer ICM read data
            if (state_reg == ST_ICM_READ_WAIT && m_axis_data_tvalid)
            begin
                rx_buf[read_idx_reg] <= m_axis_data_tdata;
            end
            
            // Buffer Mag ST1 data
            if (state_reg == ST_AK_POLL_ST1_READ_W && m_axis_data_tvalid)
            begin
                mag_st1_buf <= m_axis_data_tdata;
            end
            
            // Buffer Mag burst data
            if (state_reg == ST_AK_READ_WAIT && m_axis_data_tvalid)
            begin
                mag_rx_buf[mag_read_idx_reg] <= m_axis_data_tdata;
            end
            
            // Buffer Mag ST2 data
            if (state_reg == ST_AK_READ_ST2_READ_W && m_axis_data_tvalid)
            begin
                mag_rx_buf[7] <= m_axis_data_tdata; // Store ST2 in last slot
            end
            
            // FSM Transitions (Sequential)
            state_reg         <= state_next;
            
            // Other Registers (Sequential)
            delay_cnt_reg     <= delay_cnt_next;
            read_idx_reg      <= read_idx_next;
            mag_read_idx_reg  <= mag_read_idx_next;
            accel_x           <= accel_x_next;
            accel_y           <= accel_y_next;
            accel_z           <= accel_z_next;
            gyro_x            <= gyro_x_next;
            gyro_y            <= gyro_y_next;
            gyro_z            <= gyro_z_next;
            mag_x             <= mag_x_next;
            mag_y             <= mag_y_next;
            mag_z             <= mag_z_next;
            imu_data_ready    <= imu_data_ready_next;
        end
    end

    // --- Combinational Logic ---
    always @*
    begin
        // Default assignments
        state_next          = state_reg;
        delay_cnt_next      = delay_cnt_reg;
        read_idx_next       = read_idx_reg;
        mag_read_idx_next   = mag_read_idx_reg;
        accel_x_next        = accel_x;
        accel_y_next        = accel_y;
        accel_z_next        = accel_z;
        gyro_x_next         = gyro_x;
        gyro_y_next         = gyro_y;
        gyro_z_next         = gyro_z;
        mag_x_next          = mag_x;
        mag_y_next          = mag_y;
        mag_z_next          = mag_z;
        imu_data_ready_next = 1'b0; // Latch

        // I2C Command defaults (inactive)
        s_axis_cmd_valid          = 1'b0;
        s_axis_cmd_address        = 7'd0;
        s_axis_cmd_start          = 1'b0;
        s_axis_cmd_read           = 1'b0;
        s_axis_cmd_write          = 1'b0;
        s_axis_cmd_write_multiple = 1'b0;
        s_axis_cmd_stop           = 1'b0;
        s_axis_data_tvalid        = 1'b0;
        s_axis_data_tdata         = 8'd0;
        s_axis_data_tlast         = 1'b0;

        // FSM State Logic (Combinational)
        case (state_reg)
            
            // --- Initialization States ---
            ST_POWER_ON_DELAY:                                                       //01
            begin
                if(delay_cnt_reg > 0)
                    delay_cnt_next = delay_cnt_reg - 1;
                else
                    state_next = ST_ICM_RESET_CMD;
            end
            
            // --- Reset ICM ---   
            ST_ICM_RESET_CMD:                                                       //02
            begin
                s_axis_cmd_valid        = 1'b1;
                s_axis_cmd_address      = ICM20948_ADDR;
                s_axis_cmd_write_multiple = 1'b1;
                s_axis_cmd_start        = 1'b1;
                s_axis_cmd_stop         = 1'b1;
                if (s_axis_cmd_ready)
                    state_next = ST_ICM_RESET_B0;
            end
            ST_ICM_RESET_B0:                                                       //03
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = REG_PWR_MGMT_1;
                s_axis_data_tlast  = 1'b0;
                if(s_axis_data_tready)
                    state_next = ST_ICM_RESET_B1;
            end
            ST_ICM_RESET_B1:                                                          //04
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = VAL_DEVICE_RESET;
                s_axis_data_tlast  = 1'b1;
                if(s_axis_data_tready)
                    state_next = ST_ICM_RESET_W;
            end
            ST_ICM_RESET_W:                                                         //05
            begin
                if (i2c_error_latch) // Restart FSM on NACK
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(!i2c_busy)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_ICM_RESET_DELAY;
                end
            end
            ST_ICM_RESET_DELAY:                                                      //06
            begin
                if(delay_cnt_reg > 0)
                    delay_cnt_next = delay_cnt_reg - 1;
                else
                    state_next = ST_ICM_WAKE_CMD;
            end

            // --- Wake ICM ---
            ST_ICM_WAKE_CMD:                                                            //07
            begin
                s_axis_cmd_valid        = 1'b1;
                s_axis_cmd_address      = ICM20948_ADDR;
                s_axis_cmd_write_multiple = 1'b1;
                s_axis_cmd_start        = 1'b1;
                s_axis_cmd_stop         = 1'b1;
                if (s_axis_cmd_ready)
                    state_next = ST_ICM_WAKE_B0;
            end
            ST_ICM_WAKE_B0:                                                             //08
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = REG_PWR_MGMT_1;
                s_axis_data_tlast  = 1'b0;
                if(s_axis_data_tready)
                    state_next = ST_ICM_WAKE_B1;
            end
            ST_ICM_WAKE_B1:                                                             //09
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = VAL_WAKE_UP; // 0x01
                s_axis_data_tlast  = 1'b1;
                if(s_axis_data_tready)
                    state_next = ST_ICM_WAKE_W;
            end
            ST_ICM_WAKE_W:                                                                //10
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(!i2c_busy)
                begin
                    delay_cnt_next = SHORT_DELAY_TICKS; // 1ms delay
                    state_next = ST_ICM_WAKE_DELAY;
                end
            end
            ST_ICM_WAKE_DELAY:                                                                          //11
            begin
                if (delay_cnt_reg > 0)
                    delay_cnt_next = delay_cnt_reg - 1;
                else
                    state_next = ST_ICM_SET_BANK2_CMD;
            end

            // --- Set Bank 2 (for 6-DOF Config) ---
            ST_ICM_SET_BANK2_CMD:                                                                       //12
            begin
                s_axis_cmd_valid        = 1'b1;
                s_axis_cmd_address      = ICM20948_ADDR;
                s_axis_cmd_write_multiple = 1'b1;
                s_axis_cmd_start        = 1'b1;
                s_axis_cmd_stop         = 1'b1;
                if (s_axis_cmd_ready)
                    state_next = ST_ICM_SET_BANK2_B0;
            end
            ST_ICM_SET_BANK2_B0:                                                                           //13
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = REG_BANK_SEL;
                s_axis_data_tlast  = 1'b0;
                if(s_axis_data_tready)
                    state_next = ST_ICM_SET_BANK2_B1;
            end
            ST_ICM_SET_BANK2_B1:                                                                           //14
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = VAL_USER_BANK_2;
                s_axis_data_tlast  = 1'b1;
                if(s_axis_data_tready)
                    state_next = ST_ICM_SET_BANK2_W;
            end
            ST_ICM_SET_BANK2_W:                                                                             //15
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(!i2c_busy)
                    state_next = ST_ICM_GYRO_CFG_CMD;
            end

            // --- Config Gyro (in Bank 2) ---
            ST_ICM_GYRO_CFG_CMD:                                                                            //16
            begin
                s_axis_cmd_valid        = 1'b1;
                s_axis_cmd_address      = ICM20948_ADDR;
                s_axis_cmd_write_multiple = 1'b1;
                s_axis_cmd_start        = 1'b1;
                s_axis_cmd_stop         = 1'b1;
                if (s_axis_cmd_ready)
                    state_next = ST_ICM_GYRO_CFG_B0;
            end
            ST_ICM_GYRO_CFG_B0:                                                                             //17
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = REG_GYRO_CONFIG_1;
                s_axis_data_tlast  = 1'b0;
                if (s_axis_data_tready)
                    state_next = ST_ICM_GYRO_CFG_B1;
            end
            ST_ICM_GYRO_CFG_B1:                                                                                //18
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = VAL_GYRO_FS_2000;
                s_axis_data_tlast  = 1'b1;
                if (s_axis_data_tready)
                    state_next = ST_ICM_GYRO_CFG_W;
            end
            ST_ICM_GYRO_CFG_W:                                                                                //19
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if (!i2c_busy)
                    state_next = ST_ICM_ACCEL_CFG_CMD;
            end
            
            // --- Config Accel (in Bank 2) ---
            ST_ICM_ACCEL_CFG_CMD:                                                                                //20
            begin
                s_axis_cmd_valid        = 1'b1;
                s_axis_cmd_address      = ICM20948_ADDR;
                s_axis_cmd_write_multiple = 1'b1;
                s_axis_cmd_start        = 1'b1;
                s_axis_cmd_stop         = 1'b1;
                if (s_axis_cmd_ready)
                    state_next = ST_ICM_ACCEL_CFG_B0;
            end
            ST_ICM_ACCEL_CFG_B0:                                                                                //21
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = REG_ACCEL_CONFIG;
                s_axis_data_tlast  = 1'b0;
                if (s_axis_data_tready)
                    state_next = ST_ICM_ACCEL_CFG_B1;
            end
            ST_ICM_ACCEL_CFG_B1:                                                                                //22
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = VAL_ACCEL_FS_2G;
                s_axis_data_tlast  = 1'b1;
                if (s_axis_data_tready)
                    state_next = ST_ICM_ACCEL_CFG_W;
            end
            ST_ICM_ACCEL_CFG_W:                                                                                //23
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if (!i2c_busy)
                    state_next = ST_ICM_SET_BANK0_CMD;
            end

            // --- Set Bank 0 (Return) ---
            ST_ICM_SET_BANK0_CMD:                                                                                //24
            begin
                s_axis_cmd_valid        = 1'b1;
                s_axis_cmd_address      = ICM20948_ADDR;
                s_axis_cmd_write_multiple = 1'b1;
                s_axis_cmd_start        = 1'b1;
                s_axis_cmd_stop         = 1'b1;
                if (s_axis_cmd_ready)
                    state_next = ST_ICM_SET_BANK0_B0;
            end
            ST_ICM_SET_BANK0_B0:                                                                                //25
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = REG_BANK_SEL;
                s_axis_data_tlast  = 1'b0;
                if(s_axis_data_tready)
                    state_next = ST_ICM_SET_BANK0_B1;
            end
            ST_ICM_SET_BANK0_B1:                                                                                //26
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = VAL_USER_BANK_0;
                s_axis_data_tlast  = 1'b1;
                if(s_axis_data_tready)
                    state_next = ST_ICM_SET_BANK0_W;
            end
            ST_ICM_SET_BANK0_W:                                                                                //27
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(!i2c_busy)
                    state_next = ST_ICM_DIS_MST_CMD; // Go to Bypass setup
            end

            // --- Disable I2C Master (in Bank 0) ---
            ST_ICM_DIS_MST_CMD:                                                                                //28
            begin
                s_axis_cmd_valid        = 1'b1;
                s_axis_cmd_address      = ICM20948_ADDR;
                s_axis_cmd_write_multiple = 1'b1;
                s_axis_cmd_start        = 1'b1;
                s_axis_cmd_stop         = 1'b1;
                if (s_axis_cmd_ready)
                    state_next = ST_ICM_DIS_MST_B0;
            end
            ST_ICM_DIS_MST_B0:                                                                                //29
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = REG_USER_CTRL;
                s_axis_data_tlast  = 1'b0;
                if(s_axis_data_tready)
                    state_next = ST_ICM_DIS_MST_B1;
            end
            ST_ICM_DIS_MST_B1:                                                                                //30
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = VAL_I2C_MST_DIS; // 0x00
                s_axis_data_tlast  = 1'b1;
                if(s_axis_data_tready)
                    state_next = ST_ICM_DIS_MST_W;
            end
            ST_ICM_DIS_MST_W:                                                                                //31
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(!i2c_busy)
                    state_next = ST_ICM_EN_BYPASS_CMD;
            end

            // --- Enable Bypass Mode (in Bank 0) ---
            ST_ICM_EN_BYPASS_CMD:                                                                                //32
            begin
                s_axis_cmd_valid        = 1'b1;
                s_axis_cmd_address      = ICM20948_ADDR;
                s_axis_cmd_write_multiple = 1'b1;
                s_axis_cmd_start        = 1'b1;
                s_axis_cmd_stop         = 1'b1;
                if (s_axis_cmd_ready)
                    state_next = ST_ICM_EN_BYPASS_B0;
            end
            ST_ICM_EN_BYPASS_B0:                                                                                //33
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = REG_INT_PIN_CFG;
                s_axis_data_tlast  = 1'b0;
                if(s_axis_data_tready)
                    state_next = ST_ICM_EN_BYPASS_B1;
            end
            ST_ICM_EN_BYPASS_B1:                                                                                //34
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = VAL_BYPASS_EN; // 0x02
                s_axis_data_tlast  = 1'b1;
                if(s_axis_data_tready)
                    state_next = ST_ICM_EN_BYPASS_W;
            end
            ST_ICM_EN_BYPASS_W:                                                                                //35
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(!i2c_busy)
                begin
                    delay_cnt_next = LOOP_DELAY_TICKS; // 10ms delay
                    state_next = ST_ICM_BYPASS_DELAY;
                end
            end
            ST_ICM_BYPASS_DELAY:                                                                                //36
            begin
                if (delay_cnt_reg > 0)
                    delay_cnt_next = delay_cnt_reg - 1;
                else
                    state_next = ST_AK_INIT_CMD;
            end
            
            // --- Initialize AK09916 (Directly) ---
            ST_AK_INIT_CMD:                                                                                //37
            begin
                s_axis_cmd_valid        = 1'b1;
                s_axis_cmd_address      = AK09916_ADDR; // 0x0C
                s_axis_cmd_write_multiple = 1'b1;
                s_axis_cmd_start        = 1'b1;
                s_axis_cmd_stop         = 1'b1;
                if (s_axis_cmd_ready)
                    state_next = ST_AK_INIT_B0;
            end
            ST_AK_INIT_B0:                                                                                //38
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = AK_REG_CNTL2;
                s_axis_data_tlast  = 1'b0;
                if(s_axis_data_tready)
                    state_next = ST_AK_INIT_B1;
            end
            ST_AK_INIT_B1:                                                                                //39
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = AK_MODE_CONT; // 100Hz
                s_axis_data_tlast  = 1'b1;
                if(s_axis_data_tready)
                    state_next = ST_AK_INIT_W;
            end
            ST_AK_INIT_W:                                                                                //40
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(!i2c_busy)
                    state_next = ST_INIT_DONE;
            end

            // --- Init Done, Start Loop ---
            ST_INIT_DONE:                                                                                //41
            begin
                delay_cnt_next = LOOP_DELAY_TICKS;
                state_next = ST_LOOP_DELAY;
            end

            ST_LOOP_DELAY:                                                                                 //42
            begin
                imu_data_ready_next = 1'b1; // De-assert
                
                if(delay_cnt_reg > 0)
                    delay_cnt_next = delay_cnt_reg - 1;
                else
                    state_next = ST_ICM_PTR_CMD;
            end
            
            // --- Read 6-DOF (ICM) ---
            ST_ICM_PTR_CMD:                                                                                //43
            begin
                s_axis_cmd_valid   = 1'b1;
                s_axis_cmd_address = ICM20948_ADDR;
                s_axis_cmd_write   = 1'b1;
                s_axis_cmd_start   = 1'b1;
                s_axis_cmd_stop    = 1'b0; // No Stop
                if (s_axis_cmd_ready)
                    state_next = ST_ICM_PTR_B0;
            end
            ST_ICM_PTR_B0:                                                                                //44
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = REG_ACCEL_XOUT_H;
                s_axis_data_tlast  = 1'b1;
                if (s_axis_data_tready)
                    state_next = ST_ICM_PTR_W;
            end
            ST_ICM_PTR_W:                                                                                //45
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(!i2c_busy)
                begin
                    read_idx_next = 0;
                    state_next = ST_ICM_READ_CMD;
                end
            end
            ST_ICM_READ_CMD:                                                                                //46
            begin
                s_axis_cmd_valid   = 1'b1;
                s_axis_cmd_address = ICM20948_ADDR;
                s_axis_cmd_read    = 1'b1;
                s_axis_cmd_start   = (read_idx_reg == 0); // Repeated Start
                s_axis_cmd_stop    = (read_idx_reg == 13);
                if (s_axis_cmd_ready)
                    state_next = ST_ICM_READ_WAIT;
            end
            ST_ICM_READ_WAIT:                                                                                //47
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(m_axis_data_tvalid)
                begin
                    if(read_idx_reg == 13) // Read 14 bytes (0..13)
                        state_next = ST_ICM_PROCESS;
                    else
                    begin
                        read_idx_next = read_idx_reg + 1;
                        state_next = ST_ICM_READ_CMD;
                    end
                end
            end
            ST_ICM_PROCESS:                                                                                //48
            begin
                accel_x_next = {rx_buf[0], rx_buf[1]};
                accel_y_next = {rx_buf[2], rx_buf[3]};
                accel_z_next = {rx_buf[4], rx_buf[5]};
                gyro_x_next  = {rx_buf[6], rx_buf[7]};
                gyro_y_next  = {rx_buf[8], rx_buf[9]};
                gyro_z_next  = {rx_buf[10], rx_buf[11]};
                // rx_buf[12, 13] are Temp, we skip
                
                state_next = ST_AK_POLL_ST1_CMD; // Go read Mag
            end
            
            // --- Read 3-DOF (AK09916) - Poll ST1 ---
            ST_AK_POLL_ST1_CMD:                                                                                //49
            begin
                s_axis_cmd_valid   = 1'b1;
                s_axis_cmd_address = AK09916_ADDR;
                s_axis_cmd_write   = 1'b1;
                s_axis_cmd_start   = 1'b1;
                s_axis_cmd_stop    = 1'b0; // No Stop
                if (s_axis_cmd_ready)
                    state_next = ST_AK_POLL_ST1_B0;
            end
            ST_AK_POLL_ST1_B0:                                                                                //50
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = AK_REG_ST1;
                s_axis_data_tlast  = 1'b1;
                if (s_axis_data_tready)
                    state_next = ST_AK_POLL_ST1_W;
            end
            ST_AK_POLL_ST1_W:                                                                                //51
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(!i2c_busy)
                    state_next = ST_AK_POLL_ST1_READ;
            end
            ST_AK_POLL_ST1_READ:                                                                                //52
            begin
                s_axis_cmd_valid   = 1'b1;
                s_axis_cmd_address = AK09916_ADDR;
                s_axis_cmd_read    = 1'b1;
                s_axis_cmd_start   = 1'b1; // Repeated Start
                s_axis_cmd_stop    = 1'b1;
                if (s_axis_cmd_ready)
                    state_next = ST_AK_POLL_ST1_READ_W;
            end
            ST_AK_POLL_ST1_READ_W:                                                                                //53
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(m_axis_data_tvalid)
                    state_next = ST_AK_CHECK_DRDY;
            end
            ST_AK_CHECK_DRDY:                                                                                //54
            begin
                if (mag_st1_buf[0] == 1'b1) // Check DRDY bit
                    state_next = ST_AK_PTR_CMD; // Data ready, read it
                else
                    state_next = ST_DATA_READY; // Data not ready, skip mag read
            end
            
            // --- Read 3-DOF (AK09916) - Read Data ---
            ST_AK_PTR_CMD:                                                                                //55
            begin
                s_axis_cmd_valid   = 1'b1;
                s_axis_cmd_address = AK09916_ADDR;
                s_axis_cmd_write   = 1'b1;
                s_axis_cmd_start   = 1'b1;
                s_axis_cmd_stop    = 1'b0; // No Stop
                if (s_axis_cmd_ready)
                    state_next = ST_AK_PTR_B0;
            end
            ST_AK_PTR_B0:                                                                                //56
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = AK_REG_HXL; // Start data
                s_axis_data_tlast  = 1'b1;
                if (s_axis_data_tready)
                    state_next = ST_AK_PTR_W;
            end
            ST_AK_PTR_W:                                                                                //57
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(!i2c_busy)
                begin
                    mag_read_idx_next = 0;
                    state_next = ST_AK_READ_CMD;
                end
            end
            ST_AK_READ_CMD:                                                                                //58
            begin
                s_axis_cmd_valid   = 1'b1;
                s_axis_cmd_address = AK09916_ADDR;
                s_axis_cmd_read    = 1'b1;
                s_axis_cmd_start   = (mag_read_idx_reg == 0); // Rep Start
                s_axis_cmd_stop    = (mag_read_idx_reg == 5); // Stop on 6th byte
                if (s_axis_cmd_ready)
                    state_next = ST_AK_READ_WAIT;
            end
            ST_AK_READ_WAIT:                                                                                //59
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(m_axis_data_tvalid)
                begin
                    if(mag_read_idx_reg == 5) // Read 6 bytes (0..5)
                        state_next = ST_AK_PROCESS;
                    else
                    begin
                        mag_read_idx_next = mag_read_idx_reg + 1;
                        state_next = ST_AK_READ_CMD;
                    end
                end
            end
            ST_AK_PROCESS:                                                                                //60
            begin
                // Little Endian
                mag_x_next = {mag_rx_buf[1], mag_rx_buf[0]};
                mag_y_next = {mag_rx_buf[3], mag_rx_buf[2]};
                mag_z_next = {mag_rx_buf[5], mag_rx_buf[4]};
                state_next = ST_AK_READ_ST2_CMD; // Go read ST2
            end

            // --- Read 3-DOF (AK09916) - Read ST2 to clear ---
            ST_AK_READ_ST2_CMD:                                                                                //61
            begin
                s_axis_cmd_valid   = 1'b1;
                s_axis_cmd_address = AK09916_ADDR;
                s_axis_cmd_write   = 1'b1;
                s_axis_cmd_start   = 1'b1;
                s_axis_cmd_stop    = 1'b0; // No Stop
                if (s_axis_cmd_ready)
                    state_next = ST_AK_READ_ST2_B0;
            end
            ST_AK_READ_ST2_B0:                                                                                //62
            begin
                s_axis_data_tvalid = 1'b1;
                s_axis_data_tdata  = AK_REG_ST2;
                s_axis_data_tlast  = 1'b1;
                if (s_axis_data_tready)
                    state_next = ST_AK_READ_ST2_W;
            end
            ST_AK_READ_ST2_W:                                                                                //63
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(!i2c_busy)
                    state_next = ST_AK_READ_ST2_READ;
            end
            ST_AK_READ_ST2_READ:                                                                                //64
            begin
                s_axis_cmd_valid   = 1'b1;
                s_axis_cmd_address = AK09916_ADDR;
                s_axis_cmd_read    = 1'b1;
                s_axis_cmd_start   = 1'b1; // Repeated Start
                s_axis_cmd_stop    = 1'b1;
                if (s_axis_cmd_ready)
                    state_next = ST_AK_READ_ST2_READ_W;
            end
            ST_AK_READ_ST2_READ_W:                                                                                //65
            begin
                if (i2c_error_latch)
                begin
                    delay_cnt_next = RESET_DELAY_TICKS;
                    state_next = ST_POWER_ON_DELAY;
                end
                else if(m_axis_data_tvalid)
                    state_next = ST_DATA_READY; // All done
            end
            
            // --- Final Step: Assert Ready and Loop ---
            ST_DATA_READY:                                                                                //66
            begin
                imu_data_ready_next = 1'b1; // Assert
                delay_cnt_next = LOOP_DELAY_TICKS;
                state_next = ST_LOOP_DELAY;
            end
            
            default:
            begin
                state_next = ST_IDLE;
            end
            
        endcase
    end
endmodule