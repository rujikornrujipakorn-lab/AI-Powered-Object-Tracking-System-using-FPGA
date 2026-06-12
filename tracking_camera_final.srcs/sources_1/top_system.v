`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 15.05.2026 14:00:46
// Design Name: 
// Module Name: top_system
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

module top_system (
    // clk
    input  wire clk50,
    
    // buttons
    input  wire reset,
    input  wire switch_mode,
    
    //led status
    output wire pl_led1,
    output wire pl_led2,
    
    // I2C Bus 1: ICM-20948 (IMU)
    inout  wire icm_sda,
    inout  wire icm_scl,
    
    // I2C Bus 2: ADS1115 (Potentiometer)
    inout  wire ads_sda,
    inout  wire ads_scl,
    
    // uart
    input  wire uart_rx_pin,
    output wire uart_tx_pin,      
 
    // Servo PWM Outputs
    output wire pwm_servo_yaw,
    output wire pwm_servo_pitch
    
);

    wire rst = ~reset;

    // =========================================================================
    // 1. I2C Tristate Buffers (Dual Bus)
    // =========================================================================
    // --- ADS1115 Bus ---
    wire ads_scl_i, ads_scl_o, ads_scl_t;
    wire ads_sda_i, ads_sda_o, ads_sda_t;

    assign ads_scl   = ads_scl_t ? 1'bz : ads_scl_o;
    assign ads_scl_i = ads_scl;

    assign ads_sda   = ads_sda_t ? 1'bz : ads_sda_o;
    assign ads_sda_i = ads_sda;

    // --- ICM20948 Bus ---
    wire icm_scl_i, icm_scl_o, icm_scl_t;
    wire icm_sda_i, icm_sda_o, icm_sda_t;

    assign icm_scl   = icm_scl_t ? 1'bz : icm_scl_o;
    assign icm_scl_i = icm_scl;

    assign icm_sda   = icm_sda_t ? 1'bz : icm_sda_o;
    assign icm_sda_i = icm_sda;

    // =========================================================================
    // 2. AXI-Stream Signals (Dual Bus)
    // =========================================================================
    // --- ADS1115 Signals ---
    wire        ads_cmd_valid, ads_cmd_ready, ads_cmd_start, ads_cmd_read, ads_cmd_write, ads_cmd_write_mult, ads_cmd_stop;
    wire [6:0]  ads_cmd_addr;
    wire        ads_data_tx_valid, ads_data_tx_ready, ads_data_tx_last;
    wire [7:0]  ads_data_tx_data;
    wire        ads_data_rx_valid, ads_data_rx_last;
    wire [7:0]  ads_data_rx_data;
    wire        ads_i2c_busy, ads_i2c_missed_ack;

    // --- ICM20948 Signals ---
    wire        icm_cmd_valid, icm_cmd_ready, icm_cmd_start, icm_cmd_read, icm_cmd_write, icm_cmd_write_mult, icm_cmd_stop;
    wire [6:0]  icm_cmd_addr;
    wire        icm_data_tx_valid, icm_data_tx_ready, icm_data_tx_last;
    wire [7:0]  icm_data_tx_data;
    wire        icm_data_rx_valid, icm_data_rx_last;
    wire [7:0]  icm_data_rx_data;
    wire        icm_i2c_busy, icm_i2c_missed_ack;

    // =========================================================================
    // 3. I2C Masters (One for each bus)
    // =========================================================================
    // --- ADS1115 Master (100kHz) ---
    i2c_master u_i2c_master_ads (
        .clk(clk50), .rst(rst),
        .s_axis_cmd_address(ads_cmd_addr), .s_axis_cmd_start(ads_cmd_start),
        .s_axis_cmd_read(ads_cmd_read), .s_axis_cmd_write(ads_cmd_write),
        .s_axis_cmd_write_multiple(ads_cmd_write_mult), .s_axis_cmd_stop(ads_cmd_stop),
        .s_axis_cmd_valid(ads_cmd_valid), .s_axis_cmd_ready(ads_cmd_ready),
        .s_axis_data_tdata(ads_data_tx_data), .s_axis_data_tvalid(ads_data_tx_valid),
        .s_axis_data_tready(ads_data_tx_ready), .s_axis_data_tlast(ads_data_tx_last),
        .m_axis_data_tdata(ads_data_rx_data), .m_axis_data_tvalid(ads_data_rx_valid),
        .m_axis_data_tready(1'b1), .m_axis_data_tlast(ads_data_rx_last),
        .scl_i(ads_scl_i), .scl_o(ads_scl_o), .scl_t(ads_scl_t),
        .sda_i(ads_sda_i), .sda_o(ads_sda_o), .sda_t(ads_sda_t),
        .busy(ads_i2c_busy), .missed_ack(ads_i2c_missed_ack),
        .prescale(16'd125), // 100kHz
        .stop_on_idle(1'b0)
    );

    // --- ICM20948 Master (400kHz Fast Mode) ---
    i2c_master u_i2c_master_icm (
        .clk(clk50), .rst(rst),
        .s_axis_cmd_address(icm_cmd_addr), .s_axis_cmd_start(icm_cmd_start),
        .s_axis_cmd_read(icm_cmd_read), .s_axis_cmd_write(icm_cmd_write),
        .s_axis_cmd_write_multiple(icm_cmd_write_mult), .s_axis_cmd_stop(icm_cmd_stop),
        .s_axis_cmd_valid(icm_cmd_valid), .s_axis_cmd_ready(icm_cmd_ready),
        .s_axis_data_tdata(icm_data_tx_data), .s_axis_data_tvalid(icm_data_tx_valid),
        .s_axis_data_tready(icm_data_tx_ready), .s_axis_data_tlast(icm_data_tx_last),
        .m_axis_data_tdata(icm_data_rx_data), .m_axis_data_tvalid(icm_data_rx_valid),
        .m_axis_data_tready(1'b1), .m_axis_data_tlast(icm_data_rx_last),
        .scl_i(icm_scl_i), .scl_o(icm_scl_o), .scl_t(icm_scl_t),
        .sda_i(icm_sda_i), .sda_o(icm_sda_o), .sda_t(icm_sda_t),
        .busy(icm_i2c_busy), .missed_ack(icm_i2c_missed_ack),
        .prescale(16'd31), // 50MHz / (400kHz * 4) = 31.25 (Fast Mode)
        .stop_on_idle(1'b0)
    );

    // =========================================================================
    // 4. Sensor Controllers
    // =========================================================================
    wire [15:0] mag_x, mag_y, mag_z;
    wire [15:0] accel_x, accel_y, accel_z;
    wire [15:0] gyro_x, gyro_y, gyro_z;
    wire        imu_data_rdy;

    icm20948_i2c_controller #(
        .CLK_FREQ_HZ(50_000_000)
    ) u_icm20948_ctrl (
        .clk(clk50), .reset(rst),
        .s_axis_cmd_valid(icm_cmd_valid), .s_axis_cmd_ready(icm_cmd_ready),
        .s_axis_cmd_address(icm_cmd_addr), .s_axis_cmd_start(icm_cmd_start),
        .s_axis_cmd_read(icm_cmd_read), .s_axis_cmd_write(icm_cmd_write),
        .s_axis_cmd_write_multiple(icm_cmd_write_mult), .s_axis_cmd_stop(icm_cmd_stop),
        .s_axis_data_tvalid(icm_data_tx_valid), .s_axis_data_tready(icm_data_tx_ready),
        .s_axis_data_tdata(icm_data_tx_data), .s_axis_data_tlast(icm_data_tx_last),
        .m_axis_data_tvalid(icm_data_rx_valid), .m_axis_data_tdata(icm_data_rx_data),
        .m_axis_data_tlast(icm_data_rx_last),
        .i2c_busy(icm_i2c_busy), .i2c_missed_ack(icm_i2c_missed_ack),
        .accel_x(accel_x), .accel_y(accel_y), .accel_z(accel_z),
        .gyro_x(gyro_x), .gyro_y(gyro_y), .gyro_z(gyro_z),
        .mag_x(mag_x), .mag_y(mag_y), .mag_z(mag_z),
        .imu_data_ready(imu_data_rdy)
    );

    wire [15:0] adc_pot_yaw, adc_pot_pitch, adc_fb_yaw, adc_fb_pitch;
    wire        adc_data_ready;

    ads1115_i2c_controller #(
        .CLK_FREQ_HZ(50_000_000)
    ) u_ads1115_ctrl (
        .clk(clk50), .rst(rst),
        .s_axis_cmd_valid(ads_cmd_valid), .s_axis_cmd_ready(ads_cmd_ready),
        .s_axis_cmd_address(ads_cmd_addr), .s_axis_cmd_start(ads_cmd_start),
        .s_axis_cmd_read(ads_cmd_read), .s_axis_cmd_write(ads_cmd_write),
        .s_axis_cmd_write_multiple(ads_cmd_write_mult), .s_axis_cmd_stop(ads_cmd_stop),
        .s_axis_data_tvalid(ads_data_tx_valid), .s_axis_data_tready(ads_data_tx_ready),
        .s_axis_data_tdata(ads_data_tx_data), .s_axis_data_tlast(ads_data_tx_last),
        .m_axis_data_tvalid(ads_data_rx_valid), .m_axis_data_tdata(ads_data_rx_data),
        .m_axis_data_tlast(ads_data_rx_last),
        .i2c_busy(ads_i2c_busy), .i2c_missed_ack(ads_i2c_missed_ack),
        .pot_yaw_val(adc_pot_yaw), .pot_pitch_val(adc_pot_pitch),
        .fb_yaw_val(adc_fb_yaw), .fb_pitch_val(adc_fb_pitch),
        .data_ready(adc_data_ready)
    );

    // =========================================================================
    // 5. IMU Complementary Filter
    // =========================================================================
    wire imu_status_led;
    wire signed [15:0] filter_out_tilt;
    wire signed [15:0] filter_out_pan;

    complementary_filter u_comp_filter (
        .clk(clk50),
        .rst(rst),
        .imu_data_ready(imu_data_rdy),

        .raw_accel_x(accel_x),
        .raw_accel_y(accel_y),
        .raw_accel_z(accel_z),
        .raw_gyro_x(gyro_x),
        .raw_gyro_y(gyro_y),
        .raw_gyro_z(gyro_z),
        .raw_mag_x(mag_x),
        .raw_mag_y(mag_y),
        .raw_mag_z(mag_z),

        .out_tilt_angle (filter_out_tilt),
        .out_pan_angle  (filter_out_pan), 
        .status_led(imu_status_led)
    );
    assign pl_led1 = imu_status_led;
    
    // =========================================================================
    // 6. Empirical Degree Converter & Clamper (Mapped to 45-135 degrees)
    // =========================================================================
    // Based on 9-point empirical calibration data
    
    wire signed [31:0] raw_pan_32  = {{16{filter_out_pan[15]}}, filter_out_pan};
    wire signed [31:0] raw_tilt_32 = {{16{filter_out_tilt[15]}}, filter_out_tilt};
    
    reg signed [31:0] calc_tilt_deg;
    always @(*) begin
        // Tilt Center = 15870 
        if (raw_tilt_32 >= 32'sd15870) begin
            calc_tilt_deg = 32'sd90 + (((raw_tilt_32 - 32'sd15870) * 32'sd331) >>> 16);
        end else begin
            calc_tilt_deg = 32'sd90 - (((32'sd15870 - raw_tilt_32) * 32'sd347) >>> 16);
        end
    end

    reg signed [31:0] calc_pan_deg;
    always @(*) begin
        if (raw_pan_32 < -32'sd20000) begin
            calc_pan_deg = 32'sd180; 
        end 
        else if (raw_pan_32 >= 32'sd16933) begin
            calc_pan_deg = 32'sd90 + (((raw_pan_32 - 32'sd16933) * 32'sd382) >>> 16);
        end 
        else begin
            calc_pan_deg = 32'sd90 - (((32'sd16933 - raw_pan_32) * 32'sd300) >>> 16);
        end
    end
    
    // Strict Clamping to 45-135 degrees (Hardware Safety Limit)
    wire [15:0] safe_pan_deg  = (calc_pan_deg < 32'sd0)   ? 16'd0 :  
                                (calc_pan_deg > 32'sd180) ? 16'd180 : calc_pan_deg[15:0];
                                
    wire [15:0] safe_tilt_deg = (calc_tilt_deg < 32'sd45)  ? 16'd45 :  
                                (calc_tilt_deg > 32'sd135) ? 16'd135 : calc_tilt_deg[15:0];

    // =========================================================================
    // 7. Servo Linear Mapping (Calibrated for 45-135 degrees)
    // =========================================================================
    localparam [31:0] YAW_POT_MIN = 32'd0;
    localparam [31:0] YAW_POT_MAX = 32'd26672;
    localparam [31:0] YAW_PWM_MIN = 32'd25000;
    localparam [31:0] YAW_PWM_MAX = 32'd123200;
    localparam [31:0] YAW_POT_RANGE = YAW_POT_MAX - YAW_POT_MIN;
    localparam [31:0] YAW_PWM_RANGE = YAW_PWM_MAX - YAW_PWM_MIN;

    wire [15:0] yaw_safe_setpoint = (adc_pot_yaw < YAW_POT_MIN[15:0]) ? YAW_POT_MIN[15:0] : 
                                    (adc_pot_yaw > YAW_POT_MAX[15:0]) ? YAW_POT_MAX[15:0] : adc_pot_yaw;
    wire [31:0] yaw_temp_mul = (yaw_safe_setpoint - YAW_POT_MIN) * YAW_PWM_RANGE;
    wire [31:0] calc_yaw     = YAW_PWM_MIN + (yaw_temp_mul / YAW_POT_RANGE);

    localparam [31:0] PITCH_POT_MIN = 32'd0;
    localparam [31:0] PITCH_POT_MAX = 32'd26672;
    localparam [31:0] PITCH_PWM_MIN = 32'd51874;
    localparam [31:0] PITCH_PWM_MAX = 32'd104904;
    localparam [31:0] PITCH_POT_RANGE = PITCH_POT_MAX - PITCH_POT_MIN;
    localparam [31:0] PITCH_PWM_RANGE = PITCH_PWM_MAX - PITCH_PWM_MIN;

    wire [15:0] pitch_safe_setpoint = (adc_pot_pitch < PITCH_POT_MIN[15:0]) ? PITCH_POT_MIN[15:0] : 
                                      (adc_pot_pitch > PITCH_POT_MAX[15:0]) ? PITCH_POT_MAX[15:0] : adc_pot_pitch;
    wire [31:0] pitch_temp_mul = (pitch_safe_setpoint - PITCH_POT_MIN) * PITCH_PWM_RANGE;
    wire [31:0] calc_pitch     = PITCH_PWM_MIN + (pitch_temp_mul / PITCH_POT_RANGE);

    reg [31:0] target_pulse_yaw;
    reg [31:0] target_pulse_pitch;
    
    // =========================================================================
    // 8. UART RECEIVER INSTANCE
    // =========================================================================
    wire valid_pkt_pulse;
    wire [15:0] bb_x, bb_y, bb_w, bb_h;

    bb_uart_receiver u_uart_receiver (
        .clk50(clk50), .rst(rst),
        .uart_rx_pin(uart_rx_pin),
        .valid_pkt_pulse(valid_pkt_pulse),
        .bb_center_x(bb_x), .bb_center_y(bb_y),
        .bb_width(bb_w),    .bb_height(bb_h)
    );

    // =========================================================================
    // 9. BULLETPROOF DEBOUNCER & TOGGLE (Auto/Manual Switch)
    // =========================================================================
    reg [19:0] debounce_cnt = 0;
    reg key2_state = 1'b0;
    reg key2_prev  = 1'b0;
    reg auto_mode_en = 1'b0;
    
    always @(posedge clk50) begin
        if (rst) begin
            debounce_cnt <= 0; 
            key2_state <= 1'b0; 
            key2_prev <= 1'b0;
            auto_mode_en <= 1'b0; 
        end else begin
            if (switch_mode != key2_state) begin
                debounce_cnt <= debounce_cnt + 1;
                if (debounce_cnt == 20'd1_000_000) begin 
                    key2_state <= switch_mode;
                    debounce_cnt <= 0;
                end
            end else begin
                debounce_cnt <= 0;
            end
            
            key2_prev <= key2_state;
            if (key2_prev == 1'b1 && key2_state == 1'b0) begin
                auto_mode_en <= ~auto_mode_en;
            end
        end
    end
    
    assign pl_led2 = ~auto_mode_en;

    // =========================================================================
    // 10. TRACKING SYSTEM INSTANCE
    // =========================================================================
    wire [31:0] auto_pulse_yaw;
    wire [31:0] auto_pulse_pitch;
    wire signed [15:0] track_tgt_pan_deg;
    wire signed [15:0] track_tgt_tilt_deg;
    wire signed [15:0] track_err_x;
    wire signed [15:0] track_err_y;
    wire signed [31:0] track_integral_x;
    wire signed [31:0] track_integral_y;
    
    tracking_system u_tracker (
        .clk(clk50), .rst(rst),
        .valid_pkt_pulse(valid_pkt_pulse),
        .bb_center_x(bb_x), .bb_center_y(bb_y),
        .bb_width(bb_w),    .bb_height(bb_h),
        .current_pan_deg(safe_pan_deg),
        .current_tilt_deg(safe_tilt_deg),
        .target_pulse_pan(auto_pulse_yaw),
        .target_pulse_tilt(auto_pulse_pitch),
        .target_pan_deg(track_tgt_pan_deg),
        .target_tilt_deg(track_tgt_tilt_deg),
        .err_x(track_err_x),
        .err_y(track_err_y),
        .integral_err_x(track_integral_x),
        .integral_err_y(track_integral_y)
    );

    // =========================================================================
    // 11. Consolidated Control Logic (The ONLY driver for target_pulse signals)
    // =========================================================================
    always @(posedge clk50) begin
        if (rst) begin
            target_pulse_yaw   <= YAW_PWM_MIN + (YAW_PWM_RANGE / 2);   
            target_pulse_pitch <= PITCH_PWM_MIN + (PITCH_PWM_RANGE / 2); 
        end else if (imu_status_led == 1'b0) begin
            // STATUS 0: CALIBRATING (Lock to 90 degrees)
            target_pulse_yaw   <= YAW_PWM_MIN + (YAW_PWM_RANGE / 2);
            target_pulse_pitch <= PITCH_PWM_MIN + (PITCH_PWM_RANGE / 2);
        end else begin
            // STATUS 1: READY
            if (auto_mode_en) begin
                // AUTO MODE: AI Tracking
                target_pulse_yaw   <= auto_pulse_yaw;
                target_pulse_pitch <= auto_pulse_pitch;
            end else begin
                // MANUAL MODE: Potentiometer control
                target_pulse_yaw   <= calc_yaw;
                target_pulse_pitch <= calc_pitch;
            end
        end
    end
    
    
    // =========================================================================
    // 12. PWM Servo Generators
    // =========================================================================
    pwm_servo #(
        .CLK_FREQ_HZ(50_000_000)
    ) u_pwm_yaw (
        .clk(clk50), .rst(rst), .enable(1'b1),
        .target_pulse_width(target_pulse_yaw), .pwm_out(pwm_servo_yaw)
    );

    pwm_servo #(
        .CLK_FREQ_HZ(50_000_000)
    ) u_pwm_pitch (
        .clk(clk50), .rst(rst), .enable(1'b1),
        .target_pulse_width(target_pulse_pitch), .pwm_out(pwm_servo_pitch)
    );
    
    // =========================================================================
    // 13. Telemetry Extensions (Time, FPS, Velocity)
    // =========================================================================
    
    // --- A. Millisecond Timestamp Counter ---
    reg [15:0] clk_div_ms = 0;
    reg [31:0] sys_timestamp_ms = 0;
    always @(posedge clk50) begin
        if (rst) begin
            clk_div_ms       <= 0;
            sys_timestamp_ms <= 0;
        end else begin
            if (clk_div_ms == 16'd49999) begin
                clk_div_ms       <= 0;
                sys_timestamp_ms <= sys_timestamp_ms + 1;
            end else begin
                clk_div_ms <= clk_div_ms + 1;
            end
        end
    end

    // --- B. Hardware FPS Counter (1-Second Window) ---
    reg [25:0] fps_clk_timer = 0;
    reg [7:0]  fps_accumulator = 0;
    reg [7:0]  sys_measured_fps = 0;
    always @(posedge clk50) begin
        if (rst) begin
            fps_clk_timer    <= 0;
            fps_accumulator  <= 0;
            sys_measured_fps <= 0;
        end else begin
            if (valid_pkt_pulse) fps_accumulator <= fps_accumulator + 1'b1;
            
            if (fps_clk_timer == 26'd49_999_999) begin
                fps_clk_timer    <= 0;
                sys_measured_fps <= fps_accumulator; 
                fps_accumulator  <= 0;              
            end else begin
                fps_clk_timer <= fps_clk_timer + 1'b1;
            end
        end
    end

    // --- C. Coordinate Conversion (45..135 -> -45..+45) ---
    wire signed [15:0] telemetry_pan_deg  = $signed(safe_pan_deg) - 16'sd90;
    wire signed [15:0] telemetry_tilt_deg = $signed(safe_tilt_deg) - 16'sd90;
    //Convert PID commanded targets to the same domain
    wire signed [15:0] telemetry_tgt_pan  = track_tgt_pan_deg - 16'sd90;
    wire signed [15:0] telemetry_tgt_tilt = track_tgt_tilt_deg - 16'sd90;

    // --- D. Angular Velocity (100ms Window) ---
    reg [22:0] vel_clk_timer = 0;
    reg signed [15:0] prev_pan_sample = 16'sd0;
    reg signed [15:0] prev_tilt_sample = 16'sd0;
    reg signed [15:0] sys_velocity_pan = 16'sd0;
    reg signed [15:0] sys_velocity_tilt = 16'sd0;
    
    always @(posedge clk50) begin
        if (rst) begin
            vel_clk_timer     <= 0;
            prev_pan_sample   <= 16'sd0;
            prev_tilt_sample  <= 16'sd0;
            sys_velocity_pan  <= 16'sd0;
            sys_velocity_tilt <= 16'sd0;
        end else begin
            if (vel_clk_timer == 23'd4_999_999) begin
                vel_clk_timer <= 0;
                sys_velocity_pan  <= (telemetry_pan_deg - prev_pan_sample) * 16'sd10;
                sys_velocity_tilt <= (telemetry_tilt_deg - prev_tilt_sample) * 16'sd10;
                
                prev_pan_sample   <= telemetry_pan_deg;
                prev_tilt_sample  <= telemetry_tilt_deg;
            end else begin
                vel_clk_timer <= vel_clk_timer + 1'b1;
            end
        end
    end
    
    // --- E. Auto Telemetry Trigger ---
    reg [24:0] auto_tx_timer = 0;
    reg auto_tx_trigger = 0;
    
    always @(posedge clk50) begin
        if (rst) begin
            auto_tx_timer <= 0;
            auto_tx_trigger <= 1'b0;
        end else begin
            if (auto_tx_timer == 25'd999_999) begin
                auto_tx_timer <= 0;
                auto_tx_trigger <= 1'b1; 
            end else begin
                auto_tx_timer <= auto_tx_timer + 1;
                auto_tx_trigger <= 1'b0;
            end
        end
    end
    
    // =========================================================================
    // 14. Telemetry UART Transmitter Instance (49-Byte Version)
    // =========================================================================
    data_uart_sender #(
        .CLK_FREQ_HZ(50_000_000),
        .BAUD_RATE(115200)
    ) u_telemetry_tx (
        .clk50(clk50),
        .rst(rst),
        .tx_trigger(auto_tx_trigger), 
        .valid_pkt_pulse(valid_pkt_pulse), 
        .timestamp_ms(sys_timestamp_ms),
        .bb_center_x(bb_x),
        .bb_center_y(bb_y),
        .bb_width(bb_w),
        .bb_height(bb_h),
        
        .current_pan_deg(telemetry_pan_deg),
        .current_tilt_deg(telemetry_tilt_deg),
        .velocity_pan(sys_velocity_pan),
        .velocity_tilt(sys_velocity_tilt),
        .target_pulse_pan(target_pulse_yaw),
        .target_pulse_tilt(target_pulse_pitch),
        .measured_fps(sys_measured_fps),
        
        // [NEW] Internal Automated Tracking Signals for Debugging
        .target_pan_deg(telemetry_tgt_pan),
        .target_tilt_deg(telemetry_tgt_tilt),
        .err_x(track_err_x),
        .err_y(track_err_y),
        .integral_err_x(track_integral_x),
        .integral_err_y(track_integral_y),
        
        .uart_tx_pin(uart_tx_pin)
    );

endmodule
